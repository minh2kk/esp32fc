// CORE 1 — ngắt DRDY, vòng rate (IRAM, 3,2/1,6 kHz) và task FFT cho notch động.
// Đường nóng: mọi hàm gọi trong rateLoop phải nằm ở IRAM (kiểm bằng tools/hot.py).
#include "flight_int.h"

namespace Flight {

static const float MIX[4][3] FC_HOT_DATA = {
  {+1, +1, +1},   // M1 front-left,  CCW
  {-1, +1, -1},   // M2 front-right, CW
  {-1, -1, +1},   // M3 rear-right,  CCW
  {+1, -1, -1},   // M4 rear-left,   CW
};

// Notch động: bộ phân tích FFT (task ưu tiên thấp trên core 1) + cấu hình
static DynNotch::Analyzer dynA;
static DynNotch::Config dynCfg;
// Notch theo ga: mô hình học ở task FFT (double + exp, chậm) — vòng rate chỉ đọc c0/c1 và ghi ga trung bình
static DynNotch::ThrModel thrModel;
static volatile float motAvgShared = 0;

// ------------------------------------------------------------------
void IRAM_ATTR imuIsr() {
  isrCount = isrCount + 1;
  BaseType_t woken = pdFALSE;
  if (rateTask) vTaskNotifyGiveFromISR(rateTask, &woken);
  portYIELD_FROM_ISR(woken);
}

// ------------------------------------------------------------------
//  Đọc tham số PID vào cấu hình (gọi định kỳ, không gọi mỗi vòng)
// ------------------------------------------------------------------
// Giảm mẫu cho notch động (768 byte ở DRAM, không chiếm stack task; phạm vi file: không có kiểm tra khởi tạo mỗi vòng)
static DynNotch::Decim2 dynDecim;

FC_HOT void loadRateConfig(Pid::RateConfig& c) {
  c.ax[0] = {PRM(RATE_RLL_P), PRM(RATE_RLL_I), PRM(RATE_RLL_D), PRM(RATE_RLL_DMIN), PRM(RATE_RLL_F)};
  c.ax[1] = {PRM(RATE_PIT_P), PRM(RATE_PIT_I), PRM(RATE_PIT_D), PRM(RATE_PIT_DMIN), PRM(RATE_PIT_F)};
  c.ax[2] = {PRM(RATE_YAW_P), PRM(RATE_YAW_I), PRM(RATE_YAW_D), 0.0f,               PRM(RATE_YAW_F)};
  c.iMax = PRM(PID_I_MAX); c.pidMax = PRM(PID_MAX);
  c.dminFull = PRM(D_MIN_FULL);
  c.ffLpfHz = PRM(FF_LPF_HZ); c.rcSmoothHz = rcSmoothNow();
  c.relax = PRM(ITERM_RELAX) > 0.5f; c.relaxHz = PRM(ITERM_RLX_HZ); c.relaxThr = PRM(ITERM_RLX_THR);
  c.antiGrav = PRM(ANTI_GRAV); c.itermRot = PRM(ITERM_ROT) > 0.5f;
  c.tpaRate = PRM(TPA_RATE); c.tpaBp = PRM(TPA_BP); c.tpaMode = (int)PRM(TPA_MODE);
  c.dType = (uint8_t)PRM(DTERM_LPF_TYPE); c.dHz = PRM(DTERM_LPF_HZ); c.d2Hz = PRM(DTERM_LPF2_HZ);
  c.fs = (float)odrHz;
}


// Mixer dùng chung: vòng rate (core 1) và bộ điều khiển dự phòng của core 0 khi core 1 treo
FC_HOT void mixCtrl(const Ctrl& c, const float out[3], Mix::Out& mo, float motorOut[4], float& comp) {
  float idle = PRM(MOT_IDLE), tmax = PRM(MOT_MAX);
  comp = c.armed ? constrain(c.comp, 0.85f, 1.3f) : 1.0f;   // bù điện áp: cùng lệnh -> cùng lực đẩy
  const float ysg = PRM(MOT_YAW_REV) > 0.5f ? -1.0f : 1.0f;
  // Tuyến tính hóa lực đẩy cho PID: lực đẩy ~ ga^2 nên cùng một lệnh PID ở ga thấp tạo mô-men nhỏ hơn ở ga cao.
  // Lệnh PID được hiểu là lực đẩy với độ dốc tại ga treo: độ nhạy như nhau ở mọi mức ga (giống thrust_linear BF).
  float e = PRM(MOT_THST_EXPO), sh = 1.0f;
  if (PRM(THR_LIN_PID) > 0.5f && e > 0.02f) sh = (1.0f - e) + 2.0f * e * constrain(c.hover, 0.15f, 0.8f);
  else e = 0;                                   // e = 0: miền lực đẩy trùng miền ga (như mixer tuyến tính)
  const float ym[4][3] = { {MIX[0][0], MIX[0][1], MIX[0][2] * ysg}, {MIX[1][0], MIX[1][1], MIX[1][2] * ysg},
                           {MIX[2][0], MIX[2][1], MIX[2][2] * ysg}, {MIX[3][0], MIX[3][1], MIX[3][2] * ysg} };
  const float uc[3] = { out[0] * comp, out[1] * comp, out[2] * comp };
  Mix::quad(ym, uc, c.throttle * comp, idle, tmax, e, sh, PRM(MIX_YAW_MIN), mo);
  for (int i = 0; i < 4; i++) motorOut[i] = c.raw ? constrain(c.throttle, idle, tmax) : mo.mot[i];
}

//  CORE 1 — vòng rate
// ==================================================================
// IRAM: toàn bộ đường xử lý mỗi mẫu IMU không đọc code từ flash (ICache 16 KB dùng chung 2 core — xem fastmath.h).
// Hàm trên flash chỉ còn ở nhánh hiếm: thông báo, hiệu chuẩn, bắt đầu phiên blackbox.
FC_HOT void rateLoop(void*) {
  static Pid::RateController pid;
  static Pid::RateConfig cfg;
  static LowPass gyroLp[3];
  static Pt2 accLp[3];
  float vibSum[3] = {0, 0, 0}; uint32_t vibN = 0, vibT = 0;
  static Biquad gyroNotch[3];
  float notchHz = -1, notchCut = -1;
  static Biquad dynF[3][DynNotch::MAXN];
  uint32_t dynSeen[3] = {0, 0, 0};
  int dynCount = 0; float dynQ = 0;
  const int dynDec = odrHz >= 3200 ? 2 : 1;      // giảm mẫu về ~1,6 kHz cho FFT
  bool bbOn = false; uint8_t bbDiv = 1, bbCnt = 0; uint32_t lastLoopUs = 0;
  bool saturated = false; uint8_t satMask = 0;
  uint32_t cfgCounter = 0;
  uint8_t gLpType = 1; float gLpMin = 120, gLpMax = 0, dLpMin = 75, dLpMax = 0, dLpNow = 0, thrInvRange = 0, thrIdle = 0;
  // Đo thời gian từng bước (chu kỳ CPU) + dao động cao tần do D
  uint32_t stSum[5] = {0, 0, 0, 0, 0}, stMax = 0, isrPrev = isrCount;
  float oscD[2] = {0, 0}, oscP[2] = {0, 0}; uint32_t oscN = 0, oscSat = 0, oscT = 0, oscWarnMs = 0; uint8_t oscBad[2] = {0, 0};
  Biquad thrNotch[3]; float motAvg = 0;
  ATune::Exciter atEx; int8_t atCur = -1; uint32_t atWarm = 0; uint8_t atDecN = 0; float atUa = 0, atWa = 0, atTpaAcc = 0;
  const uint8_t atDec = odrHz >= 3200 ? 2 : 1;

  // Đồng hồ: esp_timer_get_time() nằm trong IRAM (micros()/millis() của Arduino nằm trên flash)
  auto nowUs = []() FC_INLINE_LAMBDA { return (uint32_t)esp_timer_get_time(); };
  uint32_t lastUs = nowUs();
  uint32_t nowMs = (uint32_t)(esp_timer_get_time() / 1000);
  uint32_t statT = nowMs, statN = 0, maxUs = 0;
  uint32_t lastIsr = isrCount; const float samplePeriod = 1.0f / odrHz;
  bool bbChecked = false;
  uint32_t gyroClipMs = 0, gyroClipWarn = 0, gyroClipN0 = 0, accClipMs = 0;
  Vec3 accLog; uint8_t accLogN = 0;   // accel cho blackbox: trung bình các mẫu giữa 2 khung log (chống chồng phổ khi log 1/N mẫu)
  uint32_t staleSinceMs = 0;
  // Ước lượng nghiêng + vận tốc đứng DỰ PHÒNG trên core 1 (dùng khi core 0 không phản hồi): be = hướng lực riêng
  // (khung thân FRD, chuẩn hóa; nằm ngang = (0, 0, -1)), quay theo gyro và kéo dần về accel. ~30 phép nhân / vòng.
  float be[3] = {0, 0, -1}, bkVz = 0, bkB = 0, bkI = 0, bkLandT = 0, bkAF = 0, bkProbe = 0; uint32_t bkTexp = 0; bool bkKilled = false, bkImpact = false;
  int16_t a16[3], g16[3], t16;
  loadRateConfig(cfg);

  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));   // timeout 2 ms nếu INT1 không hoạt động
    // Core 0 đã tiếp quản động cơ (vòng này từng bị treo): không đụng SPI / motor nữa cho tới khi DISARM
    if (core0Owns) { lastIsr = isrCount; lastUs = nowUs(); continue; }
    if ((cfgCounter & 63) == 0) wdtFeed(0);       // bộ giám sát phần cứng: vòng rate còn sống
    uint32_t t0 = nowUs();
    nowMs = (uint32_t)(esp_timer_get_time() / 1000);
    // dt = số mẫu IMU thật đã qua × chu kỳ mẫu (IMU lấy mẫu đúng nhịp; thời điểm task thức dậy thì rung ±vài chục µs
    // làm đạo hàm D nhiễu thêm). Lỡ 1 mẫu (vòng chậm) -> dt = 2 chu kỳ, đúng với mẫu đang đọc. INT1 hỏng -> đo thời gian.
    uint32_t isrNow = isrCount, nS = isrNow - lastIsr; lastIsr = isrNow;
    float dt = (nS >= 1 && nS <= 8) ? nS * samplePeriod : FM::clamp((t0 - lastUs) * 1e-6f, 0.00005f, 0.01f);
    lastUs = t0;

    uint32_t c0 = esp_cpu_get_cycle_count();
    if (!Icm45686::read(a16, g16, t16)) continue;
    uint32_t c1 = esp_cpu_get_cycle_count();
    // nhân nghịch đảo hằng số: phép chia float trên ESP32-S3 là lời gọi __divsf3 (phần mềm, hàng chục chu kỳ)
    constexpr float GK = 1.0f / Icm45686::GYRO_LSB_PER_DPS, AK = 1.0f / Icm45686::ACC_LSB_PER_G;
    Vec3 gs{ g16[0] * GK, g16[1] * GK, g16[2] * GK };
    Vec3 as{ a16[0] * AK, a16[1] * AK, a16[2] * AK };
    int rot = (int)PRM(IMU_ALIGN); bool flip = PRM(IMU_FLIP) > 0.5f;
    Vec3 gRaw = align(gs, rot, flip), aRaw = align(as, rot, flip);
    gImu.tempC = t16 * (1.0f / 128.0f) + 25.0f;
    gImu.samples++;
    gImu.accRaw = aRaw;

    // ---- Hiệu chuẩn ----
    if (reqGyroCal) { reqGyroCal = false; gCal.mode = CAL_GYRO; gyroCalOk = false; accum = Vec3(); accumN = 0; accumVar = 0; accumPrev = gRaw; }
    if (reqLevelCal) { reqLevelCal = false; gCal.mode = CAL_LEVEL; accum = Vec3(); accumN = 0; }
    if (gCal.mode != CAL_NONE && !gFc.armed) calStep(gRaw, aRaw);

    // ---- Cấu hình bộ lọc / PID (mỗi ~80 ms) ----
    if ((cfgCounter++ & 255) == 0) {
      loadRateConfig(cfg);
      gLpType = (uint8_t)PRM(GYRO_LPF_TYPE); gLpMin = PRM(GYRO_LPF_HZ); dLpMin = cfg.dHz;
      gLpMax = PRM(GYRO_LPF_DYN); dLpMax = PRM(DTERM_LPF_DYN);
      { float rg = PRM(MOT_MAX) - PRM(MOT_IDLE); thrInvRange = rg > 0.05f ? 1.0f / rg : 0.0f; thrIdle = PRM(MOT_IDLE); }
      cfg.dHz = dLpNow > 0 ? dLpNow : dLpMin;      // giữ tần số D động đang dùng (không giật mỗi lần nạp cấu hình)
      if (PRM(GYRO_NOTCH_HZ) != notchHz || PRM(GYRO_NOTCH_CUT) != notchCut) {
        notchHz = PRM(GYRO_NOTCH_HZ); notchCut = PRM(GYRO_NOTCH_CUT);
        for (auto& n : gyroNotch) n.setNotch(notchHz, notchCut, (float)odrHz);
      }
      DynNotch::Config dc;
      dc.count = (int)PRM(DYN_NOTCH_CNT); dc.q = PRM(DYN_NOTCH_Q);
      dc.minHz = PRM(DYN_NOTCH_MIN); dc.maxHz = FM::fmx(PRM(DYN_NOTCH_MAX), dc.minHz + 50);
      dc.fs = (float)odrHz / dynDec;
      if (dc.count != dynCount || dc.minHz != dynCfg.minHz || dc.maxHz != dynCfg.maxHz) {
        for (auto& ax : dynF) for (auto& f : ax) f.active = false;
        dynA.reset(dc);
        for (auto& v : dynSeen) v--;              // buộc cập nhật hệ số
      }
      if (dc.q != dynQ) for (auto& v : dynSeen) v--;
      dynCount = dc.count; dynQ = dc.q;
      dynCfg = dc;
    }

    // ---- Lọc gyro / D-term động theo ga (mỗi 8 vòng, làm tròn 1 Hz: hệ số PT1 chỉ tính lại khi tần số đổi) ----
    // Ga thấp: rung motor ở tần số thấp -> cắt thấp; ga cao: rung chạy lên cao -> nới tần số cắt, bớt trễ.
    if ((cfgCounter & 7) == 1) {
      float t = FM::clamp((motAvg - thrIdle) * thrInvRange, 0.0f, 1.0f), k = t + 0.5f * t * (1.0f - t);   // đường cong như BF (expo 5)
      float gHz = gLpMax > gLpMin ? (float)FM::roundi(gLpMin + (gLpMax - gLpMin) * k) : gLpMin;
      for (auto& f : gyroLp) f.config(gLpType, gHz, (float)odrHz);
      dLpNow = dLpMax > dLpMin ? (float)FM::roundi(dLpMin + (dLpMax - dLpMin) * k) : dLpMin;
      cfg.dHz = dLpNow;
      gFc.gyroLpfHz = gHz; gFc.dtermLpfHz = dLpNow;
    }

    // ---- Notch động: hệ số mới khi bộ phân tích có kết quả ----
    for (int a = 0; a < 3; a++) {
      if (dynA.seq[a] == dynSeen[a]) continue;
      dynSeen[a] = dynA.seq[a];
      for (int i = 0; i < DynNotch::MAXN; i++) {
        if (i < dynCount) dynF[a][i].setNotchQ(dynA.freq[a][i], dynQ, (float)odrHz);
        else dynF[a][i].active = false;
        gFc.dynHz[a][i] = i < dynCount ? dynA.freq[a][i] : 0;
      }
      break;                                      // tối đa 1 trục mỗi vòng để giữ thời gian vòng đều
    }

    // ---- Gyro ----
    // bù trôi nhiệt gyro: bias(T) = bias lúc hiệu chuẩn + hệ số × (T − T lúc hiệu chuẩn)
    float dT = gyroCalOk ? gImu.tempC - gyroCalTemp : 0;
    Vec3 g{ gRaw.x - gyroBias.x - PRM(GYRO_TC_X) * dT, gRaw.y - gyroBias.y - PRM(GYRO_TC_Y) * dT, gRaw.z - gyroBias.z - PRM(GYRO_TC_Z) * dT };
    // Đưa mẫu cho bộ phân tích phổ: 3,2 kHz -> lọc chống chồng phổ + giảm mẫu về 1,6 kHz
    if (dynDec == 2) { float o[3]; if (dynDecim.push(g.x, g.y, g.z, o)) dynA.push(o[0], o[1], o[2]); }
    else dynA.push(g.x, g.y, g.z);
    // Chuỗi lọc: notch tĩnh -> notch động -> thông thấp
    float gv[3] = { gyroNotch[0].apply(g.x), gyroNotch[1].apply(g.y), gyroNotch[2].apply(g.z) };
    for (int a = 0; a < 3; a++)
      for (int i = 0; i < dynCount; i++) gv[a] = dynF[a][i].apply(gv[a]);
    // Notch theo ga: học từ đỉnh FFT (roll, pitch) khi có kết quả mới; đặt lại tần số mỗi 16 vòng (~5 ms)
    if (PRM(THR_NOTCH) > 0.5f && dynCount > 0) {
      if (thrModel.ok && ((cfgCounter & 15) == 0)) {
        float f = thrModel.predict(motAvg, dynCfg.minHz, FM::fmn(dynCfg.maxHz, odrHz * 0.4f));
        float q = PRM(THR_NOTCH_Q);
        for (auto& n : thrNotch) n.setNotchQ(f, q, (float)odrHz);
        gFc.thrNotchHz = f;
      }
      if (thrModel.ok) for (int a = 0; a < 3; a++) gv[a] = thrNotch[a].apply(gv[a]);
    } else gFc.thrNotchHz = 0;
    Vec3 gf;
    gf.x = gyroLp[0].apply(gv[0], dt);
    gf.y = gyroLp[1].apply(gv[1], dt);
    gf.z = gyroLp[2].apply(gv[2], dt);
    Vec3 acc{ (aRaw.x - PRM(ACC_OFS_X)) * PRM(ACC_SCL_X),
              (aRaw.y - PRM(ACC_OFS_Y)) * PRM(ACC_SCL_Y),
              (aRaw.z - PRM(ACC_OFS_Z)) * PRM(ACC_SCL_Z) };
    // Accel lọc PT2 cho AHRS/độ cao; phần tần số cao = rung
    float accHz = PRM(ACC_LPF_HZ);
    Vec3 accF{ accLp[0].apply(acc.x, accHz, dt), accLp[1].apply(acc.y, accHz, dt), accLp[2].apply(acc.z, accHz, dt) };
    vibSum[0] += (acc.x - accF.x) * (acc.x - accF.x);
    vibSum[1] += (acc.y - accF.y) * (acc.y - accF.y);
    vibSum[2] += (acc.z - accF.z) * (acc.z - accF.z);
    vibN++;
    // Bão hòa cảm biến (đếm trên giá trị thô): accel ±32 g, gyro ±2000 °/s
    if (abs(a16[0]) >= 32000 || abs(a16[1]) >= 32000 || abs(a16[2]) >= 32000) { gFc.accClip++; accClipMs = nowMs | 1; }
    if (bbOn) { accLog.x += acc.x; accLog.y += acc.y; accLog.z += acc.z; accLogN++; }
    const bool gClip = abs(g16[0]) >= 32600 || abs(g16[1]) >= 32600 || abs(g16[2]) >= 32600;
    if (gClip) { gFc.gyroClip++; gyroClipMs = nowMs; }
    if (nowMs - vibT >= 250 && vibN) {
      for (int k = 0; k < 3; k++) { gFc.vib[k] = FM::sqrt_(vibSum[k] / vibN) * 9.80665f; vibSum[k] = 0; }
      vibN = 0; vibT = nowMs;
    }
    gImu.gyro = gf; gImu.acc = accF;

    // ---- Ước lượng dự phòng (xem khai báo be[]) ----
    {
      const float D2R = 0.017453293f;
      const float wx = gf.x * D2R, wy = -gf.y * D2R, wz = -gf.z * D2R;               // FRD rad/s
      float cx = wy * be[2] - wz * be[1], cy = wz * be[0] - wx * be[2], cz = wx * be[1] - wy * be[0];
      be[0] -= cx * dt; be[1] -= cy * dt; be[2] -= cz * dt;                          // vector cố định thế giới: de/dt = −ω × e
      const float f[3] = { accF.x, -accF.y, -accF.z };                               // lực riêng, FRD (g)
      float fn2 = f[0] * f[0] + f[1] * f[1] + f[2] * f[2];
      float sF = f[0] * be[0] + f[1] * be[1] + f[2] * be[2];                         // lực riêng dọc phương thẳng đứng (g)
      if (fn2 > 0.49f && fn2 < 1.69f) {                                              // 0,7–1,3 g: tin accel
        float k = FM::fmn(2.0f * dt, 0.05f), r = FM::rsqrt(fn2);
        for (int i = 0; i < 3; i++) be[i] += k * (f[i] * r - be[i]);
      }
      float r = FM::rsqrt(be[0] * be[0] + be[1] * be[1] + be[2] * be[2]);
      for (auto& x : be) x *= r;
      // vận tốc đứng (+ lên): tích phân accel. Khi core 0 còn sống thì bám vận tốc đứng của nó (đã trộn baro) và học
      // luôn sai lệch accel bkB; khi core 0 treo thì chỉ tích phân (đã trừ sai lệch) — không có rò làm vận tốc hạ trôi dần.
      float aUp = (sF - 1.0f) * 9.80665f - bkB;
      bkVz += aUp * dt;
      bkAF += (aUp - bkAF) * FM::fmn(dt * 31.4f, 1.0f);                            // gia tốc đứng lọc 5 Hz
      if (!staleSinceMs) { float ev = gFc.vz - bkVz; bkVz += 2.0f * ev * dt; bkB = FM::clamp(bkB - 0.5f * ev * dt, -2.0f, 2.0f); }
    }

    // ---- Gửi mẫu cho core 0 (AHRS) ----
    portENTER_CRITICAL(&shareMux);
    share.gSum.x += g.x; share.gSum.y += g.y; share.gSum.z += g.z;
    share.aSum.x += accF.x; share.aSum.y += accF.y; share.aSum.z += accF.z;
    share.dtSum += dt; share.n++;
    portEXIT_CRITICAL(&shareMux);

    // ---- Nhận setpoint từ core 0 ----
    Ctrl c;
    portENTER_CRITICAL(&ctrlMux);
    c = ctrl;
    portEXIT_CRITICAL(&ctrlMux);

    // Watchdog: core 0 (AHRS, độ cao, GPS, chế độ bay) không gửi lệnh quá 100 ms khi đang bay. Trước đây: rate 0 + ga
    // FS_THR, sau FS_LAND_TIME thì TẮT motor bất kể độ cao. Bây giờ core 1 tự lo: tự cân bằng theo ước lượng dự phòng,
    // hạ 0,6 m/s quanh ga treo đã học, chỉ tắt motor khi PHÁT HIỆN CHẠM ĐẤT (ga đã hạ hết mức mà máy không rơi nữa,
    // không xoay) hoặc quá FS_DESC_MAXT. Core 0 chạy lại thì trả quyền ngay.
    bool killed = false;
    if (!c.armed) bkKilled = false;
    if (c.armed && nowMs - c.ms > 100) {
      if (!staleSinceMs) { staleSinceMs = nowMs; bkLandT = 0; bkI = 0; bkImpact = false; bkProbe = 0;
        float h = gFc.rfOk ? gFc.rfAgl : FM::fmx(gFc.altEst, 0.0f);                // độ cao lúc core 0 còn sống
        bkTexp = (uint32_t)(FM::clamp(h / 0.6f + 2.0f, 3.0f, 150.0f) * 1000.0f);   // thời gian dự kiến tới đất
        msgPush(2, "CORE 0 không phản hồi — core 1 tự cân bằng và hạ cánh"); }
      if ((cfgCounter & 63) == 0) wdtFeed(1);       // core 1 đang thay core 0 giữ máy: bộ giám sát không khởi động lại
      const float kp = 4.0f * 57.29578f;            // tự cân bằng: 4 /s (độ/s trên độ nghiêng)
      c.rateSp[0] = FM::clamp(kp * be[1], -150.0f, 150.0f);
      c.rateSp[1] = FM::clamp(-kp * be[0], -150.0f, 150.0f);
      c.rateSp[2] = 0;
      float ex = PRM(MOT_THST_EXPO), hov = FM::clamp(c.hover > 0.05f ? c.hover : PRM(ALT_HOVER), 0.15f, 0.8f);
      // Va chạm đất: accel thô > 4 g khi đang hạ. Cú va thường làm accel bão hòa (±32 g) nên tích phân mất phần giảm tốc
      // -> vận tốc ước lượng kẹt ở −0,6 dù máy đã nằm yên. Đặt lại vận tốc = 0 (chỉ MỘT lần: rung lớn báo nhầm thì sai
      // tối đa 0,6 m/s, không cộng dồn).
      if (!bkImpact && bkVz < -0.3f && (aRaw.x * aRaw.x + aRaw.y * aRaw.y + aRaw.z * aRaw.z) > 16.0f) { bkImpact = true; bkVz = 0; }
      // bám vận tốc đứng −0,6 m/s (PI). Nằm trên đất: vận tốc đo = 0 mà lệnh đòi hạ -> phần I kéo ga xuống tới đáy
      float ev = -0.6f - bkVz;
      bkI = FM::clamp(bkI + 4.0f * ev * dt, -2.9f, 2.9f);
      // Quá thời gian dự kiến tới đất: hạ dần ga thêm (thăm dò). Còn trên không thì máy rơi nhanh hơn -> gia tốc đo
      // âm rõ -> bỏ thăm dò, chờ thêm 2 s. Nằm trên đất thì gia tốc đo vẫn = 0 dù ga giảm -> nhận ra chạm đất.
      if (nowMs - staleSinceMs > bkTexp) {
        bkProbe = FM::fmx(bkProbe - 0.6f * dt, -2.9f);
        if (bkAF < -0.8f) { bkProbe = 0; bkTexp = nowMs - staleSinceMs + 2000; }
      }
      float da = FM::clamp(2.0f * ev + bkI + bkProbe, -2.9f, 2.9f);                // m/s²
      float T = Alt::thrustOf(hov, ex) * (1.0f + da * (1.0f / 9.80665f)) / FM::fmx(-be[2], 0.7f);
      c.throttle = Alt::throttleOf(T, ex);
      c.pidOn = true; c.resetI = false; c.raw = false;
      // chạm đất: ga đã hạ hết mức (máy vẫn không rơi nhanh hơn) + không xoay, liên tục 1 s
      float gm = FM::fabs_(gf.x) + FM::fabs_(gf.y) + FM::fabs_(gf.z);
      bool still = da < -2.8f || (da < -1.5f && FM::fabs_(bkAF) < 0.3f);         // đòi hạ mạnh mà không hề tăng tốc xuống
      bkLandT = (still && gm < 40.0f) ? bkLandT + dt : 0;
      if (bkLandT > 1.0f && !bkKilled) { bkKilled = true; msgPush(2, "Core 1: chạm đất — tắt động cơ (core 0 vẫn chưa phản hồi)"); }
      if (nowMs - staleSinceMs > (uint32_t)(PRM(FS_DESC_MAXT) * 1000)) bkKilled = true;
      gFc.c1Backup = true;
    } else { staleSinceMs = 0; gFc.c1Backup = false; }
    if (bkKilled) killed = true;

    uint32_t c2 = esp_cpu_get_cycle_count();
    // ---- Rate PID ----
    float rate[3] = { gf.x, -gf.y, -gf.z };     // quy ước hàng không
    float out[3];
    Pid::RateDiag dg;
    pid.update(cfg, c.rateSp, rate, c.throttle, c.resetI || !c.armed, satMask, dt, out, &dg);
    // ---- AutoTune: cộng chuỗi xung kích thích vào 1 trục ----
    {
      int8_t req = atAxisReq;
      if (req != atCur) {
        atCur = req;
        if (atCur >= 0) { atEx.start(atCur == 2 ? PRM(AT_RATE) * 0.5f : PRM(AT_RATE), atCur == 2 ? 0.3f : 0.2f); atWarm = 0; atDecN = 0; atUa = atWa = atTpaAcc = 0; }
      }
      if (atCur >= 0 && c.armed && c.pidOn && !atRecDone && atU) { out[atCur] += atEx.step(rate[atCur], (float)odrHz); atAmpNow = atEx.amp; }
    }
    if (!c.pidOn) out[0] = out[1] = out[2] = 0;    // chưa cất cánh + ga thấp: không giật trên mặt đất

    // ---- Mixer (airmode, ưu tiên roll/pitch, tính trong miền lực đẩy — src/mixer.h) ----
    Mix::Out mo; float motorOut[4], comp;
    mixCtrl(c, out, mo, motorOut, comp);
    satMask = c.pidOn ? mo.sat : 0;
    saturated = satMask != 0;
    motAvg += ((motorOut[0] + motorOut[1] + motorOut[2] + motorOut[3]) * 0.25f - motAvg) * 0.02f;
    motAvgShared = motAvg;

    uint32_t c3 = esp_cpu_get_cycle_count();
    // ---- AutoTune: ghi lệnh thật tới motor (bù pin, co mixer) + tốc độ quay, 1,6 kHz ----
    if (atCur >= 0 && c.armed && c.pidOn && !atRecDone && atU && ++atWarm > (uint32_t)ATune::WARM * atDec) {
      atUa += out[atCur] * comp * mo.k[atCur]; atWa += rate[atCur]; atTpaAcc += dg.tpa;
      if (++atDecN >= atDec) {
        uint32_t n = atRecN;
        atU[n] = atUa / atDec; atW[n] = atWa / atDec;
        atRecN = n + 1; atUa = atWa = 0; atDecN = 0;
        if (n + 1 >= (uint32_t)ATune::MAXN) { atTpaAvg = atTpaAcc / (ATune::MAXN * atDec); atRecDone = true; }
      }
    }

    // ---- Xuất động cơ ----
    if (c.armed && !killed) {
      Motors::write(motorOut, true);
      memcpy(gFc.motor, motorOut, sizeof(motorOut));
    } else if (escCalActive) {
      Motors::writeRaw(escCalValue);
      for (auto& v : gFc.motor) v = escCalValue;
    } else if (!c.armed && gMotorTest.active && nowMs - gMotorTest.lastMs < 1500) {
      float tv[4]; bool any = false;
      for (int i = 0; i < 4; i++) { tv[i] = gMotorTest.value[i]; any |= tv[i] > 0.001f; }
      Motors::write(tv, any, !gMotorTest.port);
      memcpy(gFc.motor, tv, sizeof(tv));
    } else {
      if (gMotorTest.active) { gMotorTest.active = false; msgPush(0, "Motor test: dừng (hết thời gian)"); }
      float z[4] = {0, 0, 0, 0};
      Motors::write(z, false);
      memcpy(gFc.motor, z, sizeof(z));
    }

    uint32_t c4 = esp_cpu_get_cycle_count();
    // ---- Chẩn đoán ----
    for (int a = 0; a < 3; a++) { gFc.pidOut[a] = out[a]; gFc.ffOut[a] = dg.ff[a]; gFc.dGain[a] = dg.dGain[a]; gFc.rateSp[a] = dg.sp[a]; }
    gFc.tpa = dg.tpa; gFc.antiGrav = dg.ag;

    // ---- Blackbox ----
    // wantLog/divider nằm trên flash: chỉ hỏi 1 lần mỗi lần ARM
    if (c.armed && !bbOn && !bbChecked) { bbChecked = true; if (Blackbox::wantLog()) { bbDiv = Blackbox::divider(); bbCnt = 0; Blackbox::qStart(odrHz, bbDiv); bbOn = true; } }
    else if (!c.armed) { bbChecked = false; if (bbOn) { Blackbox::qEnd(); bbOn = false; } }
    if (bbOn && ++bbCnt >= bbDiv) {
      bbCnt = 0;
      int32_t v[Blackbox::NF];
      auto q = [](float x, float s) FC_INLINE_LAMBDA { return FM::roundi(x * s); };
      v[Blackbox::F_TIME] = (int32_t)t0;
      float gr[3] = { g.x, -g.y, -g.z };
      for (int a = 0; a < 3; a++) {
        v[Blackbox::F_GYRO_RAW + a] = q(gr[a], 10);
        v[Blackbox::F_GYRO + a] = q(rate[a], 10);
        v[Blackbox::F_SP + a] = q(dg.sp[a], 10);
        v[Blackbox::F_P + a] = q(dg.p[a], 10000);
        v[Blackbox::F_I + a] = q(dg.i[a], 10000);
        v[Blackbox::F_D + a] = q(dg.d[a], 10000);
        v[Blackbox::F_F + a] = q(dg.ff[a], 10000);
        v[Blackbox::F_NOTCH + a] = q(dynCount > a ? dynA.freq[0][a] : 0, 1);
      }
      for (int i = 0; i < 4; i++) v[Blackbox::F_MOT + i] = q(motorOut[i], 1000);
      v[Blackbox::F_THR] = q(c.throttle, 1000);
      { const float k = accLogN ? 1.0f / accLogN : 1.0f; if (!accLogN) accLog = acc;
        v[Blackbox::F_ACC + 0] = q(accLog.x * k, 1000); v[Blackbox::F_ACC + 1] = q(accLog.y * k, 1000); v[Blackbox::F_ACC + 2] = q(accLog.z * k, 1000);
        accLog = Vec3{}; accLogN = 0; }
      v[Blackbox::F_ROLL] = q(gAtt.roll, 100); v[Blackbox::F_PITCH] = q(gAtt.pitch, 100); v[Blackbox::F_YAW] = q(gAtt.yaw, 10);
      v[Blackbox::F_ALT] = q(gFc.altEst, 100); v[Blackbox::F_VZ] = q(gFc.vz, 100); v[Blackbox::F_ALT_TGT] = q(gFc.altTarget, 100);
      v[Blackbox::F_VBAT] = q(gBatt.voltage, 100);
      v[Blackbox::F_FLAGS] = (gFc.mode & 7) | (c.armed ? 8 : 0) | (gFc.failsafe ? 16 : 0) | ((gFc.activeMask & BOXBIT(BOX_ALTHOLD)) ? 32 : 0) |
                             ((gFc.activeMask & BOXBIT(BOX_POSHOLD)) ? 64 : 0) | (gFc.airborne ? 128 : 0) | ((gFc.rthState & 7) << 8) |
                             (gFc.landed ? 2048 : 0) | (saturated ? 4096 : 0) | (killed ? 8192 : 0) |
                             (gFc.surface ? 16384 : 0) | (gFc.flowGood ? 32768 : 0) | (gFc.gpsAltValid ? 65536 : 0) |
                             (nowMs - gyroClipMs < 50 && gyroClipMs ? 131072 : 0) | (nowMs - accClipMs < 50 && accClipMs ? 262144 : 0);
      v[Blackbox::F_POS_N] = q(gFc.posN, 10); v[Blackbox::F_POS_E] = q(gFc.posE, 10);
      v[Blackbox::F_LOOP_US] = (int32_t)lastLoopUs;
      v[Blackbox::F_RF_AGL] = gFc.rfOk ? q(gFc.rfAgl, 100) : -1; v[Blackbox::F_ALT_CTRL] = q(gFc.altCtrl, 100);
      v[Blackbox::F_FLOW_VX] = q(gFc.flowVx, 100); v[Blackbox::F_FLOW_VY] = q(gFc.flowVy, 100);
      v[Blackbox::F_BARO_ALT] = q(gBaro.altFast, 100); v[Blackbox::F_BARO_T] = q(gBaro.tempC, 100);
      v[Blackbox::F_GPS_ALT] = q(gFc.gpsAltRel, 100); v[Blackbox::F_RC_THR] = q(gFc.thrStick, 1000);
      v[Blackbox::F_ANG_TGT] = q(gFc.angTgt[0], 100); v[Blackbox::F_ANG_TGT + 1] = q(gFc.angTgt[1], 100);
      v[Blackbox::F_ANG_I] = q(gFc.angI[0], 10); v[Blackbox::F_ANG_I + 1] = q(gFc.angI[1], 10);
      v[Blackbox::F_VZ_SP] = q(gFc.vzSp, 100);
      v[Blackbox::F_VEL_N] = q(gFc.velN, 100); v[Blackbox::F_VEL_E] = q(gFc.velE, 100);
      v[Blackbox::F_TGT_N] = q(gFc.tgtN, 10); v[Blackbox::F_TGT_E] = q(gFc.tgtE, 10);
      v[Blackbox::F_VSP_N] = q(gFc.velSpN, 100); v[Blackbox::F_VSP_E] = q(gFc.velSpE, 100);
      v[Blackbox::F_NAV_F] = (int32_t)(gFc.navFlags & 0xFF);
      v[Blackbox::F_GPS_SATS] = gGps.sats; v[Blackbox::F_GPS_HACC] = q(FM::fmn(gGps.hAcc, 999.0f), 10);
      v[Blackbox::F_YAW_SP] = q(gFc.yawSp, 10);
      v[Blackbox::F_MAG] = q(magBody.x, 1000); v[Blackbox::F_MAG + 1] = q(magBody.y, 1000); v[Blackbox::F_MAG + 2] = q(magBody.z, 1000);
      v[Blackbox::F_GPS_VN] = q(gGps.velN, 100); v[Blackbox::F_GPS_VE] = q(gGps.velE, 100);
      Blackbox::qFrame(v);                         // chỉ chép vào hàng đợi; task "bbenc" nén + ghi PSRAM
    }

    uint32_t c5 = esp_cpu_get_cycle_count();
    stSum[0] += c1 - c0; stSum[1] += c2 - c1; stSum[2] += c3 - c2; stSum[3] += c4 - c3; stSum[4] += c5 - c4;
    stMax = max(stMax, c5 - c0);
    // dao động cao tần do D (roll, pitch): so RMS phần D với phần P, khi đang bay
    if (c.armed && c.pidOn && c.throttle > 0.2f) {
      for (int a = 0; a < 2; a++) { oscD[a] += dg.d[a] * dg.d[a]; oscP[a] += dg.p[a] * dg.p[a]; }
      oscN++; if (saturated) oscSat++;
    }
    if (nowMs - oscT >= 500) {
      oscT = nowMs;
      if (oscN > 200) {
        for (int a = 0; a < 2; a++) {
          float dr = FM::sqrt_(oscD[a] / oscN), pr = FM::sqrt_(oscP[a] / oscN);
          gFc.dRms[a] = dr; gFc.pRms[a] = pr;
          bool bad = dr > 0.06f && dr > 2.0f * pr;
          oscBad[a] = bad ? (oscBad[a] < 255 ? oscBad[a] + 1 : 255) : 0;
          if (oscBad[a] >= 4 && nowMs - oscWarnMs > 20000) {
            oscWarnMs = nowMs;
            msgPush(1, "Dao động cao tần trục %s: phần D lớn gấp %.1f lần P (%.2f) — giảm D/D_min, siết ốc khung & đế FC; ESC nên dùng DShot",
                    a ? "PITCH" : "ROLL", dr / FM::fmx(pr, 1e-4f), dr);
          }
        }
        gFc.satPct = 100.0f * oscSat / oscN;
      } else { gFc.dRms[0] = gFc.dRms[1] = gFc.pRms[0] = gFc.pRms[1] = 0; gFc.satPct = 0; }
      oscD[0] = oscD[1] = oscP[0] = oscP[1] = 0; oscN = oscSat = 0;
    }

    uint32_t us = nowUs() - t0;
    lastLoopUs = us;
    maxUs = max(maxUs, us);
    statN++;
    if (nowMs - statT >= 1000) {
      gFc.loopHz = statN * 1000.0f / (nowMs - statT);
      gFc.loopUs = us; gFc.loopMaxUs = maxUs;
      if (gFc.gyroClip != gyroClipN0) {
        if (c.armed && nowMs - gyroClipWarn > 5000) { gyroClipWarn = nowMs; msgPush(1, "Gyro chạm giới hạn ±2000 °/s (%lu mẫu) — PID và tư thế bị sai lúc đó. Giảm rates hoặc kiểm tra rung", (unsigned long)(gFc.gyroClip - gyroClipN0)); }
        gyroClipN0 = gFc.gyroClip;
      }
      const float cpm = 240.0f;                                   // chu kỳ / µs
      for (int k = 0; k < 5; k++) { gFc.loopStage[k] = stSum[k] / cpm / statN; stSum[k] = 0; }
      gFc.loopCpuMax = stMax / cpm; stMax = 0;
      uint32_t isr = isrCount; gFc.imuMiss = (isr - isrPrev) > statN ? (isr - isrPrev) - statN : 0; isrPrev = isr;
      static uint32_t slowWarn = 0;
      if (c.armed && gFc.loopHz < odrHz * 0.92f && nowMs - slowWarn > 30000) {
        slowWarn = nowMs;
        static const char* const STN[5] = {"đọc IMU", "lọc", "PID+mixer", "xuất motor", "chẩn đoán+blackbox"};
        int w = 0; for (int k = 1; k < 5; k++) if (gFc.loopStage[k] > gFc.loopStage[w]) w = k;
        msgPush(1, "Vòng rate chỉ %.0f Hz (thiết kế %lu Hz), bỏ %lu mẫu IMU/s, vòng dài nhất %.0f µs, chặng tốn nhất: %s %.0f µs — xem trang Tuning",
                gFc.loopHz, (unsigned long)odrHz, (unsigned long)gFc.imuMiss, gFc.loopCpuMax, STN[w], gFc.loopStage[w]);
      }
      statN = 0; maxUs = 0; statT = nowMs;
    }
  }
}

// ==================================================================
//  CORE 1 — task phân tích phổ cho notch động (ưu tiên thấp, chạy khi vòng rate rảnh)
// ==================================================================
void dynLoop(void*) {
  uint32_t last[3] = {micros(), micros(), micros()};
  int a = 0;
  for (;;) {
    vTaskDelay(1);                                // mỗi 1 ms một trục -> mỗi trục ~3 ms
    if (dynCfg.count <= 0 || dynA.samples() < DynNotch::N) continue;
    DynNotch::Config c = dynCfg;
    uint32_t now = micros();
    dynA.analyze(a, c, (now - last[a]) * 1e-6f);
    last[a] = now;
    // Notch theo ga: học tần số rung theo ga trung bình (đỉnh FFT roll/pitch) — ở đây thay vì trong vòng rate
    float m = motAvgShared;
    if (a < 2 && dynA.peakHz[a][0] > 0 && m > 0.15f && PRM(THR_NOTCH) > 0.5f) thrModel.add(m, dynA.peakHz[a][0], 0.006f);
    a = (a + 1) % 3;
  }
}

bool dynSpectrum(int axis, float* out, int n, float& fs) {
  if (axis < 0 || axis > 2 || n > DynNotch::HALF) return false;
  for (int i = 0; i < n; i++) out[i] = dynA.specDb[axis][i];
  fs = dynCfg.fs;
  return true;
}
} // namespace Flight
