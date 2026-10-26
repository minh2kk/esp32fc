// Hiệu chuẩn và cảm biến phụ: gyro/accel (6 mặt, mức ngang), la bàn ellipsoid + compassmot,
// baro (lọc + mốc 0 m), ESC cal, thử motor, flow cal. calStep chạy ở core 1 (chỉ khi chưa ARM).
#include "flight_int.h"

namespace Flight {

// Hiệu chuẩn la bàn ellipsoid: điểm thu khi xoay máy
static constexpr int MAGPTS = 500;
static float magPts[MAGPTS * 3]; static int magPtsN = 0;
// Compassmot: nhiễu motor lên la bàn
static double cmSum[3], cmSq; static Vec3 cmBase; static uint32_t cmN = 0; static float cmMaxThr = 0; static bool cmBaseOk = false;
static float baroTref = 25;                  // nhiệt baro lúc đặt mốc 0 m
static volatile int8_t reqAcc6Pos = -1;

// Baro (task hệ thống, core 0)
static volatile bool baroFresh = false;
static Alt::BaroFilter baroF;

// ------------------------------------------------------------------
//  Hiệu chuẩn (core 1, dùng mẫu thô)
// ------------------------------------------------------------------
void calStep(const Vec3& gyroRaw, const Vec3& accRaw) {
  if (gCal.mode == CAL_GYRO) {
    accum.x += gyroRaw.x; accum.y += gyroRaw.y; accum.z += gyroRaw.z;
    float d = fabsf(gyroRaw.x - accumPrev.x) + fabsf(gyroRaw.y - accumPrev.y) + fabsf(gyroRaw.z - accumPrev.z);
    accumVar = max(accumVar, d);
    accumPrev = gyroRaw;
    accumN++;
    gCal.progress = accumN / (float)odrHz;
    if (accumN >= odrHz) {
      if (accumVar > 25.0f) {
        msgPush(1, "Gyro cal: phát hiện chuyển động, đang thử lại...");
      } else {
        gyroBias.x = accum.x / accumN; gyroBias.y = accum.y / accumN; gyroBias.z = accum.z / accumN;
        gyroCalOk = true; gyroCalTemp = gImu.tempC;
        gCal.mode = CAL_NONE;
        msgPush(0, "Gyro cal OK: bias %.2f %.2f %.2f dps", gyroBias.x, gyroBias.y, gyroBias.z);
      }
      accum = Vec3(); accumN = 0; accumVar = 0;
    }
    return;
  }
  const uint32_t N = odrHz / 2;   // 0,5 s
  if (gCal.mode == CAL_LEVEL) {
    accum.x += (accRaw.x - PRM(ACC_OFS_X)) * PRM(ACC_SCL_X);
    accum.y += (accRaw.y - PRM(ACC_OFS_Y)) * PRM(ACC_SCL_Y);
    accum.z += (accRaw.z - PRM(ACC_OFS_Z)) * PRM(ACC_SCL_Z);
    accumN++;
    gCal.progress = accumN / (float)N;
    if (accumN >= N) {
      float ax = accum.x / accumN, ay = accum.y / accumN, az = accum.z / accumN;
      float roll = atan2f(ay, az) * RAD_TO_DEG;
      float pitch = atan2f(ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
      if (fabsf(roll) > 10 || fabsf(pitch) > 10) {
        msgPush(2, "Level cal: lệch quá 10° (R%.1f P%.1f) — đặt máy phẳng hơn", roll, pitch);
      } else {
        PRM(TRIM_ROLL) = roll; PRM(TRIM_PITCH) = pitch;
        paramsSave();
        msgPush(0, "Level cal OK: trim R%.2f° P%.2f°", roll, pitch);
      }
      gCal.mode = CAL_NONE; accum = Vec3(); accumN = 0;
    }
    return;
  }
  if (gCal.mode == CAL_ACC6 && reqAcc6Pos >= 0) {
    accum.x += accRaw.x; accum.y += accRaw.y; accum.z += accRaw.z; accumN++;
    gCal.progress = accumN / (float)N;
    if (accumN >= N) {
      uint8_t p = reqAcc6Pos;
      gCal.acc6[p].x = accum.x / accumN; gCal.acc6[p].y = accum.y / accumN; gCal.acc6[p].z = accum.z / accumN;
      gCal.acc6Done |= (1 << p);
      msgPush(0, "Accel: đã chụp mặt %d (%.2f, %.2f, %.2f)", p + 1, gCal.acc6[p].x, gCal.acc6[p].y, gCal.acc6[p].z);
      accum = Vec3(); accumN = 0; reqAcc6Pos = -1;
      if (gCal.acc6Done == 0x3F) {
        // 0:+Z (phẳng) 1:-Z (úp) 2:+X (mũi lên) 3:-X (mũi xuống) 4:+Y (cạnh phải xuống) 5:-Y (cạnh trái xuống)
        const Vec3* s = gCal.acc6;
        float ox = (s[2].x + s[3].x) / 2, oy = (s[4].y + s[5].y) / 2, oz = (s[0].z + s[1].z) / 2;
        float sx = 2.0f / (s[2].x - s[3].x), sy = 2.0f / (s[4].y - s[5].y), sz = 2.0f / (s[0].z - s[1].z);
        bool ok = sx > 0.8f && sx < 1.2f && sy > 0.8f && sy < 1.2f && sz > 0.8f && sz < 1.2f &&
                  fabsf(ox) < 0.5f && fabsf(oy) < 0.5f && fabsf(oz) < 0.5f;
        if (ok) {
          PRM(ACC_OFS_X) = ox; PRM(ACC_OFS_Y) = oy; PRM(ACC_OFS_Z) = oz;
          PRM(ACC_SCL_X) = sx; PRM(ACC_SCL_Y) = sy; PRM(ACC_SCL_Z) = sz;
          paramsSave();
          msgPush(0, "Accel cal OK: ofs %.3f %.3f %.3f  scl %.3f %.3f %.3f", ox, oy, oz, sx, sy, sz);
        } else {
          msgPush(2, "Accel cal lỗi: kết quả bất thường (sai thứ tự mặt?) — làm lại");
        }
        gCal.mode = CAL_NONE; gCal.acc6Done = 0;
      }
    }
  }
}


bool requestGyroCal()  { if (gFc.armed) return false; reqGyroCal = true; return true; }
bool requestLevelCal() { if (gFc.armed || !imuReady) return false; reqLevelCal = true; return true; }

bool acc6Start() {
  if (gFc.armed || !imuReady) return false;
  gCal.acc6Done = 0; reqAcc6Pos = -1; accum = Vec3(); accumN = 0;
  gCal.mode = CAL_ACC6;
  msgPush(0, "Accel 6 mặt: bắt đầu — đặt máy từng mặt và bấm Chụp");
  return true;
}
bool acc6Capture(uint8_t pos) {
  if (gCal.mode != CAL_ACC6 || pos > 5 || reqAcc6Pos >= 0) return false;
  accum = Vec3(); accumN = 0;
  reqAcc6Pos = pos;
  return true;
}
void calCancel() {
  if (gCal.mode == CAL_GYRO && !gyroCalOk) return;
  gCal.mode = CAL_NONE; reqAcc6Pos = -1; gCal.acc6Done = 0;
  msgPush(1, "Đã hủy hiệu chuẩn");
}

bool magCalStart() {
  if (gFc.armed || !gMag.ok) return false;
  gCal.magMin = Vec3{ 1e6, 1e6, 1e6 };
  gCal.magMax = Vec3{ -1e6, -1e6, -1e6 };
  gCal.magSamples = 0; magPtsN = 0;
  gCal.mode = CAL_MAG;
  msgPush(0, "Mag cal: xoay máy theo mọi hướng (cả 3 trục, lật úp, dựng đứng)...");
  return true;
}

// Hiệu chuẩn ellipsoid đầy đủ (hard-iron + soft-iron 3x3); không đạt thì lùi về min/max từng trục
bool magCalFinish(String& result) {
  if (gCal.mode != CAL_MAG) { result = "Chưa bắt đầu"; return false; }
  gCal.mode = CAL_NONE;
  Vec3 mn = gCal.magMin, mx = gCal.magMax;
  float rx = (mx.x - mn.x) / 2, ry = (mx.y - mn.y) / 2, rz = (mx.z - mn.z) / 2;
  if (gCal.magSamples < 300 || rx < 0.1f || ry < 0.1f || rz < 0.1f) {
    result = "Thiếu dữ liệu: hãy xoay đủ cả 3 trục";
    msgPush(2, "Mag cal lỗi: %s", result.c_str());
    return false;
  }
  MagCal::Result R;
  char b[200];
  if (MagCal::fitEllipsoid(magPts, magPtsN, R)) {
    PRM(MAG_OFS_X) = R.ofs[0]; PRM(MAG_OFS_Y) = R.ofs[1]; PRM(MAG_OFS_Z) = R.ofs[2];
    // W đưa ellipsoid về cầu bán kính trung bình (giữ nguyên độ lớn từ trường)
    PRM(MAG_SCL_X) = R.W[0][0]; PRM(MAG_SCL_Y) = R.W[1][1]; PRM(MAG_SCL_Z) = R.W[2][2];
    PRM(MAG_SI_XY) = R.W[0][1]; PRM(MAG_SI_XZ) = R.W[0][2]; PRM(MAG_SI_YZ) = R.W[1][2];
    snprintf(b, sizeof(b), "ellipsoid: tâm %.3f %.3f %.3f | trục lệch %.2f lần | sai lệch hình cầu %.1f%% (%d điểm)",
             R.ofs[0], R.ofs[1], R.ofs[2], R.axisRatio, R.fitErr * 100, magPtsN);
  } else {
    float avg = (rx + ry + rz) / 3;
    PRM(MAG_OFS_X) = (mx.x + mn.x) / 2; PRM(MAG_OFS_Y) = (mx.y + mn.y) / 2; PRM(MAG_OFS_Z) = (mx.z + mn.z) / 2;
    PRM(MAG_SCL_X) = constrain(avg / rx, 0.5f, 2.0f); PRM(MAG_SCL_Y) = constrain(avg / ry, 0.5f, 2.0f); PRM(MAG_SCL_Z) = constrain(avg / rz, 0.5f, 2.0f);
    PRM(MAG_SI_XY) = PRM(MAG_SI_XZ) = PRM(MAG_SI_YZ) = 0;
    snprintf(b, sizeof(b), "min/max (ellipsoid không đạt: %d điểm, sai lệch %.1f%%, trục lệch %.2f) | ofs %.3f %.3f %.3f",
             magPtsN, R.fitErr * 100, R.axisRatio, PRM(MAG_OFS_X), PRM(MAG_OFS_Y), PRM(MAG_OFS_Z));
  }
  paramsSave();
  result = b;
  msgPush(0, "Mag cal OK: %s", b);
  return true;
}

// ---- Compassmot: đo nhiễu từ trường do dòng motor ----
bool compassMotStart(String& err) {
  if (gFc.armed) { err = "Đang ARM"; return false; }
  if (!gMag.ok) { err = "Không có la bàn"; return false; }
  if (gCal.mode != CAL_NONE) { err = "Đang hiệu chuẩn khác"; return false; }
  for (auto& v : cmSum) v = 0; cmSq = 0; cmN = 0; cmMaxThr = 0; cmBaseOk = false;
  gCal.mode = CAL_COMPMOT; gFc.magMotPct = 0;
  msgPush(1, "COMPASSMOT: BUỘC CHẶT máy xuống đất (cánh lắp, sẽ quay mạnh). ARM, tăng ga từ từ tới 60–75%% trong ~10 s, giảm về 0 rồi DISARM");
  return true;
}
void compassMotCancel() { if (gCal.mode == CAL_COMPMOT) { gCal.mode = CAL_NONE; msgPush(1, "COMPASSMOT: đã hủy"); } }
static void compassMotFinish() {
  gCal.mode = CAL_NONE;
  if (cmN < 200 || cmMaxThr < 0.4f || cmSq < 1e-3) { msgPush(2, "COMPASSMOT: thiếu dữ liệu (%lu mẫu, ga lớn nhất %.0f%%) — cần tăng ga tới >= 60%%", (unsigned long)cmN, cmMaxThr * 100); return; }
  float k[3]; for (int i = 0; i < 3; i++) k[i] = constrain((float)(cmSum[i] / cmSq), -2.0f, 2.0f);
  PRM(MAG_MOT_X) = k[0]; PRM(MAG_MOT_Y) = k[1]; PRM(MAG_MOT_Z) = k[2];
  float field = sqrtf(cmBase.x * cmBase.x + cmBase.y * cmBase.y + cmBase.z * cmBase.z);
  gFc.magMotPct = field > 0.05f ? sqrtf(k[0] * k[0] + k[1] * k[1] + k[2] * k[2]) * cmMaxThr / field * 100 : 0;
  tcSaveReq = true;
  msgPush(gFc.magMotPct > 30 ? 2 : 0, "COMPASSMOT: nhiễu motor %.0f%% từ trường ở ga %.0f%% (%s). Đã lưu bù: %.3f %.3f %.3f G",
          gFc.magMotPct, cmMaxThr * 100, gFc.magMotPct < 15 ? "tốt" : gFc.magMotPct < 30 ? "chấp nhận được" : "QUÁ LỚN — đặt la bàn xa dây nguồn/ESC", k[0], k[1], k[2]);
}

void processMag(float x, float y, float z) {
  Vec3 raw = align(Vec3{ x, y, z }, (int)PRM(MAG_ALIGN), PRM(MAG_FLIP) > 0.5f);
  gMag.raw = raw;
  if (gCal.mode == CAL_MAG) {
    gCal.magMin.x = min(gCal.magMin.x, raw.x); gCal.magMax.x = max(gCal.magMax.x, raw.x);
    gCal.magMin.y = min(gCal.magMin.y, raw.y); gCal.magMax.y = max(gCal.magMax.y, raw.y);
    gCal.magMin.z = min(gCal.magMin.z, raw.z); gCal.magMax.z = max(gCal.magMax.z, raw.z);
    gCal.magSamples++;
    // thu điểm cho ellipsoid: chỉ lấy điểm cách điểm vừa lấy >= 0,02 G (phủ đều mặt cầu, không dồn một chỗ)
    static float lx = 1e9, ly = 1e9, lz = 1e9;
    if (magPtsN == 0) lx = ly = lz = 1e9;
    float d = fabsf(raw.x - lx) + fabsf(raw.y - ly) + fabsf(raw.z - lz);
    if (d > 0.02f && magPtsN < MAGPTS) { magPts[magPtsN * 3] = raw.x; magPts[magPtsN * 3 + 1] = raw.y; magPts[magPtsN * 3 + 2] = raw.z; magPtsN++; lx = raw.x; ly = raw.y; lz = raw.z; }
  }
  // Hiệu chỉnh: c = W·(raw − ofs), W đối xứng (đường chéo MAG_SCL_*, ngoài chéo MAG_SI_*)
  float mxo = raw.x - PRM(MAG_OFS_X), myo = raw.y - PRM(MAG_OFS_Y), mzo = raw.z - PRM(MAG_OFS_Z);
  float sxy = PRM(MAG_SI_XY), sxz = PRM(MAG_SI_XZ), syz = PRM(MAG_SI_YZ);
  Vec3 c{ PRM(MAG_SCL_X) * mxo + sxy * myo + sxz * mzo,
          sxy * mxo + PRM(MAG_SCL_Y) * myo + syz * mzo,
          sxz * mxo + syz * myo + PRM(MAG_SCL_Z) * mzo };
  // compassmot: thu dữ liệu nhiễu theo ga (đã ARM, máy buộc chặt)
  float thrNow = gFc.armed ? gFc.throttle : 0;
  if (gCal.mode == CAL_COMPMOT) {
    if (thrNow < 0.08f) { if (!cmBaseOk) { cmBase = c; cmBaseOk = true; } else { cmBase.x += (c.x - cmBase.x) * 0.05f; cmBase.y += (c.y - cmBase.y) * 0.05f; cmBase.z += (c.z - cmBase.z) * 0.05f; } }
    else if (cmBaseOk) {
      cmSum[0] += thrNow * (c.x - cmBase.x); cmSum[1] += thrNow * (c.y - cmBase.y); cmSum[2] += thrNow * (c.z - cmBase.z);
      cmSq += thrNow * thrNow; cmN++; cmMaxThr = fmaxf(cmMaxThr, thrNow);
    }
    static bool wasArmed = false;
    if (wasArmed && !gFc.armed && cmN > 0) compassMotFinish();
    wasArmed = gFc.armed;
  } else {
    c.x -= PRM(MAG_MOT_X) * thrNow; c.y -= PRM(MAG_MOT_Y) * thrNow; c.z -= PRM(MAG_MOT_Z) * thrNow;
  }
  gMag.cal = c;
  magBody = c;
  // Hướng la bàn bù nghiêng (độc lập với yaw AHRS)
  float a0 = q0, a1 = q1, a2 = q2, a3 = q3;
  float hx = 2.0f * (c.x * (0.5f - a2 * a2 - a3 * a3) + c.y * (a1 * a2 - a0 * a3) + c.z * (a1 * a3 + a0 * a2));
  float hy = 2.0f * (c.x * (a1 * a2 + a0 * a3) + c.y * (0.5f - a1 * a1 - a3 * a3) + c.z * (a2 * a3 - a0 * a1));
  float yawFlu = atan2f(a1 * a2 + a0 * a3, 0.5f - a2 * a2 - a3 * a3);
  gMag.heading = wrap360((atan2f(hy, hx) - yawFlu) * RAD_TO_DEG + PRM(MAG_DECL));
  gMag.updates++;
}

void processBaro(float pressPa, float tempC) {
  static float lastP = -1;
  if (pressPa == lastP) return;          // chip chưa có mẫu mới (đọc nhanh hơn tốc độ đo) -> bỏ qua
  lastP = pressPa;
  gBaro.pressPa = pressPa; gBaro.tempC = tempC;
  float a = 44330.0f * (1.0f - powf(pressPa / 101325.0f, 0.190295f));
  gBaro.altRaw = a;
  // ---- học trôi nhiệt baro khi máy nằm yên chưa ARM (độ cao thật không đổi -> mọi thay đổi là do nhiệt) ----
  {
    static MagCal::TempFit tf; static uint32_t t0 = 0, n = 0;
    if (PRM(TC_LEARN) > 0.5f && stillGnd && !gFc.armed && gBaro.updates > 50) {
      if (!t0 || millis() - t0 > 1200000) { tf.reset(); t0 = millis(); }          // cửa sổ tối đa 20 phút (thời tiết đổi chậm)
      if ((++n & 3) == 0) tf.add(tempC, a - PRM(BARO_TC) * (tempC - baroTref));   // sai số còn lại sau bù hiện tại
      float b, r2;
      gFc.tcBaroRange = tf.range();
      if (tf.range() >= 3.0f && tf.slope(b, r2) && r2 > 0.7f && fabsf(b) > 0.02f) {
        PRM(BARO_TC) = constrain(PRM(BARO_TC) + b, -2.0f, 2.0f); tf.reset(); t0 = millis();
        tcSaveReq = true;
        msgPush(0, "Bù nhiệt baro: BARO_TC = %.3f m/°C (độ khớp %.0f%%)", PRM(BARO_TC), r2 * 100);
      }
    } else if (gFc.armed) { tf.reset(); t0 = 0; }
  }
  a -= PRM(BARO_TC) * (tempC - baroTref);                                    // bù trôi nhiệt
  if (gBaro.updates < 20) { gBaro.groundAlt = a; baroTref = tempC; a = gBaro.altRaw; gBaro.groundAlt = a; }
  if (baroRezeroReq) { baroTref = tempC; a = gBaro.altRaw; gBaro.groundAlt = a; baroF = Alt::BaroFilter(); baroRezeroReq = false; altResetReq = true; }
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  float dtb = lastMs ? constrain((now - lastMs) * 1e-3f, 0.005f, 0.2f) : 0.025f;
  lastMs = now;
  gBaro.alt = baroF.apply(a - gBaro.groundAlt, dtb, PRM(BARO_LPF_HZ));   // median 3 mẫu + PT1 (hiển thị)
  gBaro.altFast = a - gBaro.groundAlt;                                    // cho bộ ước lượng (tự bù trễ)
  gBaro.dtAvg += (dtb - gBaro.dtAvg) * 0.05f;
  gBaro.updates++;
  baroFresh = true;
}

void baroZero() {
  if (gFc.armed) return;
  baroRezeroReq = true;
  msgPush(0, "Baro: đặt lại mốc 0 m");
}

bool motorTest(int motor, float value, String& err, bool port) {
  if (gFc.armed) { err = "Đang ARM"; return false; }
  if (gCal.mode != CAL_NONE || escCalActive) { err = "Đang hiệu chuẩn"; return false; }
  value = constrain(value, 0.0f, 0.4f);
  for (int i = 0; i < 4; i++) {
    if (motor == 0 || motor == i + 1) gMotorTest.value[i] = value;
    else if (motor > 0) gMotorTest.value[i] = 0;
  }
  gMotorTest.port = port;
  gMotorTest.lastMs = millis();
  if (!gMotorTest.active) msgPush(1, "Motor test BẮT ĐẦU — đảm bảo đã tháo cánh quạt!");
  gMotorTest.active = true;
  return true;
}

void motorStop() {
  for (auto& v : gMotorTest.value) v = 0;
  gMotorTest.active = false;
}

bool escCalBegin(String& err) {
  if (gFc.armed) { err = "Đang ARM"; return false; }
  if (Motors::proto() == Motors::DSHOT300 || Motors::proto() == Motors::DSHOT600) { err = "DShot không cần hiệu chuẩn ESC"; return false; }
  escCalValue = 1.0f;
  escCalActive = true;
  gCal.mode = CAL_ESC;
  msgPush(1, "ESC cal: đang xuất ga MAX — bây giờ cắm pin, chờ tiếng bíp");
  return true;
}
void escCalSet(float v) { if (escCalActive) escCalValue = constrain(v, 0.0f, 1.0f); }
void escCalEnd() {
  escCalValue = 0; escCalActive = false;
  if (gCal.mode == CAL_ESC) gCal.mode = CAL_NONE;
  msgPush(0, "ESC cal: kết thúc");
}

bool flowCalStart(String& err) {
  if (gFc.armed) { err = "Đang ARM"; return false; }
  if (!gRf.link) { err = "Chưa có tín hiệu MTF-01P"; return false; }
  if (!gRf.flowOk) { err = "Flow chưa hợp lệ (thiếu sáng / sàn không có hoa văn / quá gần)"; return false; }
  flowCalCmd = 1; return true;
}
void flowCalFinish() { flowCalCmd = 2; }
void flowCalCancel() { flowCalCmd = 3; }
} // namespace Flight
