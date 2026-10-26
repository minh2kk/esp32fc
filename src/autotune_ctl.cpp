// AutoTune: điều phối theo công tắc (gọi từ vòng attitude), task "atune" nhận dạng + thiết kế
// (core 0, ưu tiên thấp), áp dụng/lưu PID và báo cáo cho web. Ghi kích thích nằm ở vòng rate.
#include "flight_int.h"

namespace Flight {

static float* atWork = nullptr;                // PSRAM
static volatile int8_t atJob = -1;              // 0..2 nhận dạng trục, 3 thiết kế
static volatile bool atJobDone = false, atJobOk = false;
static const char* atWhy = "";
static ATune::Plant atPlant[3];
static ATune::Gains atGain[3];
static float atOld[3][5];
static AtuneReport atRep;
static const int AT_PIDX[3][5] = {
  {PRM_RATE_RLL_P, PRM_RATE_RLL_I, PRM_RATE_RLL_D, PRM_RATE_RLL_DMIN, PRM_RATE_RLL_F},
  {PRM_RATE_PIT_P, PRM_RATE_PIT_I, PRM_RATE_PIT_D, PRM_RATE_PIT_DMIN, PRM_RATE_PIT_F},
  {PRM_RATE_YAW_P, PRM_RATE_YAW_I, PRM_RATE_YAW_D, -1,                PRM_RATE_YAW_F}};

// Trạng thái điều phối: 0 tắt, 1 chờ đủ điều kiện, 2 đang đo, 3 đang phân tích, 4 xong (PID mới), 5 lỗi
static uint8_t atSt = 0, atAx = 0, atTries = 0;
static uint32_t atOkMs = 0, atHintMs = 0;
static bool atNeedOff = false;                 // phải gạt tắt công tắc trước khi chạy lại

// ---- AutoTune: thiết kế PID cho 3 trục từ mô hình đã nhận dạng (chạy trong task atune) ----
static bool atDesignAll() {
  bool all = true;
  for (int a = 0; a < 3; a++) {
    ATune::DesignIn di;
    di.p = atPlant[a]; di.yaw = a == 2;
    di.dType = (int)PRM(DTERM_LPF_TYPE); di.dHz = PRM(DTERM_LPF_HZ); di.d2Hz = PRM(DTERM_LPF2_HZ);
    di.tpa = constrain((float)atTpaAvg, 0.3f, 1.0f);
    ATune::aggrToLimits(PRM(AT_AGGR), di.msMax, di.mtMax);
    float P0 = atOld[a][0], I0 = atOld[a][1], D0 = atOld[a][2], Dm0 = atOld[a][3];
    di.iRatio = P0 > 1 ? constrain(I0 / P0, 0.8f, 3.0f) : 1.65f;
    di.dminRatio = (a < 2 && D0 > 0 && Dm0 > 0 && Dm0 < D0) ? constrain(Dm0 / D0, 0.4f, 1.0f) : 1.0f;
    di.ffGain = PRM(AT_FF); di.dMax = PRM(AT_DMAX);
    di.extraDelay = 0.5f / odrHz + 0.0002f;
    ATune::Gains g;
    bool ok = ATune::design(di, g);
    if (ok && PRM(TPA_MODE) < 0.5f) g.P /= di.tpa;                 // TPA cả P: bù để P hiệu dụng lúc treo đúng thiết kế
    if (ok && g.F < 0) g.F = atOld[a][4];                           // AT_FF = 0: giữ FF
    if (ok && a == 2) { g.D = atOld[a][2]; g.Dmin = 0; }            // yaw: giữ D (thường 0)
    // An toàn: mỗi lần chỉ cho TĂNG tối đa ×2,5 (giảm thì không giới hạn — giảm độ lợi luôn an toàn hơn).
    // Co P, I, D, D_min cùng một hệ số để giữ nguyên hình dạng thiết kế. Muốn tăng nữa thì chạy AutoTune lần 2.
    if (ok) {
      float k = 1;
      if (atOld[a][0] > 1 && g.P > 2.5f * atOld[a][0]) k = fminf(k, 2.5f * atOld[a][0] / g.P);
      if (a < 2 && atOld[a][2] > 1 && g.D > 2.5f * atOld[a][2]) k = fminf(k, 2.5f * atOld[a][2] / g.D);
      g.P *= k; g.I *= k; if (a < 2) { g.D *= k; g.Dmin *= k; }
      if (atOld[a][4] > 1) g.F = fminf(g.F, 3.0f * atOld[a][4]);
      atRep.ax[a].limited = k < 0.999f;
    }
    atGain[a] = g;
    all &= ok;
  }
  return all;
}

void atLoop(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    int j = atJob;
    if (j >= 0 && j < 3) atJobOk = ATune::identify(atU, atW, (int)atRecN, 1.0f / ATune::REC_HZ, atWork, atPlant[j], atWhy);
    else if (j == 3) { atJobOk = atDesignAll(); atWhy = atJobOk ? "" : "không tìm được bộ PID đạt dự trữ ổn định"; }
    atJobDone = true;
  }
}

static void atApply(bool useNew) {
  for (int a = 0; a < 3; a++)
    for (int k = 0; k < 5; k++) {
      int idx = AT_PIDX[a][k]; if (idx < 0) continue;
      const ATune::Gains& g = atGain[a];
      float nv[5] = {g.P, g.I, g.D, g.Dmin, g.F};
      paramSet(idx, useNew ? roundf(nv[k] * 10) / 10 : atOld[a][k]);
    }
}

static void atFillReport() {
  for (int a = 0; a < 3; a++) {
    auto& r = atRep.ax[a]; const auto& p = atPlant[a]; const auto& g = atGain[a];
    r.ok = p.ok && g.ok; r.A = p.A; r.tauMs = p.tau * 1000; r.dMs = p.d * 1000; r.r2 = p.r2; r.wcHz = g.wcHz; r.pm = g.pmDeg;
    float nv[5] = {g.P, g.I, g.D, g.Dmin, g.F};
    for (int k = 0; k < 5; k++) { r.oldG[k] = atOld[a][k]; r.newG[k] = roundf(nv[k] * 10) / 10; }
  }
}

bool atuneBusy() { return atSt >= 1 && atSt <= 4; }

void atuneOnDisarm(bool sw) {
  if (atSt == 4 && sw) { paramsSave(); atRep.saved = true; msgPush(0, "AUTOTUNE: đã LƯU PID mới vào bộ nhớ"); }
  else if (atSt >= 1 && atSt <= 3) msgPush(1, "AUTOTUNE: DISARM khi chưa xong — hủy, giữ PID cũ");
  if (atSt != 0) { atAxisReq = -1; atSt = 0; atNeedOff = sw; }
}

void atuneStep(bool sw, const char* why) {
  if (!sw) atNeedOff = false;
  static const char* AXN[3] = {"ROLL", "PITCH", "YAW"};
  bool okNow = why == nullptr;
  if (sw && !atNeedOff && gFc.armed) {
    switch (atSt) {
      case 0:
        if (!atJobDone && atJob >= 0) break;                       // task phân tích lần trước chưa xong
        if (!atU) {
          atU = (float*)heap_caps_malloc(ATune::MAXN * sizeof(float), MALLOC_CAP_SPIRAM);
          atW = (float*)heap_caps_malloc(ATune::MAXN * sizeof(float), MALLOC_CAP_SPIRAM);
          atWork = (float*)heap_caps_malloc(2 * ATune::MAXN * sizeof(float), MALLOC_CAP_SPIRAM);
          if (!atU || !atW || !atWork) { atU = nullptr; atSt = 5; msgPush(2, "AUTOTUNE: không cấp được bộ nhớ PSRAM"); break; }
        }
        for (int a = 0; a < 3; a++) for (int k = 0; k < 5; k++) atOld[a][k] = AT_PIDX[a][k] >= 0 ? P[AT_PIDX[a][k]] : 0;
        atAx = 0; atTries = 0; atOkMs = 0; atSt = 1; atJob = -1; atJobDone = true;
        atRep.have = false; atRep.applied = false; atRep.saved = false;
        msgPush(0, "AUTOTUNE: bật — treo ổn định (ANGLE/ALTHOLD/POSHOLD), thả cần. Máy tự lắc nhẹ từng trục ~5 s");
        break;
      case 1:
        if (okNow) {
          if (!atOkMs) atOkMs = millis() | 1;
          if (millis() - atOkMs > 1000) {
            atRecN = 0; atRecDone = false; atAxisReq = atAx; atSt = 2;
            msgPush(0, "AUTOTUNE: đang đo trục %s (%d/3)", AXN[atAx], atAx + 1);
          }
        } else {
          atOkMs = 0;
          if (millis() - atHintMs > 4000) { atHintMs = millis(); msgPush(1, "AUTOTUNE chờ: %s", why); }
        }
        break;
      case 2:
        if (!okNow) {
          atAxisReq = -1; atSt = 1; atOkMs = 0; atHintMs = millis();
          msgPush(1, "AUTOTUNE: tạm dừng (%s) — sẽ đo lại trục %s", why, AXN[atAx]);
        } else if (atRecDone) {
          atAxisReq = -1; atJob = atAx; atJobDone = false; xTaskNotifyGive(atTask); atSt = 3;
        }
        break;
      case 3:
        if (!atJobDone) break;
        if (atJob < 3) {
          const ATune::Plant& pl = atPlant[atJob];
          if (atJobOk) {
            msgPush(0, "AUTOTUNE: %s A=%.0f, motor τ=%.0f ms, trễ %.1f ms, khớp %.0f%%", AXN[atAx], pl.A, pl.tau * 1000, pl.d * 1000, pl.r2 * 100);
            atAx++; atTries = 0; atOkMs = 0;
            if (atAx < 3) atSt = 1;
            else { atJob = 3; atJobDone = false; xTaskNotifyGive(atTask); }
          } else {
            msgPush(1, "AUTOTUNE: %s chưa đạt: %s (khớp %.0f%%)%s", AXN[atAx], atWhy, pl.r2 * 100, atTries == 0 ? " — đo lại" : "");
            if (++atTries >= 2) { atSt = 5; msgPush(2, "AUTOTUNE: thất bại — giữ PID cũ. Giảm rung / chờ lặng gió / tăng AT_RATE"); }
            else { atSt = 1; atOkMs = 0; }
          }
        } else {
          if (atJobOk) {
            atFillReport(); atApply(true);
            atRep.have = true; atRep.applied = true; atRep.saved = false; atSt = 4;
            for (int a = 0; a < 3; a++)
              msgPush(0, "AUTOTUNE %s: P %.0f→%.0f  I %.0f→%.0f  D %.0f→%.0f  FF %.0f→%.0f (cắt %.0f Hz, dự trữ pha %.0f°)%s", AXN[a],
                      atOld[a][0], atRep.ax[a].newG[0], atOld[a][1], atRep.ax[a].newG[1], atOld[a][2], atRep.ax[a].newG[2],
                      atOld[a][4], atRep.ax[a].newG[4], atRep.ax[a].wcHz, atRep.ax[a].pm,
                      atRep.ax[a].limited ? " — đã giới hạn tăng ×2,5, chạy AutoTune lần nữa để tiếp" : "");
            msgPush(0, "AUTOTUNE: XONG — đang bay bằng PID mới. Giữ công tắc rồi hạ cánh + DISARM để LƯU; gạt tắt = trả PID cũ");
          } else { atSt = 5; msgPush(2, "AUTOTUNE: %s — giữ PID cũ", atWhy); }
        }
        break;
      default: break;
    }
  } else if (atSt != 0 && gFc.armed) {
    atAxisReq = -1;
    if (atSt == 4) { atApply(false); atRep.applied = false; msgPush(1, "AUTOTUNE: tắt — đã trả PID cũ (kết quả vẫn xem/lưu được ở trang PID)"); }
    else if (atSt != 5) msgPush(1, "AUTOTUNE: hủy — giữ PID cũ");
    atSt = 0;
  }
  gFc.atState = atSt; gFc.atAxis = atAx; gFc.atAmp = atAmpNow;
  gFc.atProg = atSt == 2 ? (uint8_t)(atRecN * 100 / ATune::MAXN) : atSt == 4 ? 100 : 0;
  atRep.state = atSt; atRep.axis = atAx; atRep.prog = gFc.atProg; atRep.amp = atAmpNow;
}

const AtuneReport& atuneReport() { return atRep; }

bool atuneSave(String& err) {
  if (gFc.armed) { err = "Đang ARM"; return false; }
  if (!atRep.have) { err = "Chưa có kết quả AutoTune"; return false; }
  for (int a = 0; a < 3; a++)
    for (int k = 0; k < 5; k++) if (AT_PIDX[a][k] >= 0) paramSet(AT_PIDX[a][k], atRep.ax[a].newG[k]);
  paramsSave(); atRep.saved = true; atRep.applied = true;
  msgPush(0, "AUTOTUNE: đã áp dụng + lưu PID mới (từ web)");
  return true;
}

} // namespace Flight
