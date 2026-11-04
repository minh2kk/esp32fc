#pragma once
// Các bộ phát hiện an toàn (thuần C++, chạy trong vòng attitude 500 Hz). Kiểm chứng: test/sim_safety.cpp
//  * CrashDetector  — va chạm (gia tốc lớn rồi nằm im), lật ngửa kéo dài, mất bám lệnh kéo dài,
//                     nằm nghiêng/ngửa trên đất (kể cả đổ nhẹ, kể cả trước khi cất cánh) -> DISARM
//  * YawSpin        — xoáy yaw mất kiểm soát (> ngưỡng) -> bỏ lệnh roll/pitch/yaw, dồn toàn lực dừng xoay
//  * MotorFail      — một motor phải chạy ~100% kéo dài mà máy vẫn lệch -> nghi motor/ESC/cánh hỏng -> hạ cánh
//  * BattMonitor    — sụt áp kéo dài dưới ngưỡng + ước lượng thời gian bay còn lại theo độ dốc điện áp
//  * Fence          — hàng rào ảo: bán kính và độ cao so với home
#include <math.h>
#include "fastmath.h"
#include <stdint.h>

namespace Safety {


// ------------------------------------------------------------------
struct CrashConfig { float impactG = 4.0f; float upsideS = 1.0f; float trackDps = 350.0f, trackS = 0.6f; };
struct CrashDetector {
  // accG: |gia tốc| đã lọc thông thấp (g); gyroDps: |gyro| (dps); tiltDeg: góc nghiêng (0 = thẳng, 180 = ngửa)
  // spErr: |setpoint - gyro| lớn nhất roll/pitch (dps); acro: đang ACRO (cho phép lật có chủ đích)
  uint8_t why = 0;                 // 1 va chạm, 2 lật ngửa, 3 mất bám lệnh, 4 nằm nghiêng trên đất
  float impactT = -1, upT = 0, trkT = 0, calmT = 0;
  float sx = 0, sy = 0, sz = 1, sg = 0, sideT = 0;   // bộ lọc 2 Hz cho phép kiểm tra "nằm trên đất"
  void reset() { why = 0; impactT = -1; upT = trkT = calmT = 0; sideT = 0; }

  // 4) Nằm trên đất mà không đứng thẳng (đổ nghiêng nhẹ, mắc cỏ lúc cất cánh, hạ cánh bị vấp...).
  // Vật lý: khi bay, gia tốc kế chỉ đo được LỰC ĐẨY (dọc trục Z thân) + lực cản nhỏ, nên vectơ lực riêng luôn gần trục
  // Z thân, bất kể máy nghiêng bao nhiêu hay đang ACRO. Khi nằm trên đất, mặt đất đỡ máy -> vectơ ~1 g nằm lệch hẳn
  // khỏi trục Z thân (nằm nghiêng: dọc trục X/Y; ngửa: −Z). Điều kiện (sau lọc 2 Hz để bỏ rung / cánh đập đất):
  //   |a| ≈ 1 g, thành phần Z thân < 0,5·|a| (lệch > 60°), máy không xoay (< 40 °/s), vận tốc đứng ~0 -> liên tục holdS.
  // Chạy cả khi chưa cất cánh. Không cần va mạnh, không phụ thuộc chế độ bay.
  // Chi phí: vài phép nhân/cộng, chạy ở vòng tư thế core 0 (~500 Hz) — vòng rate core 1 không đổi.
  // ax, ay, az: accel thân (g, đã lọc nhẹ), aG = |a|, gyroDps = |gyro|, vz: vận tốc đứng ước lượng (m/s)
  bool onGround(float ax, float ay, float az, float aG, float gyroDps, float vz, float holdS, float dt) {
    const float k = dt * 12.566f > 1.0f ? 1.0f : dt * 12.566f;          // 2 Hz
    sx += (ax - sx) * k; sy += (ay - sy) * k; sz += (az - sz) * k; sg += (gyroDps - sg) * k;
    const float n2 = sx * sx + sy * sy + sz * sz;                        // |a|² sau lọc (tránh sqrt)
    const bool side = n2 > 0.75f * 0.75f && n2 < 1.25f * 1.25f &&        // ~1 g: đang được đỡ, không bay/rơi
                      (sz < 0 || sz * sz < 0.25f * n2) &&                // lệch trục Z thân > 60°
                      sg < 40.0f && fabsf(vz) < 1.5f;
    (void)aG;
    sideT = side ? sideT + dt : 0;
    if (sideT > holdS) { why = 4; sideT = 0; return true; }
    return false;
  }
  // motAvg: trung bình 4 motor (0..1)
  bool update(const CrashConfig& c, float accG, float gyroDps, float tiltDeg, float spErr, bool acro, bool airborne, float dt, float motAvg = 0.5f) {
    if (!airborne) { reset(); return false; }
    // 1) va chạm: gia tốc vượt ngưỡng, trong 1,5 s sau đó máy nằm im (gyro < 30 dps, |a| ~ 1 g) liên tục 0,3 s
    if (accG > c.impactG) { impactT = 0; calmT = 0; }
    if (impactT >= 0) {
      impactT += dt;
      bool calm = gyroDps < 30.0f && fabsf(accG - 1.0f) < 0.3f;
      calmT = calm ? calmT + dt : 0;
      if (calmT > 0.3f) { why = 1; return true; }
      if (impactT > 1.5f) impactT = -1;
    }
    // 2) lật ngửa (> 110°) kéo dài; ACRO thì chỉ tính khi máy không còn xoay (không phải đang flip)
    bool up = tiltDeg > 110.0f && (!acro || gyroDps < 60.0f);
    upT = up ? upT + dt : 0;
    if (upT > (acro ? 2.0f * c.upsideS : c.upsideS)) { why = 2; return true; }
    // 3) mất bám lệnh: sai lệch lớn mà máy gần như không quay (cánh gãy, kẹt trong cành cây, motor không chạy)
    // Không tính khi cả 4 motor đều gần tối đa (trung bình > 0,8): máy THIẾU LỰC ĐẨY (pin kiệt, quá tải, gió) chứ không
    // phải gãy cánh / kẹt cành — gãy cánh thì một motor 100 % còn các motor khác thấp. Tắt motor lúc đó = rơi tự do
    // (04/11/2026: nghi pin kiệt cuối chuyến làm máy nghiêng không gỡ được -> bị tắt motor giữa trời).
    bool trk = spErr > c.trackDps && gyroDps < 0.3f * spErr && motAvg < 0.8f;
    trkT = trk ? trkT + dt : 0;
    if (trkT > c.trackS) { why = 3; return true; }
    return false;
  }
};

// ------------------------------------------------------------------
// Xoáy yaw: |yaw rate| > thr -> bật, < thr/2 -> tắt. Khi bật: setpoint roll/pitch/yaw = 0 (giữ phẳng), ưu tiên dừng xoay.
struct YawSpin {
  bool active = false;
  bool update(float yawRateDps, float thr) {
    float a = fabsf(yawRateDps);
    if (!active && a > thr) active = true;
    else if (active && a < 0.5f * thr) active = false;
    return active;
  }
};

// ------------------------------------------------------------------
// Motor hỏng: motor i >= 0,95 liên tục 1,5 s, trung bình 3 motor còn lại < 0,75 và máy lệch > 15° (hoặc đang xoay
// mất kiểm soát) -> nghi motor/ESC/cánh của motor đối diện chéo hỏng.
struct MotorFail {
  float t = 0; int8_t idx = -1;
  bool update(const float m[4], float tiltErrDeg, bool airborne, float dt) {
    if (!airborne) { t = 0; return false; }
    int hi = 0; for (int i = 1; i < 4; i++) if (m[i] > m[hi]) hi = i;
    float others = 0; for (int i = 0; i < 4; i++) if (i != hi) others += m[i];
    others /= 3;
    bool bad = m[hi] >= 0.95f && others < 0.75f && tiltErrDeg > 15.0f;
    t = bad ? t + dt : 0;
    if (t > 1.5f) { idx = (int8_t)((hi + 2) & 3); return true; }   // motor yếu thường là motor chéo đối diện
    return false;
  }
};

// ------------------------------------------------------------------
// Pin: (1) điện áp cell (đã lọc) dưới ngưỡng liên tục 3 s -> nguy hiểm thật (không phải sụt áp thoáng qua khi đẩy ga)
//      (2) ước lượng thời gian còn lại: hồi quy tuyến tính điện áp cell theo thời gian (cửa sổ ~45 s, quên dần)
struct BattMonitor {
  float critT = 0;
  double sw = 0, st = 0, sv = 0, stt = 0, stv = 0;  // tổng có trọng số (quên dần)
  float t = 0, slope = 0, remainS = -1;
  void reset() { critT = 0; sw = st = sv = stt = stv = 0; t = 0; slope = 0; remainS = -1; }
  // cellV: điện áp cell đã lọc; crit: ngưỡng; flying: đang bay
  bool update(float cellV, float crit, bool flying, float dt) {
    critT = (flying && cellV > 0.5f && cellV < crit) ? critT + dt : 0;
    if (flying && cellV > 0.5f) {
      t += dt;
      double f = exp(-dt / 45.0);              // quên dần, ~45 s
      sw = sw * f + dt; st = st * f + t * dt; sv = sv * f + cellV * dt; stt = stt * f + (double)t * t * dt; stv = stv * f + (double)t * cellV * dt;
      double den = sw * stt - st * st;
      if (sw > 15.0 && den > 1e-6) {
        slope = (float)((sw * stv - st * sv) / den);   // V/s (âm khi xả)
        float vNow = (float)((sv - slope * st) / sw) + slope * t;   // giá trị đường hồi quy tại thời điểm hiện tại
        remainS = slope < -1e-5f ? (vNow - crit) / -slope - 22.0f : -1;
        if (remainS < 0 && slope < -1e-5f) remainS = 0;
      }
    }
    return critT > 3.0f;
  }
};

// ------------------------------------------------------------------
struct FenceConfig { float radius = 0, alt = 0; };   // 0 = tắt
struct Fence {
  uint8_t why = 0;    // 1 bán kính, 2 độ cao
  bool update(const FenceConfig& c, float distM, bool distValid, float altM) {
    why = 0;
    if (c.radius > 1 && distValid && distM > c.radius) why = 1;
    else if (c.alt > 1 && altM > c.alt) why = 2;
    return why != 0;
  }
};

}  // namespace Safety
