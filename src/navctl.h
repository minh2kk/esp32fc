#pragma once
// Điều hướng ngang: ước lượng vị trí/vận tốc (accel + GPS) và bộ giữ vị trí (PosHold).
// Thuần C++ để chạy thử trên PC: test/sim_pos.cpp
//
// Khung tọa độ: N (bắc thật), E (đông), đơn vị m, m/s, m/s². Gốc = điểm GPS tốt đầu tiên.
#include <math.h>
#include "fastmath.h"
#include "kf3.h"
#include <stdint.h>

namespace Nav {

inline float len2(float a, float b) { return sqrtf(a * a + b * b); }
constexpr float G = 9.80665f;

// ------------------------------------------------------------------
//  Ước lượng: bộ lọc bù bậc 3 mỗi trục, bù trễ GPS bằng bộ đệm lịch sử
// ------------------------------------------------------------------
struct EstConfig {
  float delayS = 0.10f;      // trễ GPS (s)
  float wPos = 1.0f;         // tốc độ kéo vị trí về GPS (1/s)
  float wVel = 3.0f;         // tốc độ kéo vận tốc về GPS (1/s)
  float wBias = 0.4f;        // tốc độ học bias accel (1/s²)
  float glitchM = 20.0f;     // sai lệch vị trí lớn hơn => coi là nhảy GPS
  // Chế độ Kalman (EKF_ENABLE): độ lệch chuẩn phép đo (m, m/s) và cổng loại mẫu (số σ)
  float posSd = 1.0f, velSd = 0.3f, gate = 5.0f;
};

class Estimator {
 public:
  float pos[2] = {0, 0}, vel[2] = {0, 0}, bias[2] = {0, 0};
  bool valid = false;
  uint32_t glitches = 0;
  float lastInnovPos = 0, lastInnovVel = 0;
  // Đặt lại vị trí theo GPS sau khi GPS lệch kéo dài: tăng resets, resetD = độ dời (m). Bộ giữ vị trí dời điểm giữ
  // theo cùng độ dời để máy KHÔNG bay theo bước nhảy của khung tọa độ.
  uint32_t resets = 0; float resetD[2] = {0, 0};

  // ---- Chế độ Kalman ----
  bool kf = false; float qa = 0.25f, qb = 1e-4f;   // mật độ nhiễu gia tốc / bước ngẫu nhiên bias
  Kf3::Axis ax[2];
  float nisPos = 0, nisVel = 0;                     // NIS gần nhất (≈ 1 là bình thường; > gate² = loại)
  void kfConfig(bool on, float accSd, float biasSd) {
    if (on && !kf) for (auto& a : ax) a.init(4.0f, 1.0f, 0.04f);
    kf = on; qa = accSd * accSd; qb = biasSd * biasSd;
  }
  float posSd() const { return kf ? fmaxf(ax[0].posSd(), ax[1].posSd()) : -1.0f; }
  float velSd() const { return kf ? fmaxf(ax[0].velSd(), ax[1].velSd()) : -1.0f; }

  void reset(float pn, float pe, float vn, float ve) {
    if (kf) for (auto& a : ax) a.init(4.0f, 1.0f, 0.04f);
    pos[0] = pn; pos[1] = pe; vel[0] = vn; vel[1] = ve; bias[0] = bias[1] = 0;
    for (auto& h : hist_) { h.p[0] = pn; h.p[1] = pe; h.v[0] = vn; h.v[1] = ve; }
    histT_ = 0; tSinceGps_ = 0; valid = true; badRun_ = 0;
  }
  void invalidate() { valid = false; }

  // aN, aE: gia tốc đất thật (m/s², đã trừ trọng lực); dt: bước thời gian
  void predict(float aN, float aE, float dt) {
    if (!valid) return;
    float a[2] = { clampf(aN - bias[0], -30, 30), clampf(aE - bias[1], -30, 30) };
    for (int i = 0; i < 2; i++) {
      pos[i] += vel[i] * dt + 0.5f * a[i] * dt * dt;
      vel[i] += a[i] * dt;
    }
    tSinceGps_ += dt;
    // lưu lịch sử mỗi 10 ms
    histAcc_ += dt;
    if (histAcc_ >= 0.01f) {
      if (kf) for (auto& x : ax) x.predict(histAcc_, qa, qb);   // hiệp phương sai: mỗi 10 ms là đủ
      histAcc_ = 0;
      histT_ = (histT_ + 1) % N;
      hist_[histT_].p[0] = pos[0]; hist_[histT_].p[1] = pos[1];
      hist_[histT_].v[0] = vel[0]; hist_[histT_].v[1] = vel[1];
    }
    if (tSinceGps_ > 1.5f) valid = false;          // mất GPS quá 1,5 s => không tin vị trí
  }

  // Mẫu GPS mới. dtg: khoảng thời gian từ mẫu trước. accW: hệ số tin cậy (0..1) theo hAcc.
  // Trả về false nếu mẫu bị loại (nhảy GPS).
  bool correct(const EstConfig& c, float pn, float pe, float vn, float ve, float dtg, float accW) {
    if (!valid) { reset(pn, pe, vn, ve); return true; }
    if (kf) return correctKf(c, pn, pe, vn, ve);
    int lag = (int)(c.delayS / 0.01f + 0.5f);
    if (lag >= N) lag = N - 1;
    const Hist& h = hist_[(histT_ - lag + N) % N];
    float ep[2] = { pn - h.p[0], pe - h.p[1] };
    float ev[2] = { vn - h.v[0], ve - h.v[1] };
    lastInnovPos = len2(ep[0], ep[1]); lastInnovVel = len2(ev[0], ev[1]);
    if (lastInnovPos > c.glitchM) {
      glitches++;
      if (++badRun_ >= 20) {                        // 2 s liên tục lệch => GPS đúng, mình sai: đặt lại (báo độ dời)
        resetD[0] = pn - h.p[0]; resetD[1] = pe - h.p[1]; resets++;
        float p0 = pos[0] + resetD[0], p1 = pos[1] + resetD[1], v0 = vel[0], v1 = vel[1], b0 = bias[0], b1 = bias[1];
        reset(p0, p1, v0, v1); bias[0] = b0; bias[1] = b1;    // giữ vận tốc + bias (vẫn đúng), chỉ dời vị trí
        return false;
      }
      // Vị trí nhảy (đa đường, che khuất) nhưng vận tốc Doppler vẫn khớp: dùng vận tốc để không trôi và giữ ước
      // lượng hợp lệ. Trước đây sau 1,5 s ước lượng mất hiệu lực -> bỏ giữ vị trí, máy trôi theo gió (SITL: 17 m).
      if (lastInnovVel < 1.0f) {
        tSinceGps_ = 0;
        float kv = clampf(c.wVel * clampf(dtg, 0.02f, 0.5f) * accW, 0, 0.8f), kb = clampf(c.wBias * clampf(dtg, 0.02f, 0.5f) * accW, 0, 0.2f);
        for (int i = 0; i < 2; i++) { vel[i] += kv * ev[i]; bias[i] = clampf(bias[i] - kb * ev[i], -2.0f, 2.0f); }
        for (auto& hh : hist_) for (int i = 0; i < 2; i++) hh.v[i] += kv * ev[i];
      }
      return false;
    }
    badRun_ = 0;
    tSinceGps_ = 0;
    dtg = clampf(dtg, 0.02f, 0.5f);
    float kp = clampf(c.wPos * dtg * accW, 0, 0.5f);
    float kv = clampf(c.wVel * dtg * accW, 0, 0.8f);
    float kb = clampf(c.wBias * dtg * accW, 0, 0.2f);
    for (int i = 0; i < 2; i++) {
      pos[i] += kp * ep[i];
      vel[i] += kv * ev[i] + 0.5f * kp * ep[i];
      bias[i] = clampf(bias[i] - kb * ev[i], -2.0f, 2.0f);
      // dịch toàn bộ lịch sử theo phần sửa để lần sau so sánh đúng
    }
    for (auto& hh : hist_) {
      for (int i = 0; i < 2; i++) { hh.p[i] += kp * ep[i]; hh.v[i] += kv * ev[i] + 0.5f * kp * ep[i]; }
    }
    return true;
  }
  float ageS() const { return tSinceGps_; }

  // Vận tốc từ optical flow (m/s, bắc/đông). Chỉ sửa vận tốc + bias accel, không sửa vị trí (vị trí trôi chậm
  // nhưng giữ tại chỗ rất chặt). delayS: trễ của flow so với accel. gate: lệch vận tốc lớn hơn (m/s) = bỏ mẫu.
  bool correctVel(const EstConfig& c, float vn, float ve, float dtm, float w, float delayS, float gate = 2.5f) {
    if (!valid) { reset(pos[0], pos[1], vn, ve); return true; }
    int lag = (int)(delayS / 0.01f + 0.5f);
    if (lag >= N) lag = N - 1;
    const Hist& h = hist_[(histT_ - lag + N) % N];
    float ev[2] = { vn - h.v[0], ve - h.v[1] };
    lastInnovVel = len2(ev[0], ev[1]);
    if (kf) {                                       // độ lệch chuẩn flow ~ 0,4 / w (w = FLOW_VEL_W × chất lượng: 4 -> 0,1 m/s)
      float sd = clampf(0.4f / fmaxf(w, 0.1f), 0.05f, 2.0f), R = sd * sd;
      float n0 = ev[0] * ev[0] / ax[0].S(1, R), n1 = ev[1] * ev[1] / ax[1].S(1, R);
      nisVel = 0.5f * (n0 + n1);
      if (n0 > c.gate * c.gate || n1 > c.gate * c.gate || lastInnovVel > gate * 2) { flowRejects++; return false; }
      for (int i = 0; i < 2; i++) { float d[3]; ax[i].update(1, ev[i], R, d); applyKf(i, d); }
      tSinceGps_ = 0;
      return true;
    }
    if (lastInnovVel > gate) { flowRejects++; return false; }
    dtm = clampf(dtm, 0.005f, 0.2f);
    float kv = clampf(w * dtm, 0, 0.5f);
    float kb = clampf(c.wBias * dtm * 1.5f, 0, 0.1f);
    for (int i = 0; i < 2; i++) {
      vel[i] += kv * ev[i];
      bias[i] = clampf(bias[i] - kb * ev[i], -2.0f, 2.0f);
    }
    for (auto& hh : hist_) for (int i = 0; i < 2; i++) hh.v[i] += kv * ev[i];
    tSinceGps_ = 0;
    return true;
  }
  uint32_t flowRejects = 0;

 private:
  // Sửa trạng thái trục i theo dx = [dp, dv, db] và dịch cả lịch sử (để lần so sánh trễ sau vẫn đúng)
  void applyKf(int i, const float d[3]) {
    pos[i] += d[0]; vel[i] += d[1]; bias[i] = clampf(bias[i] + d[2], -2.0f, 2.0f);
    for (auto& hh : hist_) { hh.p[i] += d[0]; hh.v[i] += d[1]; }
  }
  // GPS theo Kalman: sai lệch so với trạng thái lúc GPS đo (bù trễ), độ tin theo hAcc / sAcc, cổng NIS từng trục.
  bool correctKf(const EstConfig& c, float pn, float pe, float vn, float ve) {
    int lag = (int)(c.delayS / 0.01f + 0.5f);
    if (lag >= N) lag = N - 1;
    const Hist& h = hist_[(histT_ - lag + N) % N];
    float ep[2] = { pn - h.p[0], pe - h.p[1] };
    float ev[2] = { vn - h.v[0], ve - h.v[1] };
    lastInnovPos = len2(ep[0], ep[1]); lastInnovVel = len2(ev[0], ev[1]);
    const float Rp = c.posSd * c.posSd, Rv = c.velSd * c.velSd, g2 = c.gate * c.gate;
    float np[2], nv[2];
    for (int i = 0; i < 2; i++) { np[i] = ep[i] * ep[i] / ax[i].S(0, Rp); nv[i] = ev[i] * ev[i] / ax[i].S(1, Rv); }
    nisPos = 0.5f * (np[0] + np[1]); nisVel = 0.5f * (nv[0] + nv[1]);
    bool velOk = nv[0] < g2 && nv[1] < g2;
    if (np[0] > g2 || np[1] > g2 || lastInnovPos > c.glitchM) {
      glitches++;
      if (++badRun_ >= 20) {                        // 2 s liên tục lệch => GPS đúng, mình sai: đặt lại (báo độ dời)
        resetD[0] = pn - h.p[0]; resetD[1] = pe - h.p[1]; resets++;
        float p0 = pos[0] + resetD[0], p1 = pos[1] + resetD[1], v0 = vel[0], v1 = vel[1], b0 = bias[0], b1 = bias[1];
        reset(p0, p1, v0, v1); bias[0] = b0; bias[1] = b1;
        return false;
      }
      if (velOk) {                                  // vị trí nhảy nhưng Doppler khớp: vẫn dùng vận tốc
        tSinceGps_ = 0;
        for (int i = 0; i < 2; i++) { float d[3]; ax[i].update(1, ev[i], Rv, d); applyKf(i, d); }
      }
      return false;
    }
    badRun_ = 0; tSinceGps_ = 0;
    for (int i = 0; i < 2; i++) {
      float d[3];
      ax[i].update(0, ep[i], Rp, d); applyKf(i, d);
      if (velOk) { float y = ev[i] - d[1]; ax[i].update(1, y, Rv, d); applyKf(i, d); }
    }
    return true;
  }
  static constexpr int N = 64;                     // 0,64 s lịch sử
  struct Hist { float p[2], v[2]; } hist_[N] = {};
  int histT_ = 0; float histAcc_ = 0, tSinceGps_ = 0; int badRun_ = 0;
};

// ------------------------------------------------------------------
//  Bộ giữ vị trí: vị trí -> vận tốc -> gia tốc -> góc nghiêng
// ------------------------------------------------------------------
struct CtrlConfig {
  float posP = 1.0f;          // (1/s)
  float velP = 3.0f;          // (m/s² trên m/s)
  float velI = 1.0f;          // (m/s² trên m)
  float velIMax = 2.0f;       // (m/s²) đủ bù gió ~ 10 m/s
  float maxSpeed = 5.0f;      // tốc độ tối đa khi gạt cần (m/s)
  float accel = 3.0f;         // gia tốc/giảm tốc tối đa của setpoint (m/s²)
  float maxBankDeg = 25.0f;   // góc nghiêng tối đa
  float stickDb = 0.10f;      // vùng chết cần (0..1)
  float outHz = 3.0f;         // lọc góc nghiêng ra (Hz), 0 = tắt: vận tốc ước lượng được GPS sửa theo bước 10 Hz -> góc giật
};

class Controller {
 public:
  bool active = false, braking = false;
  float tgt[2] = {0, 0}, velSp[2] = {0, 0}, accSp[2] = {0, 0}, iTerm[2] = {0, 0};
  float tgtVel[2] = {0, 0};     // vận tốc của mục tiêu (orbit / follow / cruise): dẫn trước, không bám trễ
  float accF[2] = {0, 0};       // gia tốc mong muốn sau lọc (ra góc nghiêng)

  // Bật PosHold: giữ tại điểm dừng dự kiến để không bị giật ngược
  void engage(const CtrlConfig& c, const float pos[2], const float vel[2]) {
    active = true;
    velSp[0] = vel[0]; velSp[1] = vel[1];
    iTerm[0] = iTerm[1] = 0; tgtVel[0] = tgtVel[1] = 0; accF[0] = accF[1] = 0;
    setStopTarget(c, pos, vel);
  }
  void disengage() { active = false; }
  void holdHere(const float pos[2]) { tgt[0] = pos[0]; tgt[1] = pos[1]; braking = false; tgtVel[0] = tgtVel[1] = 0; }
  void setTarget(float n, float e) { tgt[0] = n; tgt[1] = e; braking = false; tgtVel[0] = tgtVel[1] = 0; }
  // Mục tiêu di động: vị trí + vận tốc của nó
  void setMovingTarget(float n, float e, float vn, float ve) { tgt[0] = n; tgt[1] = e; tgtVel[0] = vn; tgtVel[1] = ve; braking = false; }

  // stickFwd/Right: -1..1. headingDeg: hướng mũi (độ, theo kim đồng hồ từ bắc thật).
  // Trả về góc mong muốn (độ) theo quy ước: roll + = nghiêng phải, pitch + = ngóc mũi.
  void update(const CtrlConfig& c, const float pos[2], const float vel[2], float stickFwd, float stickRight,
              float headingDeg, float dt, float& rollDeg, float& pitchDeg) {
    float h = headingDeg * 0.01745329f, ch = cosf(h), sh = sinf(h);
    // ---- cần điều khiển -> vận tốc mong muốn ----
    auto shape = [&](float s) {
      float a = fabsf(s);
      if (a <= c.stickDb) return 0.0f;
      return (s > 0 ? 1.0f : -1.0f) * (a - c.stickDb) / (1.0f - c.stickDb);
    };
    float sf = shape(stickFwd), sr = shape(stickRight);
    float vDes[2];
    bool sticks = sf != 0 || sr != 0;
    if (sticks) {
      float bf = sf * c.maxSpeed, br = sr * c.maxSpeed;
      vDes[0] = bf * ch - br * sh;                // thân -> đất
      vDes[1] = bf * sh + br * ch;
      tgt[0] = pos[0]; tgt[1] = pos[1];           // mục tiêu bám theo máy
      braking = true;
    } else {
      if (braking) {                              // vừa thả cần: chọn điểm dừng dự kiến
        setStopTarget(c, pos, vel);
        braking = false;
      }
      float ex = tgt[0] - pos[0], ey = tgt[1] - pos[1], d = len2(ex, ey);
      // P vị trí, giới hạn để có thể dừng kịp với gia tốc cho phép: v <= sqrt(2 a d)
      float vMax = fminf(c.maxSpeed, sqrtf(2.0f * c.accel * d));
      float v = fminf(c.posP * d, vMax);
      vDes[0] = (d > 1e-3f ? ex / d * v : 0) + tgtVel[0];
      vDes[1] = (d > 1e-3f ? ey / d * v : 0) + tgtVel[1];
      float vm = len2(vDes[0], vDes[1]), lim = c.maxSpeed + len2(tgtVel[0], tgtVel[1]);
      if (vm > lim) { vDes[0] *= lim / vm; vDes[1] *= lim / vm; }
    }
    // ---- giới hạn gia tốc của setpoint vận tốc (mượt, không giật) ----
    float dvx = vDes[0] - velSp[0], dvy = vDes[1] - velSp[1], dv = len2(dvx, dvy), dvMax = c.accel * dt;
    if (dv > dvMax) { dvx *= dvMax / dv; dvy *= dvMax / dv; }
    float ffx = dvx / dt, ffy = dvy / dt;         // gia tốc feedforward
    velSp[0] += dvx; velSp[1] += dvy;

    // ---- vòng vận tốc ----
    float aMax = G * tanf(c.maxBankDeg * 0.01745329f);
    float a[2];
    for (int i = 0; i < 2; i++) {
      float ev = velSp[i] - vel[i];
      a[i] = c.velP * ev + iTerm[i] + (i ? ffy : ffx);
    }
    float am = len2(a[0], a[1]);
    bool sat = am > aMax;
    if (sat) { a[0] *= aMax / am; a[1] *= aMax / am; }
    for (int i = 0; i < 2; i++) {
      float ev = velSp[i] - vel[i];
      if (!sat || ev * iTerm[i] < 0) iTerm[i] += c.velI * ev * dt;     // anti-windup
    }
    float im = len2(iTerm[0], iTerm[1]);
    if (im > c.velIMax) { iTerm[0] *= c.velIMax / im; iTerm[1] *= c.velIMax / im; }
    // Lọc PT1 đầu ra: GPS 10 Hz sửa vận tốc ước lượng theo từng bước, nhân NAV_VEL_P thành góc nghiêng giật 10 lần/giây
    // (SITL: ~0,8° RMS ở dải 3–20 Hz -> motor rung; 3 Hz: 0,3°). Trễ ~50 ms, vòng vị trí (~0,5 Hz) gần như không ảnh hưởng.
    if (c.outHz > 0) {
      float k = 1.0f - expf(-6.2831853f * c.outHz * dt);
      accF[0] += (a[0] - accF[0]) * k; accF[1] += (a[1] - accF[1]) * k;
      a[0] = accF[0]; a[1] = accF[1];
    }
    accSp[0] = a[0]; accSp[1] = a[1];

    // ---- gia tốc đất -> góc nghiêng theo hướng mũi ----
    float aFwd = a[0] * ch + a[1] * sh;
    float aRight = -a[0] * sh + a[1] * ch;
    pitchDeg = -atanf(aFwd / G) * 57.29578f;      // chúc mũi để tiến
    rollDeg = atanf(aRight * cosf(pitchDeg * 0.01745329f) / G) * 57.29578f;
  }

 private:
  void setStopTarget(const CtrlConfig& c, const float pos[2], const float vel[2]) {
    float v = len2(vel[0], vel[1]);
    float s = v * v / (2.0f * c.accel);          // quãng đường phanh
    tgt[0] = pos[0] + (v > 0.05f ? vel[0] / v * s : 0);
    tgt[1] = pos[1] + (v > 0.05f ? vel[1] / v * s : 0);
  }
};

// ------------------------------------------------------------------
//  RTH (Return To Home): leo -> bay về -> chờ trên home -> hạ cánh
// ------------------------------------------------------------------
enum RthState : uint8_t { RTH_IDLE = 0, RTH_CLIMB = 1, RTH_FLY = 2, RTH_LOITER = 3, RTH_LAND = 4, RTH_ABORT = 5 };

struct RthConfig {
  float alt = 20;             // độ cao bay về tối thiểu (m so với điểm ARM)
  float climbSpeed = 2.0f;    // tốc độ leo (m/s)
  bool climbFirst = true;     // leo đủ cao rồi mới bay về
  float speed = 5;            // tốc độ bay về (m/s)
  float minDist = 5;          // gần home hơn => hạ cánh luôn tại chỗ, không leo
  float loiterS = 3;          // chờ trên home trước khi hạ (s)
  float landSpeed = 0.8f;     // tốc độ hạ phía trên landSlowAlt (m/s)
  float landSlow = 0.4f;      // tốc độ hạ phần cuối (m/s)
  float landSlowAlt = 4;      // độ cao bắt đầu hạ chậm (m)
  float altP = 1.0f;          // P độ cao -> tốc độ leo trong RTH
  float abortM = 25;          // xa home hơn khoảng cách nhỏ nhất đã đạt + abortM => coi là bay mất, hủy RTH
};

class Rth {
 public:
  uint8_t state = RTH_IDLE;
  float tgtAlt = 0, dist = 0, bearing = 0, minDist = 1e9f, t = 0, noProgT = 0, progRef = 0;
  uint8_t abortWhy = 0;       // 1 = càng bay càng xa, 2 = không tiến về được (vòng tròn / gió quá mạnh)
  bool active() const { return state != RTH_IDLE && state != RTH_ABORT; }

  void start(const RthConfig& c, const float pos[2], float alt, const float home[2]) {
    dist = len2(home[0] - pos[0], home[1] - pos[1]);
    minDist = dist; t = 0; noProgT = 0; progRef = dist; abortWhy = 0;
    if (dist < c.minDist) { state = RTH_LAND; tgtAlt = alt; }
    else { state = RTH_CLIMB; tgtAlt = alt > c.alt ? alt : c.alt; }
  }
  void stop() { state = RTH_IDLE; }

  // Đầu ra cho vòng điều khiển
  struct Out {
    float climb = 0;          // tốc độ leo mong muốn (m/s)
    bool goHome = false;      // true: mục tiêu ngang = home; false: giữ vị trí hiện tại
    bool yawValid = false; float yawDeg = 0;   // hướng mũi mong muốn (độ, bắc thật)
  };

  // agl: độ cao so với mặt đất từ ToF (m), < 0 = không có -> dùng alt (baro) để quyết định lúc hạ chậm
  void update(const RthConfig& c, const float pos[2], const float vel[2], float alt, const float home[2], float dt, Out& o, float agl = -1) {
    float dn = home[0] - pos[0], de = home[1] - pos[1];
    dist = len2(dn, de);
    bearing = atan2f(de, dn) * 57.29578f; if (bearing < 0) bearing += 360;
    if (dist < minDist) minDist = dist;
    float speed = len2(vel[0], vel[1]);
    t += dt;
    o = Out();
    auto altHold = [&](float target) { return clampf(c.altP * (target - alt), -c.landSpeed, c.climbSpeed); };
    switch (state) {
      case RTH_CLIMB:
        o.climb = c.climbSpeed;
        o.goHome = !c.climbFirst;
        if (alt >= tgtAlt - 0.5f) { state = RTH_FLY; t = 0; }
        break;
      case RTH_FLY:
        o.climb = altHold(tgtAlt);
        o.goHome = true;
        if (dist > 4) { o.yawValid = true; o.yawDeg = bearing; }
        if (dist < 1.5f && speed < 0.6f) { state = RTH_LOITER; t = 0; }
        break;
      case RTH_LOITER:
        o.climb = altHold(tgtAlt);
        o.goHome = true;
        if (t > c.loiterS) { state = RTH_LAND; t = 0; }
        break;
      case RTH_LAND:
        o.climb = -((agl >= 0 ? agl : alt) > c.landSlowAlt ? c.landSpeed : c.landSlow);
        o.goHome = dist < 30;      // RTH bắt đầu ngay gần home: hạ tại home
        break;
      default: break;
    }
    // Chống bay mất (la bàn sai, ước lượng sai): càng bay càng xa home
    if ((state == RTH_FLY || state == RTH_CLIMB) && dist > minDist + c.abortM) { state = RTH_ABORT; abortWhy = 1; }
    // Không tiến gần home thêm được 2 m trong 20 s khi đang bay về (bay vòng do la bàn lệch, gió quá mạnh)
    if (state == RTH_FLY && dist > 6) {
      if (dist < progRef - 2.0f) { progRef = dist; noProgT = 0; }
      else if ((noProgT += dt) > 20.0f) { state = RTH_ABORT; abortWhy = 2; }
    } else { progRef = dist; noProgT = 0; }
  }
};

// Đổi lat/lon (độ) sang N/E (m) quanh gốc
struct Origin {
  bool set = false; double lat0 = 0, lon0 = 0; float cosLat = 1;
  void reset(double lat, double lon) { lat0 = lat; lon0 = lon; cosLat = cosf((float)(lat * 0.017453292519943)); set = true; }
  void toNE(double lat, double lon, float& n, float& e) const {
    n = (float)((lat - lat0) * 111319.49);
    e = (float)((lon - lon0) * 111319.49 * cosLat);
  }
};

} // namespace Nav
