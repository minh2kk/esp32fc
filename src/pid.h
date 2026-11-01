#pragma once
// Bộ điều khiển PID rate (vòng trong) và angle (vòng ngoài).
// Thuần C++ (không phụ thuộc Arduino) để chạy thử trên PC: test/sim_pid.cpp
//
// Quy ước trục: 0 = roll, 1 = pitch, 2 = yaw, đơn vị deg, deg/s; đầu ra PID theo "đơn vị ga" (-1..1).
#include "filters.h"
#include <math.h>
#include "fastmath.h"

namespace Pid {

// Thang số gần giống cảm giác Betaflight (KHÔNG tương đương 1:1)
constexpr float P_SCALE  = 1.0f / 20000.0f;
constexpr float I_SCALE  = 1.0f / 20000.0f;
constexpr float D_SCALE  = 1.0f / 1500000.0f;
constexpr float FF_SCALE = 1.0f / 5000000.0f;
constexpr float FF_MAX   = 0.4f;

inline float sgn(float v) { return (v > 0) - (v < 0); }

struct AxisGains { float p, i, d, dmin, f; };

struct RateConfig {
  AxisGains ax[3];
  float iMax = 0.3f, pidMax = 0.6f;
  float dminFull = 4000;          // deg/s² để D đạt D max
  float ffLpfHz = 25, rcSmoothHz = 40;
  bool  relax = true; float relaxHz = 15, relaxThr = 40;
  float antiGrav = 3.5f;
  bool  itermRot = false;         // xoay I roll/pitch theo yaw đã quay (ITERM_ROT)
  float tpaRate = 0.65f, tpaBp = 0.35f; int tpaMode = 1;   // 0 = PD, 1 = D
  uint8_t dType = 1; float dHz = 75, d2Hz = 150;
  float fs = 3200;                // tần số vòng (cho biquad)
};

struct RateDiag { float p[3], i[3], d[3], ff[3], dGain[3], sp[3]; float tpa, ag; };

class RateController {
 public:
  // sp: setpoint thô từ vòng ngoài (deg/s), rate: gyro đã lọc (deg/s)
  // throttle 0..1, resetI: xóa I, satMask: trục bị mixer cắt ở vòng trước (bit 0 roll, 1 pitch, 2 yaw) — anti-windup
  // TỪNG TRỤC: yaw bão hòa không còn khóa I của roll/pitch (và ngược lại).
  // Ép inline vào rateLoop (IRAM). Không dùng IRAM_ATTR cho hàm inline trong header: literal bị đặt ra flash.
  FC_INLINE void update(const RateConfig& c, const float spIn[3], const float rate[3], float throttle,
              bool resetI, uint8_t satMask, float dt, float out[3], RateDiag* dg = nullptr) {
    // Phép chia float trên S3 là lời gọi __divsf3 (phần mềm): nghịch đảo chỉ tính lại khi dt / tham số đổi
    // (dt là bội số chu kỳ mẫu IMU nên gần như không đổi) -> đường chính không còn phép chia nào.
    if (dt != cDt_) { cDt_ = dt; invDt_ = 1.0f / dt; }
    if (c.dminFull != cDmin_ || c.relaxThr != cRelax_ || c.tpaBp != cBp_) {
      cDmin_ = c.dminFull; cRelax_ = c.relaxThr; cBp_ = c.tpaBp;
      invDmin_ = 1.0f / FM::fmx(c.dminFull, 1.0f); invRelax_ = 1.0f / FM::fmx(c.relaxThr, 1e-3f);
      invBp_ = c.tpaBp < 1.0f ? 1.0f / (1.0f - c.tpaBp) : 0.0f;
    }
    const float invDt = invDt_, invDminFull = invDmin_, invRelaxThr = invRelax_;
    // TPA
    float tpa = 1.0f;
    if (throttle > c.tpaBp && c.tpaBp < 1.0f)
      tpa = 1.0f - c.tpaRate * clampf((throttle - c.tpaBp) * invBp_, 0.0f, 1.0f);
    // Anti-gravity: tăng I khi ga đổi nhanh
    float thrHp = throttle - thrLp_.apply(throttle, 5.0f, dt);
    float ag = 1.0f + c.antiGrav * clampf(fabsf(thrHp) * 10.0f, 0.0f, 1.0f);

    // I-term rotation (như iterm_rotation của Betaflight, mặc định TẮT): coi phần I roll/pitch là mô-men bù cố định
    // theo hướng thế giới (gió) và xoay ngược nó trong khung thân khi máy quay yaw — hữu ích khi xoay yaw nhanh / bay
    // acro trong gió. Phần I bù lệch trọng tâm / motor lệch lại gắn với thân máy, nên khi treo xoay mũi chậm thì
    // KHÔNG nên bật. Khung FRD: vector cố định theo thế giới, thân quay +ψ quanh z -> x' = x + ψ·y, y' = y − ψ·x.
    if (c.itermRot) {
      const float yaw = rate[2] * dt * 0.017453293f;             // rad quay được trong vòng này (yaw + = quay phải)
      const float i0 = iTerm_[0], i1 = iTerm_[1];
      iTerm_[0] = i0 + yaw * i1; iTerm_[1] = i1 - yaw * i0;
    }
    for (int a = 0; a < 3; a++) {
      const AxisGains& g = c.ax[a];
      // Làm mượt setpoint (bước 50–500 Hz từ RC/vòng ngoài -> đường cong mượt)
      float sp = spSmooth_[a].apply(spIn[a], c.rcSmoothHz, dt);
      float dsp = (sp - spPrev_[a]) * invDt; spPrev_[a] = sp;
      float dspF = ffLp_[a].apply(dsp, c.ffLpfHz, dt);
      float err = sp - rate[a];

      // P
      float kp = g.p * P_SCALE * (c.tpaMode == 0 ? tpa : 1.0f);
      float pT = kp * err;

      // D trên giá trị đo, lọc 2 tầng, D_min động
      dLp_[a].config(c.dType, c.dHz, c.fs);
      float dRaw = (rate[a] - prevRate_[a]) * invDt; prevRate_[a] = rate[a];
      float dF = dLp_[a].apply(dRaw, dt);
      if (c.d2Hz > 0) dF = dLp2_[a].apply(dF, c.d2Hz, dt);
      float dMax = g.d, dMin = g.dmin;
      float kd = dMax;
      // Độ "hoạt động" để tăng D từ D_min lên D max: đạo hàm setpoint + đạo hàm gyro đã lọc 20 Hz.
      // KHÔNG dùng đạo hàm gyro băng rộng: rung / dao động cao tần (vd 75 Hz) sẽ đẩy D lên max,
      // D lớn lại làm dao động mạnh hơn (vòng tự khuếch đại — thấy trong blackbox 14/10/2026).
      float rLow = actLp_[a].apply(rate[a], 20.0f, dt);
      float dLow = (rLow - prevLow_[a]) * invDt; prevLow_[a] = rLow;
      if (dMin > 0 && dMin < dMax) {
        float act = FM::fmx(FM::fabs_(dspF), FM::fabs_(dLow));
        // tấn công nhanh, nhả chậm
        act_[a] = act > act_[a] ? act : act_[a] + (act - act_[a]) * clampf(dt * 10.0f, 0.0f, 1.0f);
        float boost = clampf(act_[a] * invDminFull, 0.0f, 1.0f);
        kd = dMin + (dMax - dMin) * boost;
      }
      kd *= tpa;
      float dT = -kd * D_SCALE * dF;

      // I: relax + anti-gravity + anti-windup
      if (resetI) iTerm_[a] = 0;
      else {
        float errI = err;
        if (c.relax && a < 2) {
          float hp = sp - relaxLp_[a].apply(sp, c.relaxHz, dt);
          errI *= clampf(1.0f - fabsf(hp) * invRelaxThr, 0.0f, 1.0f);
        }
        float inc = g.i * I_SCALE * errI * dt * (a < 2 ? ag : 1.0f);
        // Trục đang bị cắt: chỉ cho I đổi theo hướng kéo lệnh RA KHỎI biên (ngược dấu lệnh vòng trước)
        if (!(((satMask >> a) & 1) && sgn(inc) == sgn(outPrev_[a]))) iTerm_[a] += inc;
        iTerm_[a] = clampf(iTerm_[a], -c.iMax, c.iMax);
      }

      // Feedforward
      float ff = clampf(g.f * FF_SCALE * dspF, -FF_MAX, FF_MAX);

      out[a] = clampf(pT + iTerm_[a] + dT + ff, -c.pidMax, c.pidMax);
      outPrev_[a] = out[a];
      if (dg) { dg->p[a] = pT; dg->i[a] = iTerm_[a]; dg->d[a] = dT; dg->ff[a] = ff; dg->dGain[a] = kd; dg->sp[a] = sp; }
    }
    if (dg) { dg->tpa = tpa; dg->ag = ag; }
  }

  void reset() { for (int a = 0; a < 3; a++) iTerm_[a] = 0; }

 private:
  Pt2 spSmooth_[3], actLp_[3];
  Pt1 ffLp_[3], relaxLp_[3], dLp2_[3], thrLp_;
  LowPass dLp_[3];
  float cDt_ = -1, invDt_ = 0, cDmin_ = -1, cRelax_ = -1, cBp_ = -1, invDmin_ = 0, invRelax_ = 0, invBp_ = 0;
  float spPrev_[3] = {0, 0, 0}, prevLow_[3] = {0, 0, 0}, prevRate_[3] = {0, 0, 0}, iTerm_[3] = {0, 0, 0}, act_[3] = {0, 0, 0}, outPrev_[3] = {0, 0, 0};
};

// ---------------- Vòng ngoài: góc -> tốc độ ----------------
struct AngleConfig {
  float p = 6, i = 0.5f, iMax = 20, ff = 1.0f;
  float maxAngle = 35, rateMax = 300;
  float hznTrans = 0.75f;
  float smoothHz = 40, ffLpfHz = 25;
};

class AngleController {
 public:
  // stick: -1..1 (roll, pitch theo quy ước: + = nghiêng phải / ngóc mũi), att: góc hiện tại (deg)
  // horizon=true: trộn tự cân bằng giảm dần theo độ lệch cần; stickRate: tốc độ acro tương ứng
  void update(const AngleConfig& c, const float stick[2], const float att[2], const float stickRate[2],
              bool horizon, bool resetI, float dt, float rateOut[2]) {
    float maxStick = fmaxf(fabsf(stick[0]), fabsf(stick[1]));
    float level = horizon ? clampf(1.0f - maxStick / c.hznTrans, 0.0f, 1.0f) : 1.0f;
    for (int a = 0; a < 2; a++) {
      float target = horizon ? 0.0f : stick[a] * c.maxAngle;
      float tS = tgtSmooth_[a].apply(target, c.smoothHz, dt);
      float tRate = tgtDLp_[a].apply((tS - tPrev_[a]) / dt, c.ffLpfHz, dt); tPrev_[a] = tS;
      float err = tS - att[a];
      if (resetI || horizon) i_[a] = 0;
      else i_[a] = clampf(i_[a] + c.i * err * dt, -c.iMax, c.iMax);
      float lvl = clampf(c.p * err + i_[a] + c.ff * tRate, -c.rateMax, c.rateMax);
      rateOut[a] = horizon ? stickRate[a] + level * lvl : lvl;
      tgt_[a] = tS;
    }
  }
  void reset() { i_[0] = i_[1] = 0; }
  float target(int a) const { return tgt_[a]; }   // góc mục tiêu đã làm mượt (deg) — chẩn đoán
  float iterm(int a) const { return i_[a]; }
 private:
  Pt1 tgtSmooth_[2], tgtDLp_[2];
  float tPrev_[2] = {0, 0}, i_[2] = {0, 0}, tgt_[2] = {0, 0};
};

} // namespace Pid
