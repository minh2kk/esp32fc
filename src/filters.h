#pragma once
// Bộ lọc số dùng trong vòng điều khiển (không phụ thuộc Arduino để test được trên PC)
// Hệ số chỉ tính lại khi tần số cắt / dt đổi (dt của vòng rate là bội số chu kỳ mẫu IMU nên gần như không đổi):
// trước đây mỗi mẫu tốn 2 phép chia cho mỗi PT1 (~100 phép chia / vòng rate).
#include <math.h>
#include <stdint.h>
#include "fastmath.h"

#ifndef M_PI_F
#define M_PI_F 3.14159265358979f
#endif

// PT1: lọc thông thấp bậc 1, dt thay đổi được
struct Pt1 {
  float y = 0; bool init = false;
  float hz_ = -1, dt_ = -1, k_ = 1;
  FC_INLINE float apply(float x, float hz, float dt) {
    if (!init) { y = x; init = true; return y; }
    if (hz <= 0) { y = x; return y; }
    if (hz != hz_ || dt != dt_) { hz_ = hz; dt_ = dt; k_ = dt / (1.0f / (2.0f * M_PI_F * hz) + dt); }
    y += k_ * (x - y);
    return y;
  }
  void reset(float v = 0) { y = v; init = true; }
};

// PT2: hai tầng PT1, hiệu chỉnh tần số cắt để -3 dB đúng tại hz
struct Pt2 {
  Pt1 a, b;
  FC_INLINE float apply(float x, float hz, float dt) {
    float h = hz * 1.553773974f;
    return b.apply(a.apply(x, h, dt), h, dt);
  }
  void reset(float v = 0) { a.reset(v); b.reset(v); }
};

// Biquad (Direct Form II transposed): lowpass / notch, hệ số tính theo tần số lấy mẫu danh định
struct Biquad {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
  bool active = false;
  FC_INLINE void setLowpass(float fc, float fs, float q = 0.70710678f) {
    if (fc <= 0 || fc >= fs * 0.45f) { active = false; return; }
    float w = 2 * M_PI_F * fc / fs, s, c; FM::sincos01(w, s, c); float al = s / (2 * q), a0 = 1 + al;
    b0 = (1 - c) * 0.5f / a0; b1 = (1 - c) / a0; b2 = b0;
    a1 = -2 * c / a0; a2 = (1 - al) / a0; active = true;
  }
  // Notch theo kiểu Betaflight: tâm fc, tần số cắt dưới cutoff
  FC_INLINE void setNotch(float fc, float cutoff, float fs) {
    if (fc <= 0 || cutoff <= 0 || cutoff >= fc || fc >= fs * 0.45f) { active = false; return; }
    float q = fc * cutoff / (fc * fc - cutoff * cutoff);
    float w = 2 * M_PI_F * fc / fs, s, c; FM::sincos01(w, s, c); float al = s / (2 * q), a0 = 1 + al;
    b0 = 1 / a0; b1 = -2 * c / a0; b2 = b0;
    a1 = b1; a2 = (1 - al) / a0; active = true;
  }
  // Notch theo Q (dùng cho notch động). Chỉ đổi hệ số, giữ trạng thái -> không giật khi tần số trượt.
  FC_INLINE void setNotchQ(float fc, float q, float fs) {
    if (fc <= 0 || q <= 0 || fc >= fs * 0.45f) { active = false; return; }
    float w = 2 * M_PI_F * fc / fs, s, c; FM::sincos01(w, s, c); float al = s * (0.5f / q), ia0 = 1.0f / (1 + al);
    b0 = ia0; b1 = -2 * c * ia0; b2 = b0;
    a1 = b1; a2 = (1 - al) * ia0;
    if (!active) { z1 = z2 = 0; }
    active = true;
  }
  FC_INLINE float apply(float x) {
    if (!active) return x;
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

// Lọc thông thấp chọn kiểu: 0 = PT1, 1 = PT2, 2 = biquad
struct LowPass {
  uint8_t type = 1; float hz = 100, fs = 1600;
  Pt1 p1; Pt2 p2; Biquad bq;
  FC_INLINE void config(uint8_t t, float cutoff, float sampleHz) {
    if (t != type || cutoff != hz || sampleHz != fs) {
      type = t; hz = cutoff; fs = sampleHz;
      if (type == 2) bq.setLowpass(hz, fs);
    }
  }
  FC_INLINE float apply(float x, float dt) {
    if (hz <= 0) return x;
    switch (type) {
      case 0:  return p1.apply(x, hz, dt);
      case 2:  return bq.apply(x);
      default: return p2.apply(x, hz, dt);
    }
  }
};
