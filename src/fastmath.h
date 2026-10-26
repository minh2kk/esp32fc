#pragma once
// Toán nhanh cho vòng điều khiển + macro đặt code vào IRAM.
//
// Vì sao: Arduino-ESP32 (S3) cấu hình ICache chỉ 16 KB, DÙNG CHUNG cho cả hai core. Code chạy từ flash phải qua
// cache; khi core 0 chạy WiFi/web/attitude, các dòng cache của vòng rate (core 1) liên tục bị đẩy ra và phải đọc
// lại từ flash (~1 µs mỗi dòng 32 byte). Trước khi sửa, đường xử lý của vòng rate là ~20 KB code trên flash —
// lớn hơn cả cache — nên vòng chỉ đạt ~2,75 kHz và giật 100–570 µs (blackbox 14/10/2026).
// FC_HOT đặt hàm vào IRAM (không bao giờ trượt cache). sqrtf / lrintf / fmaxf / sinf / cosf của newlib nằm trên
// flash (và sqrtf là bản phần mềm chậm), nên vòng nóng dùng các bản inline dưới đây.
#include <math.h>
#include <stdint.h>
#include <string.h>

#if defined(ARDUINO_ARCH_ESP32) || defined(ESP_PLATFORM)
#include <esp_attr.h>
#define FC_HOT IRAM_ATTR
#define FC_HOT_DATA DRAM_ATTR
#else
#define FC_HOT
#define FC_HOT_DATA
#endif
#define FC_INLINE inline __attribute__((always_inline))
#define FC_INLINE_LAMBDA __attribute__((always_inline))

// Kẹp giá trị (dùng chung cho mọi module, luôn inline — trước đây mỗi header có một bản riêng)
FC_INLINE float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

namespace FM {

FC_INLINE float fmn(float a, float b) { return a < b ? a : b; }
FC_INLINE float fmx(float a, float b) { return a > b ? a : b; }
FC_INLINE float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
FC_INLINE float fabs_(float v) { return v < 0 ? -v : v; }
FC_INLINE int32_t roundi(float x) { return (int32_t)(x + (x >= 0 ? 0.5f : -0.5f)); }

// 1/sqrt(x): ước lượng bit + 3 bước Newton -> sai số tương đối < 1e-7 (đủ độ chính xác float). Chỉ phép nhân/cộng FPU.
FC_INLINE float rsqrt(float x) {
  uint32_t i; memcpy(&i, &x, 4);
  i = 0x5f375a86u - (i >> 1);
  float y; memcpy(&y, &i, 4);
  float h = 0.5f * x;
  y = y * (1.5f - h * y * y);
  y = y * (1.5f - h * y * y);
  y = y * (1.5f - h * y * y);
  return y;
}
FC_INLINE float sqrt_(float x) { return x > 1e-30f ? x * rsqrt(x) : 0.0f; }

// sin và cos cùng lúc cho w trong [0, π] (đủ cho hệ số biquad: w = 2π f / fs, f < fs/2).
// Đưa về y = w − π/2 ∈ [−π/2, π/2]: sin w = cos y, cos w = −sin y. Chuỗi Taylor bậc 11/12: sai số < 6e-8.
FC_INLINE void sincos01(float w, float& s, float& c) {
  if (w < 0) w = 0; else if (w > 3.14159265f) w = 3.14159265f;
  float y = w - 1.57079633f, y2 = y * y;
  float sy = y * (1.0f + y2 * (-1.66666667e-1f + y2 * (8.33333333e-3f + y2 * (-1.98412698e-4f + y2 * (2.75573192e-6f + y2 * -2.50521084e-8f)))));
  float cy = 1.0f + y2 * (-0.5f + y2 * (4.16666667e-2f + y2 * (-1.38888889e-3f + y2 * (2.48015873e-5f + y2 * (-2.75573192e-7f + y2 * 2.08767570e-9f)))));
  s = cy; c = -sy;
}

}  // namespace FM
