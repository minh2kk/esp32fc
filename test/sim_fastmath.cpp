// Kiểm tra src/fastmath.h + bộ lọc sau tối ưu: sai số so với hàm chuẩn, và PT1 có cache hệ số cho kết quả y hệt.
//   g++ -O2 -std=c++17 -I../src sim_fastmath.cpp -o sim_fastmath && ./sim_fastmath
#include "fastmath.h"
#include "filters.h"
#include <cstdio>
#include <cmath>
int main() {
  double eS = 0, eQ = 0;
  for (double x = 1e-6; x < 1e6; x *= 1.0007) { float f = (float)x; eS = fmax(eS, fabs(FM::sqrt_(f) - sqrt(x)) / sqrt(x)); }
  for (double x = 1e-3; x < 1.0; x += 1e-5) { float f = (float)x; float t = (-(0.4f) + FM::sqrt_(0.16f + 2.4f * f)) / 1.2f, r = (float)((-(0.4) + sqrt(0.16 + 2.4 * x)) / 1.2); eQ = fmax(eQ, fabs(t - r)); }
  double eSin = 0, eCos = 0;
  for (double w = 0; w <= M_PI; w += 1e-5) { float s, c; FM::sincos01((float)w, s, c); eSin = fmax(eSin, fabs(s - sin(w))); eCos = fmax(eCos, fabs(c - cos(w))); }
  printf("sqrt nhanh: sai số tương đối lớn nhất %.2e (1e-6 .. 1e6)\n", eS);
  printf("throttleOf với sqrt nhanh: lệch ga lớn nhất %.2e (thang 0..1)\n", eQ);
  printf("sincos nhanh trên [0, π]: sai số sin %.2e, cos %.2e\n", eSin, eCos);
  // Hệ số notch tính bằng sincos nhanh so với sinf/cosf: đáp ứng biên độ tại tâm và ±20 Hz
  double eNotch = 0;
  for (float f0 = 60; f0 < 600; f0 += 7) {
    Biquad b; b.setNotchQ(f0, 3.5f, 3200);
    float w = 2 * 3.14159265f * f0 / 3200, s = sinf(w), c = cosf(w), al = s / 7.0f, a0 = 1 + al;
    eNotch = fmax(eNotch, fmax(fabs(b.b1 - (-2 * c / a0)), fabs(b.a2 - (1 - al) / a0)));
  }
  printf("Hệ số notch (60..600 Hz @3,2 kHz): lệch lớn nhất so với sinf/cosf %.2e\n", eNotch);
  // PT1 cache hệ số: so với công thức gốc mỗi mẫu
  Pt1 a; float y = 0; double eP = 0; bool init = false;
  for (int i = 0; i < 200000; i++) {
    float x = sinf(i * 0.01f) + 0.3f * sinf(i * 0.37f), dt = (i % 50 == 0) ? 2 / 3200.0f : 1 / 3200.0f, hz = i < 100000 ? 75 : 120;
    float o = a.apply(x, hz, dt);
    if (!init) { y = x; init = true; } else { float rc = 1.0f / (2.0f * 3.14159265f * hz); y += (dt / (rc + dt)) * (x - y); }
    eP = fmax(eP, fabs(o - y));
  }
  printf("PT1 có cache hệ số: lệch lớn nhất so với tính lại mỗi mẫu %.2e (đổi dt và tần số giữa chừng)\n", eP);
}
