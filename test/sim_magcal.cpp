// Kiểm tra: hiệu chuẩn la bàn ellipsoid, hồi quy nhiệt, ước lượng gió (src/magcal.h)
//   g++ -O2 -std=c++17 -I../src sim_magcal.cpp -o sim_magcal && ./sim_magcal
#include "magcal.h"
#include <cstdio>
#include <cmath>
#include <vector>
#include <random>
using namespace MagCal;
int main() {
  std::mt19937 rng(3); std::normal_distribution<float> nd(0, 1); std::uniform_real_distribution<float> ud(-1, 1);
  // Từ trường thật 0,5 G; hard-iron (0,12, −0,08, 0,20); soft-iron: kéo dãn + xoay
  const float H[3] = {0.12f, -0.08f, 0.20f};
  const float S[3][3] = {{1.15f, 0.08f, -0.05f}, {0.08f, 0.90f, 0.06f}, {-0.05f, 0.06f, 1.02f}};
  for (int cov = 0; cov < 2; cov++) {
    std::vector<float> pts; std::vector<float> truth;
    for (int i = 0; i < 400; i++) {
      float u[3]; do { u[0] = ud(rng); u[1] = ud(rng); u[2] = ud(rng); } while (u[0]*u[0]+u[1]*u[1]+u[2]*u[2] > 1 || u[0]*u[0]+u[1]*u[1]+u[2]*u[2] < 0.01f);
      float nn = sqrtf(u[0]*u[0]+u[1]*u[1]+u[2]*u[2]); for (auto& x : u) x = x / nn * 0.5f;
      if (cov && u[2] < -0.15f) continue;                     // xoay thiếu (không lật úp hẳn)
      for (int a = 0; a < 3; a++) pts.push_back(S[a][0]*u[0] + S[a][1]*u[1] + S[a][2]*u[2] + H[a] + 0.004f * nd(rng));
      for (int a = 0; a < 3; a++) truth.push_back(u[a]);
    }
    Result R; bool ok = fitEllipsoid(pts.data(), pts.size() / 3, R);
    // sai số hướng: so góc giữa vector hiệu chỉnh và vector thật sau khi khử phép quay/tỉ lệ chung (chỉ cần dạng cầu)
    double minmax[2] = {1e9, -1e9}, rawmm[2] = {1e9, -1e9};
    for (size_t i = 0; i < pts.size() / 3; i++) {
      float m[3] = {pts[3*i] - R.ofs[0], pts[3*i+1] - R.ofs[1], pts[3*i+2] - R.ofs[2]}; double o = 0, rr = 0;
      for (int a = 0; a < 3; a++) { double s = R.W[a][0]*m[0] + R.W[a][1]*m[1] + R.W[a][2]*m[2]; o += s*s; rr += pts[3*i+a]*pts[3*i+a]; }
      minmax[0] = fmin(minmax[0], sqrt(o)); minmax[1] = fmax(minmax[1], sqrt(o)); rawmm[0] = fmin(rawmm[0], sqrt(rr)); rawmm[1] = fmax(rawmm[1], sqrt(rr));
    }
    printf("La bàn (%s, %zu điểm): %s | tâm tìm được (%.3f, %.3f, %.3f), thật (%.2f, %.2f, %.2f) | độ dài vector: thô %.2f–%.2f G -> sau hiệu chỉnh %.3f–%.3f G (sai lệch hình cầu %.1f%%, tỉ lệ trục %.2f)\n",
           cov ? "chỉ xoay 3/4 hình cầu" : "xoay đủ mọi hướng", pts.size() / 3, ok ? "OK" : "LỖI", R.ofs[0], R.ofs[1], R.ofs[2], H[0], H[1], H[2],
           rawmm[0], rawmm[1], minmax[0], minmax[1], R.fitErr * 100, R.axisRatio);
  }
  // Nhiệt: gyro trôi 0,04 dps/°C, nhiễu 0,05 dps, nhiệt tăng 28 -> 36 °C
  { TempFit tf; for (int i = 0; i < 300; i++) { float t = 28 + 8 * i / 300.0f; tf.add(t, 0.3f + 0.04f * (t - 28) + 0.05f * nd(rng)); }
    float b, r2; tf.slope(b, r2); printf("Bù nhiệt gyro: hệ số tìm được %.4f dps/°C (thật 0,0400), r² %.2f, dải %.1f °C\n", b, r2, tf.range()); }
  // Gió: k = 0,35 /s, gió bắc 3 m/s đông −2 m/s; bay qua lại nhiều hướng 0–6 m/s, lực đo nhiễu
  { WindEst we; float t = 0;
    for (int i = 0; i < 6000; i++, t += 0.1f) {
      float vN = 4 * sinf(t * 0.13f), vE = 3 * cosf(t * 0.09f);
      float fN = 0.35f * (vN - 3) + 0.15f * nd(rng), fE = 0.35f * (vE + 2) + 0.15f * nd(rng);
      we.add(vN, vE, fN, fE, 0.1f);
    }
    printf("Gió: tìm được bắc %.2f, đông %.2f m/s (thật 3,00 / −2,00), hệ số cản %.3f (thật 0,350)\n", we.wN, we.wE, we.k); }
}
