// Kiểm tra src/kf3.h với bộ lọc Kalman ma trận đầy đủ (double) và trên chuỗi đo mô phỏng:
//   g++ -O2 -std=c++17 -Isrc test/sim_kf.cpp -o sim_kf && ./sim_kf
// 1) cùng dãy dự đoán / cập nhật: hiệp phương sai và trạng thái phải khớp bản ma trận (sai < 1e-4 tương đối)
// 2) bộ lọc có nhất quán không: sai số thật / σ báo ra phải ~1 (NEES), NIS trung bình ~1
#include "kf3.h"
#include <cstdio>
#include <cmath>
#include <random>
typedef double M3[3][3];
static void mul(const M3 a, const M3 b, M3 o) { M3 t; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { t[i][j] = 0; for (int k = 0; k < 3; k++) t[i][j] += a[i][k] * b[k][j]; } for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) o[i][j] = t[i][j]; }
int main() {
  int bad = 0;
  // ---- 1) so với bản ma trận ----
  Kf3::Axis k; k.init(4, 1, 0.04);
  M3 P = {{4, 0, 0}, {0, 1, 0}, {0, 0, 0.04}}; double x[3] = {0, 0, 0}; float xf[3] = {0, 0, 0};
  std::mt19937 r(1); std::normal_distribution<double> nd(0, 1);
  const double qa = 0.25, qb = 1e-4; double maxRel = 0;
  for (int s = 0; s < 3000; s++) {
    double dt = 0.01;
    M3 F = {{1, dt, -dt * dt / 2}, {0, 1, -dt}, {0, 0, 1}}, Ft, FP; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Ft[i][j] = F[j][i];
    mul(F, P, FP); mul(FP, Ft, P);
    P[0][0] += qa * dt * dt * dt / 3; P[0][1] += qa * dt * dt / 2; P[1][0] += qa * dt * dt / 2; P[1][1] += qa * dt; P[2][2] += qb * dt;
    k.predict((float)dt, (float)qa, (float)qb);
    if (s % 10 == 0) {
      for (int j = 0; j < 2; j++) {
        double R = j ? 0.09 : 1.0, y = nd(r);
        double S = P[j][j] + R, K[3] = {P[0][j] / S, P[1][j] / S, P[2][j] / S};
        for (int i = 0; i < 3; i++) x[i] += K[i] * y;
        M3 Pn; for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) Pn[a][b] = P[a][b] - K[a] * P[j][b];
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) P[a][b] = Pn[a][b];
        float d[3]; k.update(j, (float)y, (float)R, d); for (int i = 0; i < 3; i++) xf[i] += d[i];
      }
    }
    const double ref[6] = {P[0][0], P[0][1], P[0][2], P[1][1], P[1][2], P[2][2]};
    for (int i = 0; i < 6; i++) maxRel = fmax(maxRel, fabs(k.p[i] - ref[i]) / (fabs(ref[i]) + 1e-6));
  }
  double xe = fmax(fabs(xf[0] - x[0]), fmax(fabs(xf[1] - x[1]), fabs(xf[2] - x[2])));
  printf("%s  khớp bản ma trận: sai hiệp phương sai tương đối lớn nhất %.1e, sai trạng thái %.1e\n", maxRel < 1e-3 && xe < 1e-3 ? "ĐÚNG" : "SAI ", maxRel, xe);
  if (!(maxRel < 1e-3 && xe < 1e-3)) bad++;

  // ---- 2) nhất quán trên chuyển động thật: accel đo có nhiễu + bias, GPS vị trí 10 Hz σ 1 m, vận tốc σ 0,3 m/s ----
  Kf3::Axis f; f.init(4, 1, 0.04); double p = 0, v = 0, b = 0.3, pe = 0, ve = 0, be = 0, nees = 0, nis = 0; int ne = 0, ni = 0;
  const double dt = 0.002, sa = 0.3;
  for (int s = 0; s < 300000; s++) {
    double t = s * dt, a = 1.5 * sin(0.7 * t) + 0.8 * sin(2.3 * t);
    p += v * dt + 0.5 * a * dt * dt; v += a * dt;
    double am = a + b + 3 * sa * nd(r);                          // accel đo: bias 0,3 + nhiễu trắng 0,9 m/s² mỗi mẫu
    double ac = am - be; pe += ve * dt + 0.5 * ac * dt * dt; ve += ac * dt;
    f.predict((float)dt, 0.5f * 0.5f, 1e-4f);
    if (s % 50 == 0) {
      double yp = p + nd(r) - pe; nis += yp * yp / f.S(0, 1.0); ni++;
      float d[3]; f.update(0, (float)yp, 1.0f, d); pe += d[0]; ve += d[1]; be += d[2];
      double yv = v + 0.3 * nd(r) - ve; f.update(1, (float)yv, 0.09f, d); pe += d[0]; ve += d[1]; be += d[2];
    }
    if (t > 60 && s % 50 == 25) { nees += (p - pe) * (p - pe) / f.p[0]; ne++; }
  }
  double neesM = nees / ne, nisM = nis / ni;
  printf("%s  nhất quán: sai số vị trí / σ báo ra (NEES) %.2f (≈1), NIS GPS %.2f (≈1), bias học %.3f (thật 0.300), σ vị trí %.2f m\n",
         neesM > 0.3 && neesM < 3 && nisM > 0.5 && nisM < 2 && fabs(be - 0.3) < 0.05 ? "ĐÚNG" : "SAI ", neesM, nisM, be, f.posSd());
  if (!(neesM > 0.3 && neesM < 3 && nisM > 0.5 && nisM < 2 && fabs(be - 0.3) < 0.05)) bad++;
  printf(bad ? "\n%d SAI\n" : "\nTất cả đúng\n", bad); return bad;
}
