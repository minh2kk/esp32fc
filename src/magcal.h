#pragma once
// Toán phụ trợ thuần C++ (test/sim_magcal.cpp):
//  * fitEllipsoid  — hiệu chuẩn la bàn ellipsoid đầy đủ (hard-iron + soft-iron 3x3 đối xứng) từ các điểm xoay máy
//  * TempFit       — hồi quy tuyến tính y = a + b·nhiệt (bù trôi nhiệt gyro / baro), có điều kiện dải nhiệt
//  * WindEst       — ước lượng gió từ cân bằng lực cản: lực ngang (từ góc nghiêng) = k·(v_đất − gió)
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace MagCal {

// Giải A x = b (n <= 10) bằng khử Gauss chọn trụ. Trả về false nếu suy biến.
inline bool solve(double* A, double* b, int n) {
  for (int c = 0; c < n; c++) {
    int p = c; for (int r = c + 1; r < n; r++) if (fabs(A[r * n + c]) > fabs(A[p * n + c])) p = r;
    if (fabs(A[p * n + c]) < 1e-15) return false;
    if (p != c) { for (int k = 0; k < n; k++) { double t = A[c * n + k]; A[c * n + k] = A[p * n + k]; A[p * n + k] = t; } double t = b[c]; b[c] = b[p]; b[p] = t; }
    for (int r = 0; r < n; r++) if (r != c) {
      double f = A[r * n + c] / A[c * n + c];
      for (int k = c; k < n; k++) A[r * n + k] -= f * A[c * n + k];
      b[r] -= f * b[c];
    }
  }
  for (int i = 0; i < n; i++) b[i] /= A[i * n + i];
  return true;
}

// Trị riêng / vector riêng ma trận đối xứng 3x3 (Jacobi)
inline void eig3(double a[3][3], double d[3], double v[3][3]) {
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) v[i][j] = i == j;
  for (int sweep = 0; sweep < 50; sweep++) {
    double off = fabs(a[0][1]) + fabs(a[0][2]) + fabs(a[1][2]);
    if (off < 1e-14) break;
    for (int p = 0; p < 2; p++) for (int q = p + 1; q < 3; q++) {
      if (fabs(a[p][q]) < 1e-18) continue;
      double th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      double t = (th >= 0 ? 1 : -1) / (fabs(th) + sqrt(th * th + 1)), c = 1 / sqrt(t * t + 1), s = t * c;
      for (int k = 0; k < 3; k++) { double akp = a[k][p], akq = a[k][q]; a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq; }
      for (int k = 0; k < 3; k++) { double apk = a[p][k], aqk = a[q][k]; a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk; }
      for (int k = 0; k < 3; k++) { double vkp = v[k][p], vkq = v[k][q]; v[k][p] = c * vkp - s * vkq; v[k][q] = s * vkp + c * vkq; }
    }
  }
  for (int i = 0; i < 3; i++) d[i] = a[i][i];
}

struct Result { float ofs[3]; float W[3][3]; float radius, fitErr, axisRatio; bool ok; };

// pts: n điểm (x,y,z). Mô hình: (m − c)ᵀ A (m − c) = 1. Hiệu chỉnh: m' = W (m − c), W = r0·A^½ (đưa ellipsoid về cầu bán kính r0
// = bán kính trung bình, giữ nguyên độ lớn từ trường). fitErr = độ lệch chuẩn |m'|/r0 − 1 (cầu hoàn hảo = 0).
inline bool fitEllipsoid(const float* pts, int n, Result& R) {
  memset(&R, 0, sizeof(R));
  if (n < 30) return false;
  // chuẩn hóa để ổn định số
  double mx = 0, my = 0, mz = 0; for (int i = 0; i < n; i++) { mx += pts[3 * i]; my += pts[3 * i + 1]; mz += pts[3 * i + 2]; }
  mx /= n; my /= n; mz /= n;
  double sc = 0; for (int i = 0; i < n; i++) { double dx = pts[3 * i] - mx, dy = pts[3 * i + 1] - my, dz = pts[3 * i + 2] - mz; sc += dx * dx + dy * dy + dz * dz; }
  sc = sqrt(sc / n); if (sc < 1e-6) return false;
  double M[81] = {0}, v[9] = {0};
  for (int i = 0; i < n; i++) {
    double x = (pts[3 * i] - mx) / sc, y = (pts[3 * i + 1] - my) / sc, z = (pts[3 * i + 2] - mz) / sc;
    double r[9] = {x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z};
    for (int a = 0; a < 9; a++) { v[a] += r[a]; for (int b = 0; b < 9; b++) M[a * 9 + b] += r[a] * r[b]; }
  }
  if (!solve(M, v, 9)) return false;
  double A[3][3] = {{v[0], v[3], v[4]}, {v[3], v[1], v[5]}, {v[4], v[5], v[2]}}, g[3] = {v[6], v[7], v[8]};
  double Ai[9] = {A[0][0], A[0][1], A[0][2], A[1][0], A[1][1], A[1][2], A[2][0], A[2][1], A[2][2]}, c[3] = {-g[0], -g[1], -g[2]};
  if (!solve(Ai, c, 3)) return false;                      // tâm (miền chuẩn hóa)
  double k = 1; for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) k += c[a] * A[a][b] * c[b];
  if (k <= 0) return false;
  double An[3][3]; for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) An[a][b] = A[a][b] / k;
  double d[3], V[3][3]; eig3(An, d, V);
  if (d[0] <= 0 || d[1] <= 0 || d[2] <= 0) return false;  // không phải ellipsoid (thiếu dữ liệu một trục)
  double r0 = pow(1.0 / sqrt(d[0] * d[1] * d[2]), 1.0 / 3.0);  // bán kính trung bình hình học (miền chuẩn hóa)
  double sq[3] = {sqrt(d[0]) * r0, sqrt(d[1]) * r0, sqrt(d[2]) * r0};
  for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) {
    double s = 0; for (int e = 0; e < 3; e++) s += V[a][e] * sq[e] * V[b][e];
    R.W[a][b] = (float)s;
  }
  R.ofs[0] = (float)(c[0] * sc + mx); R.ofs[1] = (float)(c[1] * sc + my); R.ofs[2] = (float)(c[2] * sc + mz);
  R.radius = (float)(r0 * sc);
  double smin = fmin(sq[0], fmin(sq[1], sq[2])), smax = fmax(sq[0], fmax(sq[1], sq[2]));
  R.axisRatio = (float)(smax / smin);
  double e2 = 0;
  for (int i = 0; i < n; i++) {
    double m[3] = {pts[3 * i] - R.ofs[0], pts[3 * i + 1] - R.ofs[1], pts[3 * i + 2] - R.ofs[2]}, o2 = 0;
    for (int a = 0; a < 3; a++) { double s = R.W[a][0] * m[0] + R.W[a][1] * m[1] + R.W[a][2] * m[2]; o2 += s * s; }
    double rr = sqrt(o2) / R.radius - 1; e2 += rr * rr;
  }
  R.fitErr = (float)sqrt(e2 / n);
  R.ok = R.axisRatio < 1.6f && R.fitErr < 0.08f;
  return R.ok;
}

// ------------------------------------------------------------------
struct TempFit {
  double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0; float tMin = 1e9f, tMax = -1e9f;
  void reset() { *this = TempFit(); }
  void add(float t, float y) { n++; sx += t; sy += y; sxx += (double)t * t; sxy += (double)t * y; syy += (double)y * y; if (t < tMin) tMin = t; if (t > tMax) tMax = t; }
  float range() const { return tMax - tMin; }
  // hệ số b (đơn vị y/°C) và độ khớp r²
  bool slope(float& b, float& r2) const {
    if (n < 20) return false;
    double vx = sxx - sx * sx / n, vy = syy - sy * sy / n, cxy = sxy - sx * sy / n;
    if (vx < 1e-6) return false;
    b = (float)(cxy / vx); r2 = vy > 1e-12 ? (float)(cxy * cxy / (vx * vy)) : 0;
    return true;
  }
};

// ------------------------------------------------------------------
// Gió: lực ngang trên đơn vị khối lượng f = g·tan(nghiêng) theo hướng nghiêng (bắc/đông) cân bằng lực cản k·(v − w).
// f_x = k·v_x + b_x, f_y = k·v_y + b_y với b = −k·w. Bình phương tối thiểu có quên dần (~90 s) cho (k, b_x, b_y).
struct WindEst {
  double S[9] = {0}, r[3] = {0}; float k = 0, wN = 0, wE = 0; bool ok = false; float spread = 0;
  void add(float vN, float vE, float fN, float fE, float dt) {
    double q = exp(-dt / 90.0);
    for (auto& s : S) s *= q; for (auto& x : r) x *= q;
    // hai phương trình: [vN 1 0]·[k bN bE] = fN ; [vE 0 1]·... = fE
    double a1[3] = {vN, 1, 0}, a2[3] = {vE, 0, 1};
    for (int i = 0; i < 3; i++) { for (int j = 0; j < 3; j++) S[i * 3 + j] += a1[i] * a1[j] + a2[i] * a2[j]; r[i] += a1[i] * fN + a2[i] * fE; }
    // độ đa dạng vận tốc (cần bay qua lại vài hướng để tách k và gió)
    double sw = S[4] + S[8], sv = S[1] + S[2], svv = S[0];
    spread = sw > 1 ? (float)(svv / (sw / 2) - (sv / sw) * (sv / sw) * 2) : 0;
    double M[9]; memcpy(M, S, sizeof(M)); double x[3] = {r[0], r[1], r[2]};
    if (spread > 0.5f && solve(M, x, 3) && x[0] > 0.02 && x[0] < 3) {
      k = (float)x[0]; wN = (float)(-x[1] / x[0]); wE = (float)(-x[2] / x[0]); ok = true;
    }
  }
};

}  // namespace MagCal
