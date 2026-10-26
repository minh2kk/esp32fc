#pragma once
// AutoTune PID theo mô hình (nhận dạng hệ thống trong khi bay + thiết kế theo độ dự trữ ổn định).
// Thuần C++ (không phụ thuộc Arduino): test/sim_autotune.cpp
//
//  1) Kích thích: cộng một chuỗi xung vuông ngẫu nhiên (6–36 ms, đổi dấu liên tục) vào đầu ra PID của MỘT trục
//     trong khi máy treo ở ANGLE. Biên độ tự chỉnh để tốc độ quay RMS ≈ AT_RATE (thường ±60 deg/s, góc lắc 2–4°).
//  2) Ghi 4 s: lệnh thật tới motor (u, đã tính bù pin + co mixer khi bão hòa) và tốc độ quay gyro đã lọc.
//  3) Nhận dạng mô hình trục: gia tốc góc = A·m(t − d) − c·ω + b,  m = u qua trễ motor bậc 1 (τ).
//     Thử lưới τ (6–200 ms) × d (0–15 ms), mỗi cặp giải bình phương tối thiểu theo các đoạn 5 ms (tích phân
//     nên ít nhiễu hơn đạo hàm gyro), chọn cặp sai số nhỏ nhất. Kết quả: A (độ mạnh điều khiển), τ, d, độ khớp r².
//  4) Thiết kế: với mô hình đó + đúng bộ lọc D-term đang dùng, tìm P, D lớn nhất (đáp ứng nhanh nhất) sao cho
//     đỉnh hàm độ nhạy Ms = max|1/(1+L)| ≤ ngưỡng (≈ dự trữ pha 40–50°, dự trữ biên > 6 dB) cả khi D đang ở
//     D_min. I giữ tỉ lệ I/P hiện tại, D_min giữ tỉ lệ D_min/D, FF = AT_FF × (1/A) (FF lý tưởng bù quán tính).
#include <math.h>
#include "fastmath.h"
#include <stdint.h>
#include <string.h>

namespace ATune {


// Cùng thang với pid.h
constexpr float P_SCALE  = 1.0f / 20000.0f;
constexpr float D_SCALE  = 1.0f / 1500000.0f;
constexpr float FF_SCALE = 1.0f / 5000000.0f;

constexpr int REC_HZ = 1600;          // tần số ghi
constexpr int MAXN = 6400;            // 4 s
constexpr int WARM = 800;             // 0,5 s kích thích trước khi ghi (biên độ ổn định)

// ------------------------------------------------------------------
//  Bộ kích thích (chạy trong vòng rate, mỗi mẫu)
// ------------------------------------------------------------------
struct Exciter {
  uint32_t rng = 0x12345u;
  int left = 0; float s = 1, amp = 0.03f;
  float target = 60, ampMax = 0.2f, ampMin = 0.01f;
  float acc = 0; int n = 0; float lp = 0;     // float: S3 không có FPU double (double = phần mềm)
  float fsK = 0, kLp = 0; int nUpd = 1;        // hằng số theo fs, tính lại chỉ khi fs đổi (bỏ 2 phép chia mỗi mẫu)
  void start(float tgtRms, float aMax, float a0 = 0.03f) { target = tgtRms; ampMax = aMax; amp = a0; left = 0; acc = 0; n = 0; lp = 0; }
  FC_INLINE float step(float rate, float fs) {
    if (fs != fsK) { fsK = fs; kLp = 6.2831853f * 30.0f / fs; nUpd = (int)(fs / 8); if (nUpd < 1) nUpd = 1; }
    if (--left <= 0) {
      rng = rng * 1664525u + 1013904223u;
      float r = ((rng >> 8) & 0xFFFF) / 65536.0f;
      left = (int)((0.006f + 0.030f * r) * fs);
      if (left < 1) left = 1;
      s = -s;
    }
    lp += (rate - lp) * kLp;                        // đo RMS trên tốc độ quay đã lọc 30 Hz: rung cánh không làm giảm biên độ
    acc += lp * lp;
    if (++n >= nUpd) {                           // 8 lần/s chỉnh biên độ
      float rms = FM::sqrt_(acc / n);
      amp *= clampf(target / FM::fmx(rms, 1.0f), 0.8f, 1.25f);
      if (fabsf(lp) > 5 * target) amp *= 0.5f;   // an toàn
      amp = clampf(amp, ampMin, ampMax);
      acc = 0; n = 0;
    }
    return s * amp;
  }
};

// ------------------------------------------------------------------
//  Nhận dạng
// ------------------------------------------------------------------
struct Plant { float A = 0, tau = 0, d = 0, c = 0, b = 0, r2 = 0, uRms = 0, wRms = 0; bool ok = false; };

constexpr int NT = 24;                // số giá trị τ
constexpr int ND = 25;                // d = 0..24 mẫu (0–15 ms ở 1,6 kHz)
constexpr int W = 8;                  // đoạn 5 ms

inline float tauOf(int i) { return 0.006f * powf(200.0f / 6.0f, i / (float)(NT - 1)); }

// Giải hệ 3x3 đối xứng (Gauss), trả về false nếu suy biến
inline bool solve3(double M[3][3], double v[3], double x[3]) {
  double a[3][4];
  for (int i = 0; i < 3; i++) { for (int j = 0; j < 3; j++) a[i][j] = M[i][j]; a[i][3] = v[i]; }
  for (int c = 0; c < 3; c++) {
    int p = c; for (int r = c + 1; r < 3; r++) if (fabs(a[r][c]) > fabs(a[p][c])) p = r;
    if (fabs(a[p][c]) < 1e-30) return false;
    if (p != c) for (int k = 0; k < 4; k++) { double t = a[c][k]; a[c][k] = a[p][k]; a[p][k] = t; }
    for (int r = 0; r < 3; r++) if (r != c) {
      double f = a[r][c] / a[c][c];
      for (int k = c; k < 4; k++) a[r][k] -= f * a[c][k];
    }
  }
  for (int i = 0; i < 3; i++) x[i] = a[i][3] / a[i][i];
  return true;
}

// Lọc thông thấp Butterworth bậc 2 (tại chỗ). Lọc CÙNG một bộ lọc cho cả u và ω không làm đổi quan hệ
// tuyến tính giữa chúng, nhưng bỏ được rung cánh/motor (≥ 100 Hz) khỏi gyro -> nhận dạng ổn định khi rung lớn.
inline void lowpass2(float* x, int n, float fc, float fs) {
  float w = 6.2831853f * fc / fs, sn = sinf(w), cs = cosf(w), al = sn / 1.41421356f, a0 = 1 + al;
  float b0 = (1 - cs) * 0.5f / a0, b1 = (1 - cs) / a0, b2 = b0, a1 = -2 * cs / a0, a2 = (1 - al) / a0;
  float z1 = x[0] * (1 - b0), z2 = x[0] * (b2 - a2);         // khởi tạo trạng thái ổn định theo mẫu đầu
  for (int i = 0; i < n; i++) { float in = x[i], y = b0 * in + z1; z1 = b1 * in - a1 * y + z2; z2 = b2 * in - a2 * y; x[i] = y; }
}

// u: lệnh trục (đơn vị ga), w: tốc độ quay (deg/s), n mẫu, dt (s). Hai mảng bị lọc tại chỗ.
// work: bộ nhớ tạm >= 2*n float.
inline bool identify(float* u, float* w, int n, float dt, float* work, Plant& P, const char*& why) {
  P = Plant();
  if (n < 1600) { why = "chưa đủ dữ liệu"; return false; }
  lowpass2(u, n, 70.0f, 1.0f / dt);
  lowpass2(w, n, 70.0f, 1.0f / dt);
  double su = 0, sw = 0;
  for (int i = 0; i < n; i++) { su += (double)u[i] * u[i]; sw += (double)w[i] * w[i]; }
  P.uRms = sqrtf((float)(su / n)); P.wRms = sqrtf((float)(sw / n));
  if (P.uRms < 0.005f) { why = "kích thích quá yếu"; return false; }
  float* M = work;            // tích lũy m·dt, m = u qua PT1(τ)
  float* C = work + n;        // theo đoạn: [0, nW) = −Σω·dt (x1), [nW, 2nW) = Δω (y)
  const int K0 = ND + 2, nW = (n - K0 - 1) / W;   // -1: cửa sổ cuối đọc w[e] với e <= n-1 (trước đây đọc quá cuối mảng 1 mẫu)
  if (nW < 100) { why = "chưa đủ dữ liệu"; return false; }
  // Các tổng không phụ thuộc τ, d (tính một lần). ESP32-S3 không có FPU double: vòng trong dùng float.
  float s11 = 0, s1 = 0, s1y = 0, sy = 0, syy = 0;
  for (int j = 0; j < nW; j++) {
    int st = K0 + j * W, e = st + W;
    float x1 = 0; for (int i = st; i < e; i++) x1 -= w[i] * dt;
    float yv = w[e] - w[st];
    C[j] = x1; C[nW + j] = yv;
    s11 += x1 * x1; s1 += x1; s1y += x1 * yv; sy += yv; syy += yv * yv;
  }
  const double x2 = W * dt;
  double bestRes = 1e300; int bi = -1, bd = -1; double bx[3] = {0, 0, 0};
  for (int ti = 0; ti < NT; ti++) {
    float tau = tauOf(ti), k = dt / (tau + dt), y = u[0], acc = 0;
    for (int i = 0; i < n; i++) { y += k * (u[i] - y); acc += y * dt; M[i] = acc; }
    for (int d = 0; d < ND; d++) {
      // Δω_j = A·(M[e−d] − M[s−d]) − c·Σω·dt + b·W·dt   (bình phương tối thiểu 3 ẩn)
      float s00 = 0, s01 = 0, s0 = 0, s0y = 0;
      for (int j = 0; j < nW; j++) {
        int st = K0 + j * W;
        float x0 = M[st + W - d] - M[st - d];
        s00 += x0 * x0; s01 += x0 * C[j]; s0 += x0; s0y += x0 * C[nW + j];
      }
      double S[3][3] = {{s00, s01, x2 * s0}, {s01, s11, x2 * s1}, {x2 * s0, x2 * s1, x2 * x2 * nW}};
      double v[3] = {s0y, s1y, x2 * sy}, x[3];
      if (!solve3(S, v, x)) continue;
      double res = syy - (x[0] * v[0] + x[1] * v[1] + x[2] * v[2]);
      if (res < bestRes) { bestRes = res; bi = ti; bd = d; bx[0] = x[0]; bx[1] = x[1]; bx[2] = x[2]; }
    }
  }
  if (bi < 0) { why = "không giải được"; return false; }
  P.tau = tauOf(bi); P.d = bd * dt; P.A = (float)bx[0]; P.c = (float)bx[1]; P.b = (float)bx[2];
  // Độ khớp: đánh giá trên đoạn 20 ms (đoạn 5 ms dùng để ước lượng thì nhiễu gyro chiếm tỉ lệ lớn, r² thấp
  // dù tham số đúng). Tính lại m(τ) tốt nhất rồi so Δω dự đoán với Δω đo.
  {
    float tau = P.tau, k = dt / (tau + dt), y = u[0], acc = 0;
    for (int i = 0; i < n; i++) { y += k * (u[i] - y); acc += y * dt; M[i] = acc; }
    const int W2 = 32; int nW2 = (n - K0 - 1) / W2; double res = 0, yy = 0, ys = 0;
    for (int j = 0; j < nW2; j++) {
      int s = K0 + j * W2, e = s + W2;
      double x1 = 0; for (int i = s; i < e; i++) x1 -= w[i] * dt;
      double pred = bx[0] * ((double)M[e - bd] - M[s - bd]) + bx[1] * x1 + bx[2] * W2 * dt;
      double yv = (double)w[e] - w[s];
      res += (yv - pred) * (yv - pred); yy += yv * yv; ys += yv;
    }
    double tot = yy - ys * ys / (nW2 > 0 ? nW2 : 1);
    P.r2 = (float)(1.0 - res / (tot > 0 ? tot : 1));
  }
  if (P.A <= 0) { why = "dấu điều khiển ngược (sai MIX / hướng motor?)"; return false; }
  if (P.r2 < 0.75f) { why = "mô hình không khớp (rung / gió / kích thích yếu)"; return false; }
  if (P.c < 0) P.c = 0;
  why = ""; P.ok = true;
  return true;
}

// ------------------------------------------------------------------
//  Thiết kế
// ------------------------------------------------------------------
struct Cx { float r, i; };
inline Cx cmul(Cx a, Cx b) { return {a.r * b.r - a.i * b.i, a.r * b.i + a.i * b.r}; }
inline Cx cdiv(Cx a, Cx b) { float d = b.r * b.r + b.i * b.i; return {(a.r * b.r + a.i * b.i) / d, (a.i * b.r - a.r * b.i) / d}; }
inline float cabs2(Cx a) { return a.r * a.r + a.i * a.i; }

struct DesignIn {
  Plant p;
  bool yaw = false;
  int dType = 1; float dHz = 75, d2Hz = 150;   // bộ lọc D-term
  float tpa = 1;                               // hệ số TPA khi treo (TPA_MODE 1: chỉ D)
  float msMax = 1.65f;                           // ngưỡng đỉnh độ nhạy |1/(1+L)| (độ "hung hăng")
  float mtMax = 1.10f;                         // ngưỡng đỉnh |L/(1+L)| (giới hạn vọt lố)
  float iRatio = 1.65f;                        // I/P
  float dminRatio = 0.75f;                     // D_min/D
  float ffGain = 0.6f;                         // FF = ffGain × lý tưởng (0 = giữ nguyên, trả F = -1)
  float dMax = 60, pMax = 200;
  float extraDelay = 0.0004f;                  // tính toán + ZOH vòng rate
};
struct Gains { float P = 0, I = 0, D = 0, Dmin = 0, F = -1; float wcHz = 0, pmDeg = 0, ms = 0, msDmin = 0; bool ok = false; };

// Đáp ứng tần số bộ lọc D-term
inline Cx dFilter(const DesignIn& in, float w) {
  Cx h{1, 0};
  float w1 = 6.2831853f * in.dHz;
  if (in.dHz > 0) {
    if (in.dType == 0) h = cdiv({1, 0}, {1, w / w1});
    else if (in.dType == 1) { float wc = w1 * 1.553774f; Cx a = cdiv({1, 0}, {1, w / wc}); h = cmul(a, a); }
    else { float x = w / w1; h = cdiv({1, 0}, {1 - x * x, 1.41421356f * x}); }
  }
  if (in.d2Hz > 0) h = cmul(h, cdiv({1, 0}, {1, w / (6.2831853f * in.d2Hz)}));
  return h;
}

constexpr int NF = 160;
inline float freqOf(int i) { return 2.0f * powf(4000.0f / 2.0f, i / (float)(NF - 1)); }   // rad/s

// L(jw) = C(jw)·P(jw); trả về Ms và tần số cắt biên độ (rad/s), dự trữ pha (độ)
inline void loopEval(const DesignIn& in, float kp, float ki, float kd, float& ms, float& wc, float& pm, float* mtOut = nullptr) {
  const Plant& p = in.p;
  float dly = p.d + in.extraDelay;
  ms = 0; wc = 0; pm = 180; bool found = false; float mt = 0;
  for (int i = 0; i < NF; i++) {
    float w = freqOf(i);
    Cx Dp = cmul({0, w * kd}, dFilter(in, w));
    Cx C{kp + Dp.r, Dp.i - ki / w};
    // P = A e^{-jwd} / ((jw + c)(1 + jwτ))
    Cx den = cmul({p.c, w}, {1, w * p.tau});
    Cx G = cdiv({p.A * cosf(w * dly), -p.A * sinf(w * dly)}, den);
    Cx L = cmul(C, G);
    Cx S = cdiv({1, 0}, {1 + L.r, L.i});
    float s = sqrtf(cabs2(S));
    if (s > ms) ms = s;
    float tm = sqrtf(cabs2(L)) * s; if (tm > mt) mt = tm;
    if (!found && cabs2(L) < 1.0f) {
      found = true; wc = w;
      float ph = atan2f(L.i, L.r) * 57.29578f;           // (-180, 180]
      pm = 180.0f + (ph > 0 ? ph - 360.0f : ph);
    }
  }
  if (mtOut) *mtOut = mt;
}

// AT_AGGR 0..1 -> ngưỡng Ms / Mt (0 = êm, ít vọt; 1 = nhanh, gắt)
inline void aggrToLimits(float aggr, float& ms, float& mt) { aggr = clampf(aggr, 0, 1); ms = 1.45f + 0.4f * aggr; mt = 1.03f + 0.14f * aggr; }

inline bool design(const DesignIn& in, Gains& g) {
  g = Gains();
  const Plant& p = in.p;
  if (!p.ok || p.A <= 0) return false;
  float best = -1;
  int nr = in.yaw ? 1 : 15;
  for (int ri = 0; ri < nr; ri++) {
    float r = ri * 0.1f;                                 // kd = r·τ·kp (r = 1: D triệt cực motor)
    auto feasible = [&](float kp, float& wc, float& pm, float& ms1, float& ms2) {
      float kd = r * p.tau * kp, ki = kp * in.iRatio, mt;
      loopEval(in, kp, ki, kd, ms1, wc, pm, &mt);
      float mtLim = in.mtMax + (in.yaw ? 0.1f : 0.0f);
      if (ms1 > in.msMax || mt > mtLim) return false;
      if (wc < 6.0f * in.iRatio) return false;                   // tần số cắt phải trên điểm 0 của I nhiều lần
      if (r > 0 && in.dminRatio < 0.999f) {
        float w2, pm2, mt2; loopEval(in, kp, ki, kd * in.dminRatio, ms2, w2, pm2, &mt2);
        if (ms2 > in.msMax + 0.15f || mt2 > mtLim + 0.1f) return false;
      } else ms2 = ms1;
      return true;
    };
    // Tìm P lớn nhất đạt yêu cầu: quét từ trên xuống theo lưới log (P rất nhỏ cũng có thể "không đạt" vì I
    // chiếm ưu thế ở tần số thấp -> hàm không đơn điệu, nên không chia đôi từ dưới lên), rồi tinh chỉnh chia đôi.
    float hi = in.pMax * P_SCALE, lo = -1, wc, pm, m1, m2;
    const int NG = 32; const float kMin = 2.0f * P_SCALE;        // P >= 2
    float prev = hi;
    for (int i = 0; i <= NG; i++) {
      float kp = hi * powf(kMin / hi, i / (float)NG);
      if (feasible(kp, wc, pm, m1, m2)) { lo = kp; hi = prev; break; }
      prev = kp;
    }
    if (lo < 0) continue;
    if (lo < hi) for (int it = 0; it < 10; it++) { float mid = sqrtf(lo * hi); if (feasible(mid, wc, pm, m1, m2)) lo = mid; else hi = mid; }
    float kp = lo, kd = r * p.tau * kp;
    float D = kd / (D_SCALE * fmaxf(in.tpa, 0.3f));
    if (D > in.dMax) continue;
    feasible(kp, wc, pm, m1, m2);
    // mục tiêu: P lớn nhất (bám lệnh + chống nhiễu động tốt nhất); D chỉ dùng khi nó cho phép tăng P
    // (ưu tiên D nhỏ khi P gần như nhau: P phải lớn hơn ≥ 3% mới đổi sang D lớn hơn)
    if (kp > best * 1.03f) {
      best = kp;
      g.P = kp / P_SCALE; g.D = D; g.wcHz = wc / 6.2831853f; g.pmDeg = pm; g.ms = m1; g.msDmin = m2;
    }
  }
  if (best <= 0) return false;
  g.I = g.P * in.iRatio;
  g.Dmin = g.D * in.dminRatio;
  g.F = in.ffGain > 0 ? clampf(in.ffGain / (p.A * FF_SCALE), 0.0f, 500.0f) : -1.0f;
  g.P = clampf(g.P, 5.0f, in.pMax); g.I = clampf(g.I, 0.0f, 200.0f);
  g.ok = true;
  return true;
}

}  // namespace ATune
