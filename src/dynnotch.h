#pragma once
// Notch động kiểu Betaflight: phân tích phổ gyro bằng FFT, tìm tối đa 3 đỉnh rung
// (thường là tần số quay motor / cánh quạt) và đặt notch biquad bám theo từng đỉnh.
//
//  * Lấy mẫu: gyro (đã bù bias, chưa lọc) giảm mẫu về ~1,6 kHz -> phân tích tới ~720 Hz
//  * FFT 128 điểm, cửa sổ Hann (~80 ms), nội suy Gauss -> sai số tần số ~1–2 Hz
//  * Mỗi trục được phân tích lại mỗi ~3 ms (cửa sổ trượt chồng lấn)
//  * Gán đỉnh -> notch theo khoảng cách gần nhất để notch không nhảy qua lại
//
// Thuần C++ (không phụ thuộc Arduino) để chạy thử trên PC: test/sim_dyn.cpp
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "fastmath.h"

namespace DynNotch {

constexpr int N = 128;          // điểm FFT
constexpr int HALF = N / 2;
constexpr int MAXN = 3;         // số notch tối đa mỗi trục

// Giảm mẫu ×2 (3,2 -> 1,6 kHz) cho bộ phân tích, có lọc chống chồng phổ.
// Trước 15/10/2026 chỉ lấy trung bình 2 mẫu: rung 880–1500 Hz (họa âm bậc 2 của motor ở ga cao) chỉ bị giảm ~3–10 dB
// và gập xuống thành đỉnh GIẢ ở 1600 − f (100–720 Hz) -> notch động có thể đặt vào chỗ không có rung thật.
// Bây giờ: FIR nửa băng 39 nhịp (thiết kế Parks–McClellan: phẳng ±0,1 dB tới 720 Hz, chặn ≥ 40 dB từ 880 Hz).
// Hệ số chẵn = 0 nên mỗi mẫu ra chỉ 10 phép nhân / trục, và chỉ tính ở mỗi mẫu thứ 2. Trễ 19 mẫu (6 ms): không ảnh
// hưởng gì (chỉ dùng để tìm tần số; cửa sổ FFT đã dài ~80 ms). Gyro dùng để điều khiển KHÔNG đi qua bộ lọc này.
struct Decim2 {
  static constexpr int C = 19, B = 64;          // tâm bộ lọc, bộ đệm vòng (lũy thừa 2 ≥ 39)
  float h[10] = { 3.24039050e-01f, -1.05489065e-01f, 6.03595312e-02f, -4.00955846e-02f, 2.82473022e-02f, -2.03444933e-02f, 1.46700009e-02f, -1.04408416e-02f, 7.23537350e-03f, -8.18127327e-03f };
  float buf[3][B];
  uint32_t n = 0;
  Decim2() { memset(buf, 0, sizeof(buf)); }
  // trả về true khi có mẫu ra (mỗi 2 mẫu vào)
  FC_INLINE bool push(float x, float y, float z, float o[3]) {
    const uint32_t w = n & (B - 1);
    buf[0][w] = x; buf[1][w] = y; buf[2][w] = z;
    if ((++n & 1) != 0) return false;
    const uint32_t c = (w - C) & (B - 1);
    for (int a = 0; a < 3; a++) {
      const float* b = buf[a];
      float s = 0.5f * b[c];
      for (int k = 0; k < 10; k++) { const uint32_t d = 2 * k + 1; s += h[k] * (b[(c - d) & (B - 1)] + b[(c + d) & (B - 1)]); }
      o[a] = s;
    }
    return true;
  }
};

struct Config {
  int count = 3;                // 0 = tắt
  float q = 3.0f;               // độ rộng notch (Q), lớn = hẹp
  float minHz = 100, maxHz = 600;
  float fs = 1600;              // tần số mẫu đưa vào bộ phân tích
  float smoothHz = 12;          // làm mượt tần số notch (Hz)
};

class Analyzer {
 public:
  // ---------- phía ghi (vòng rate, core 1) ----------
  FC_INLINE void push(float x, float y, float z) {
    uint32_t w = wr_ & (N - 1);
    ring_[0][w] = x; ring_[1][w] = y; ring_[2][w] = z;
    wr_ = wr_ + 1;
  }
  uint32_t samples() const { return wr_; }

  // ---------- phía phân tích (task ưu tiên thấp) ----------
  // freq[a][i]: tần số notch hiện tại; seq[a] tăng mỗi lần trục a có kết quả mới
  float freq[3][MAXN];
  volatile uint32_t seq[3] = {0, 0, 0};
  float specDb[3][HALF];        // phổ (dB, đã làm mượt) cho web
  float peakHz[3][MAXN];        // đỉnh tìm được lần gần nhất (0 = không có)
  float noiseDb[3] = {0, 0, 0};

  Analyzer() {
    for (int i = 0; i < N; i++) win_[i] = 0.5f - 0.5f * cosf(6.2831853f * i / (N - 1));
    for (int i = 0; i < HALF; i++) { cos_[i] = cosf(6.2831853f * i / N); sin_[i] = -sinf(6.2831853f * i / N); }
    for (int i = 0; i < N; i++) {
      int r = 0; for (int b = 1, k = i; b < N; b <<= 1, k >>= 1) r = (r << 1) | (k & 1);
      rev_[i] = (uint8_t)r;
    }
    memset(ring_, 0, sizeof(ring_)); memset(specDb, 0, sizeof(specDb)); memset(peakHz, 0, sizeof(peakHz));
    Config c; reset(c);
  }

  void reset(const Config& c) {
    for (int a = 0; a < 3; a++)
      for (int i = 0; i < MAXN; i++)
        freq[a][i] = c.minHz + (i + 1) * (c.maxHz - c.minHz) / (MAXN + 1);
  }

  // Phân tích trục a. dt: thời gian kể từ lần phân tích trước của chính trục này (s).
  void analyze(int a, const Config& c, float dt) {
    // Sao chép cửa sổ mới nhất (mẫu cũ nhất trước), bỏ thành phần DC
    uint32_t w = wr_;
    float tmp[N], mean = 0;
    for (int i = 0; i < N; i++) { tmp[i] = ring_[a][(w + i) & (N - 1)]; mean += tmp[i]; }
    mean /= N;
    for (int i = 0; i < N; i++) { re_[rev_[i]] = (tmp[i] - mean) * win_[i]; im_[rev_[i]] = 0; }
    fft();
    float pw[HALF];
    for (int k = 0; k < HALF; k++) pw[k] = re_[k] * re_[k] + im_[k] * im_[k] + 1e-9f;

    float binHz = c.fs / N;
    float maxHz = fminf(c.maxHz, c.fs * 0.45f);
    int k0 = (int)ceilf(c.minHz / binHz), k1 = (int)floorf(maxHz / binHz);
    if (k0 < 2) k0 = 2;
    if (k1 > HALF - 2) k1 = HALF - 2;

    // Phổ cho web (dB, làm mượt nhẹ)
    for (int k = 0; k < HALF; k++) {
      float db = 10.0f * log10f(pw[k]);
      specDb[a][k] += (db - specDb[a][k]) * 0.25f;
    }
    if (k1 <= k0 || c.count <= 0) { seq[a] = seq[a] + 1; return; }

    // Nền nhiễu = trung vị trong dải tìm kiếm
    float srt[HALF]; int m = 0;
    for (int k = k0; k <= k1; k++) srt[m++] = pw[k];
    for (int i = 1; i < m; i++) { float v = srt[i]; int j = i - 1; while (j >= 0 && srt[j] > v) { srt[j + 1] = srt[j]; j--; } srt[j + 1] = v; }
    float floorP = srt[m / 2];
    noiseDb[a] = 10.0f * log10f(floorP);

    // Tìm các đỉnh cục bộ đủ cao (> nền x 6, tức +7,8 dB)
    struct Pk { float hz, p; } pk[MAXN]; int np = 0;
    for (int k = k0; k <= k1; k++) {
      if (!(pw[k] > pw[k - 1] && pw[k] >= pw[k + 1] && pw[k] > floorP * 6.0f)) continue;
      // nội suy Gauss trên log biên độ
      float la = logf(pw[k - 1]), lb = logf(pw[k]), lc = logf(pw[k + 1]);
      float den = la - 2 * lb + lc;
      float d = den < -1e-6f ? 0.5f * (la - lc) / den : 0.0f;
      if (d > 0.5f) d = 0.5f; if (d < -0.5f) d = -0.5f;
      Pk p{ (k + d) * binHz, pw[k] };
      // giữ MAXN đỉnh mạnh nhất
      if (np < MAXN) pk[np++] = p;
      else { int mi = 0; for (int i = 1; i < np; i++) if (pk[i].p < pk[mi].p) mi = i; if (p.p > pk[mi].p) pk[mi] = p; }
    }
    // sắp xếp giảm dần theo độ mạnh
    for (int i = 0; i < np; i++) for (int j = i + 1; j < np; j++) if (pk[j].p > pk[i].p) { Pk t = pk[i]; pk[i] = pk[j]; pk[j] = t; }
    int cnt = c.count > MAXN ? MAXN : c.count;
    if (np > cnt) np = cnt;
    // bỏ đỉnh phụ quá yếu so với đỉnh chính (< -17 dB): tránh notch thừa chạy lung tung
    while (np > 1 && pk[np - 1].p < pk[0].p * 0.02f) np--;
    for (int i = 0; i < MAXN; i++) peakHz[a][i] = i < np ? pk[i].hz : 0;

    // Gán đỉnh mạnh trước cho notch gần nhất chưa dùng; làm mượt tần số
    bool used[MAXN] = {false, false, false};
    float k = 1.0f - expf(-6.2831853f * c.smoothHz * (dt > 0 ? dt : 0.003f));
    for (int i = 0; i < np; i++) {
      int best = -1; float bd = 1e9f;
      for (int j = 0; j < cnt; j++) { if (used[j]) continue; float dd = fabsf(freq[a][j] - pk[i].hz); if (dd < bd) { bd = dd; best = j; } }
      if (best < 0) break;
      used[best] = true;
      // đỉnh mạnh nhất bám nhanh hơn
      float kk = i == 0 ? k : k * 0.6f;
      float f = freq[a][best] + (pk[i].hz - freq[a][best]) * kk;
      if (f < c.minHz) f = c.minHz;
      if (f > maxHz) f = maxHz;
      freq[a][best] = f;
    }
    seq[a] = seq[a] + 1;
  }

 private:
  float ring_[3][N];
  volatile uint32_t wr_ = 0;
  float win_[N], cos_[HALF], sin_[HALF], re_[N], im_[N];
  uint8_t rev_[N];

  void fft() {
    for (int len = 2; len <= N; len <<= 1) {
      int half = len >> 1, step = N / len;
      for (int i = 0; i < N; i += len) {
        for (int j = 0; j < half; j++) {
          float wr = cos_[j * step], wi = sin_[j * step];
          int u = i + j, v = u + half;
          float tr = re_[v] * wr - im_[v] * wi, ti = re_[v] * wi + im_[v] * wr;
          re_[v] = re_[u] - tr; im_[v] = im_[u] - ti;
          re_[u] += tr; im_[u] += ti;
        }
      }
    }
  }
};

// ------------------------------------------------------------------
//  Notch theo ga: học quan hệ "tần số rung motor ~ mức motor trung bình" từ các đỉnh FFT (f = c0 + c1·m, hồi quy
//  có quên dần ~30 s), rồi đặt notch NGAY theo ga hiện tại. FFT cần ~160 ms cửa sổ nên khi đẩy/giảm ga nhanh
//  notch động trễ; notch theo ga bám tức thì. Thuần C++ (test/sim_thrnotch.cpp).
// ------------------------------------------------------------------
struct ThrModel {
  double sw = 0, sm = 0, sf = 0, smm = 0, smf = 0;
  float c0 = 0, c1 = 0; bool ok = false; uint32_t n = 0;
  void add(float m, float f, float dt) {
    double k = exp(-dt / 30.0);
    sw = sw * k + 1; sm = sm * k + m; sf = sf * k + f; smm = smm * k + (double)m * m; smf = smf * k + (double)m * f;
    n++;
    double var = smm / sw - (sm / sw) * (sm / sw);
    if (var > 0.0025) {                        // đã thấy dải ga >= ~0,1: hồi quy đầy đủ
      double b = (smf / sw - (sm / sw) * (sf / sw)) / var;
      c1 = (float)b; c0 = (float)(sf / sw - b * sm / sw);
    } else if (sm > 1e-6) {                    // ga gần như không đổi: tỉ lệ thuận (vòng quay ~ ga)
      c1 = (float)(sf / sm); c0 = 0;
    }
    ok = n > 30 && c1 > 0;
  }
  FC_INLINE float predict(float m, float lo, float hi) const { float f = c0 + c1 * m; return f < lo ? lo : (f > hi ? hi : f); }
};

}  // namespace DynNotch
