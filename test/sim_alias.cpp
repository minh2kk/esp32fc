// Notch động: giảm mẫu 3,2 -> 1,6 kHz bằng trung bình 2 mẫu (cũ) và bằng FIR nửa băng (mới, DynNotch::Decim2).
//   g++ -O2 -std=c++17 -I../src sim_alias.cpp -o sim_alias && ./sim_alias
// Gyro 3,2 kHz = chuyển động + rung motor f0 (quét 250 -> 650 Hz theo ga) + họa âm bậc 2 (500 -> 1300 Hz, MẠNH hơn
// f0 như hay gặp ở cánh 2 lá / ga cao) + nhiễu. Họa âm > 880 Hz gập xuống 1600 − 2·f0 khi giảm mẫu kém.
#include "dynnotch.h"
#include "filters.h"
#include <cstdio>
#include <cmath>
#include <random>

struct R { float fakePct, resid, track; };
static R run(bool fir, float h2) {
  const float fs = 3200, dt = 1 / fs;
  DynNotch::Config c; c.fs = 1600; c.count = 3; c.q = 3.0f; c.minHz = 100; c.maxHz = 720;
  DynNotch::Analyzer an; an.reset(c); DynNotch::Decim2 dec;
  Biquad nf[3]; Pt2 lp; std::mt19937 rng(3); std::normal_distribution<float> nd(0, 1);
  float acc = 0; int accN = 0, fake = 0, nt = 0; float since = 0; uint32_t seen = 0; double e = 0, trk = 0; int n = 0, ntr = 0;
  float p1 = 0, p2 = 0;
  for (int i = 0; i < (int)(10 * fs); i++) {
    float t = i * dt, f0 = 250 + 400 * (0.5f - 0.5f * cosf(6.2831853f * t / 10));
    p1 += 6.2831853f * f0 * dt; p2 += 6.2831853f * 2 * f0 * dt;
    float motion = 60 * sinf(6.2831853f * 4 * t);
    float g = motion + 20 * sinf(p1) + h2 * sinf(p2) + 3 * nd(rng);
    if (fir) { float o[3]; if (dec.push(g, 0, 0, o)) an.push(o[0], 0, 0); }
    else { acc += g; if (++accN == 2) { an.push(acc / 2, 0, 0); acc = 0; accN = 0; } }
    since += dt; if (since >= 0.003f) { an.analyze(0, c, since); since = 0; }
    if (an.seq[0] != seen) { seen = an.seq[0]; for (int k = 0; k < 3; k++) nf[k].setNotchQ(an.freq[0][k], c.q, fs); }
    float y = g; for (auto& f : nf) y = f.apply(y);
    float yl = lp.apply(y, 120, dt);
    if (t > 1) {
      float alias = 1600 - 2 * f0;
      bool aliasIn = alias > c.minHz && alias < c.maxHz && fabsf(alias - f0) > 40 && fabsf(alias - 2 * f0) > 40;
      if (aliasIn) { nt++; for (int k = 0; k < 3; k++) if (an.peakHz[0][k] > 0 && fabsf(an.peakHz[0][k] - alias) < 20) { fake++; break; } }
      float ref = 60 * sinf(6.2831853f * 4 * (t - 0.0013f));
      e += (yl - ref) * (yl - ref); n++;
      float best = 1e9; for (int k = 0; k < 3; k++) best = fminf(best, fabsf(an.freq[0][k] - f0)); trk += best; ntr++;
    }
  }
  return R{nt ? 100.0f * fake / nt : 0, (float)sqrt(e / n), (float)(trk / ntr)};
}

int main() {
  printf("Biên độ họa âm bậc 2 so với f0 (20 °/s) | FFT thấy đỉnh GIẢ ở 1600 − 2·f0 (%% thời gian) | nhiễu còn lại sau notch+PT2 (°/s RMS) | bám f0 (Hz)\n");
  for (float h2 : {10.0f, 20.0f, 40.0f}) {
    R a = run(false, h2), b = run(true, h2);
    printf("  họa âm %4.0f °/s:  CŨ  trung bình 2 mẫu: giả %5.1f%%  nhiễu %.2f  bám %.1f Hz\n", h2, a.fakePct, a.resid, a.track);
    printf("                    MỚI FIR nửa băng :  giả %5.1f%%  nhiễu %.2f  bám %.1f Hz\n", b.fakePct, b.resid, b.track);
  }
}
