// Mô phỏng notch động: g++ -O2 -std=c++17 -I../src sim_dyn.cpp -o sim_dyn && ./sim_dyn
// Gyro 3,2 kHz = chuyển động thật (≤ 30 Hz) + rung motor (tần số quét theo ga, có họa âm bậc 2) + nhiễu trắng.
#include "dynnotch.h"
#include "filters.h"
#include <cstdio>
#include <random>

int main() {
  const float fsLoop = 3200, dt = 1 / fsLoop;
  DynNotch::Config c; c.fs = 1600; c.count = 3; c.q = 3.0f; c.minHz = 100; c.maxHz = 600;
  DynNotch::Analyzer an; an.reset(c);
  Biquad nf[DynNotch::MAXN];
  Pt2 lpOnly, lpAfter;   // lọc thông thấp gyro 120 Hz như mặc định
  std::mt19937 rng(1); std::normal_distribution<float> nd(0, 1);
  float dec = 0; int decN = 0; float sinceA = 0; uint32_t seen = 0;
  double eRaw = 0, eLp = 0, eDyn = 0, trk = 0; int n = 0, nt = 0;
  float ph1 = 0, ph2 = 0;
  for (int i = 0; i < (int)(8 * fsLoop); i++) {
    float t = i * dt;
    // tần số rung: 180 Hz -> 420 Hz (đẩy ga) -> 250 Hz
    float fm = t < 2 ? 180 : t < 3 ? 180 + 240 * (t - 2) : t < 5 ? 420 : t < 6 ? 420 - 170 * (t - 5) : 250;
    ph1 += 6.2831853f * fm * dt; ph2 += 6.2831853f * fm * 2 * dt;
    float motion = 80 * sinf(6.2831853f * 3 * t) + 40 * sinf(6.2831853f * 17 * t);
    float noise = 35 * sinf(ph1) + 15 * sinf(ph2) + 4 * nd(rng);
    float g = motion + noise;

    dec += g; if (++decN == 2) { an.push(dec / 2, 0, 0); dec = 0; decN = 0; }
    sinceA += dt;
    if (sinceA >= 0.003f) { an.analyze(0, c, sinceA); sinceA = 0; }
    if (an.seq[0] != seen) { seen = an.seq[0]; for (int k = 0; k < c.count; k++) nf[k].setNotchQ(an.freq[0][k], c.q, fsLoop); }
    float y = g; for (int k = 0; k < c.count; k++) y = nf[k].apply(y);
    float yl = lpOnly.apply(g, 120, dt), yd = lpAfter.apply(y, 120, dt);
    if (t > 0.5f) {
      // sai lệch so với chuyển động thật (bỏ qua trễ pha: so với chuyển động trễ 1,3 ms)
      float ref = 80 * sinf(6.2831853f * 3 * (t - 0.0013f)) + 40 * sinf(6.2831853f * 17 * (t - 0.0013f));
      eRaw += (g - motion) * (g - motion); eLp += (yl - ref) * (yl - ref); eDyn += (yd - ref) * (yd - ref); n++;
      float best = 1e9; for (int k = 0; k < c.count; k++) best = fminf(best, fabsf(an.freq[0][k] - fm)); trk += best; nt++;
    }
    if (i % (int)(0.5f * fsLoop) == 0)
      printf("t=%.1fs rung %.0f Hz | notch %.0f %.0f %.0f Hz | đỉnh %.0f %.0f\n", t, fm, an.freq[0][0], an.freq[0][1], an.freq[0][2], an.peakHz[0][0], an.peakHz[0][1]);
  }
  printf("\nRMS nhiễu gyro thô:              %.2f dps\n", sqrt(eRaw / n));
  printf("RMS sai số chỉ lọc PT2 120 Hz:   %.2f dps\n", sqrt(eLp / n));
  printf("RMS sai số notch động + PT2:     %.2f dps\n", sqrt(eDyn / n));
  printf("Sai lệch bám tần số trung bình:  %.1f Hz\n", trk / nt);
}
