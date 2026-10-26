// Notch theo ga (DynNotch::ThrModel): khi đẩy/giảm ga nhanh, rung motor đổi tần số nhanh hơn FFT kịp bám (~80–160 ms).
// So sánh sai số gyro sau lọc: chỉ notch động vs notch động + notch theo ga.
//   g++ -O2 -std=c++17 -I../src sim_thrnotch.cpp -o sim_thrnotch && ./sim_thrnotch
#include "dynnotch.h"
#include "filters.h"
#include <cstdio>
#include <cmath>
#include <random>

struct R { double all, punch; };
R run(bool thrNotch) {
  const float fsLoop = 3200, dt = 1 / fsLoop;
  DynNotch::Config c; c.fs = 1600; c.count = 3; c.q = 3.0f; c.minHz = 100; c.maxHz = 600;
  DynNotch::Analyzer an; an.reset(c); DynNotch::ThrModel tm;
  Biquad nf[3], tn; Pt2 lp;
  std::mt19937 rng(2); std::normal_distribution<float> nd(0, 1);
  float dec = 0; int decN = 0; float sinceA = 0; uint32_t seen = 0, seenT = 0;
  double eA = 0, eP = 0; int nA = 0, nP = 0; float ph = 0, ph2 = 0, mot = 0.45f, motAvg = 0.45f;
  for (int i = 0; i < (int)(40 * fsLoop); i++) {
    float t = i * dt;
    // ga: treo 0,45, mỗi 2 s đẩy lên 0,85 trong 0,3 s rồi về (bay nhào lộn / phanh gấp), ga treo trôi nhẹ theo pin
    float ph2s = fmodf(t, 2.0f), thr = (ph2s > 1.0f && ph2s < 1.3f) ? 0.85f : 0.45f + 0.03f * sinf(t * 0.2f);
    mot += (thr - mot) * dt / 0.03f;                                 // motor trễ 30 ms
    float fm = 70 + 420 * mot;                                       // tần số rung theo vòng quay
    ph += 6.2831853f * fm * dt; ph2 += 6.2831853f * 2 * fm * dt;
    float motion = 60 * sinf(6.2831853f * 4 * t);
    float g = motion + (30 * sinf(ph) + 10 * sinf(ph2)) * (0.5f + mot) + 3 * nd(rng);
    dec += g; if (++decN == 2) { an.push(dec / 2, 0, 0); dec = 0; decN = 0; }
    sinceA += dt; if (sinceA >= 0.003f) { an.analyze(0, c, sinceA); sinceA = 0; }
    if (an.seq[0] != seen) { seen = an.seq[0]; for (int k = 0; k < 3; k++) nf[k].setNotchQ(an.freq[0][k], c.q, fsLoop);
                             if (an.peakHz[0][0] > 0 && motAvg > 0.15f) tm.add(motAvg, an.peakHz[0][0], 0.006f); }
    float y = g; for (int k = 0; k < 3; k++) y = nf[k].apply(y);
    motAvg += (mot - motAvg) * 0.02f;
    if (thrNotch && tm.ok) { if ((i & 15) == 0) tn.setNotchQ(tm.predict(motAvg, 100, 600), 4, fsLoop); y = tn.apply(y); }
    float yl = lp.apply(y, 120, dt);
    if (t > 10) {
      float ref = 60 * sinf(6.2831853f * 4 * (t - 0.0015f));
      double e = (yl - ref) * (yl - ref); eA += e; nA++;
      if (ph2s > 1.0f && ph2s < 1.5f) { eP += e; nP++; }
    }
    (void)seenT;
  }
  printf("    mô hình học được: f = %.0f + %.0f × motor (thật: 70 + 420 × motor)\n", tm.c0, tm.c1);
  return {sqrt(eA / nA), sqrt(eP / nP)};
}

int main() {
  printf("Rung motor 70 + 420×motor Hz (+ họa âm bậc 2), mỗi 2 s đẩy ga 0,45 -> 0,85 trong 0,3 s:\n");
  R a = run(false), b = run(true);
  printf("  Chỉ notch động FFT        : sai số gyro sau lọc %.2f dps (lúc đẩy ga %.2f dps)\n", a.all, a.punch);
  printf("  Notch động + notch theo ga: sai số gyro sau lọc %.2f dps (lúc đẩy ga %.2f dps)\n", b.all, b.punch);
}
