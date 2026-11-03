// Lọc gyro / D-term động theo ga: so với lọc cố định.
//   g++ -O2 -std=c++17 -Isrc test/sim_dynlpf.cpp -o sim_dynlpf && ./sim_dynlpf
// Gyro 3,2 kHz = chuyển động thật + rung motor (tần số theo ga: ~90 Hz ở idle -> ~480 Hz ở ga max, họa âm bậc 2)
// + cộng hưởng khung cố định 210 Hz nhỏ + nhiễu trắng. Chuỗi lọc giống vòng rate: notch động (FFT) -> PT2.
// Đo ở ga thấp (0,25) và ga cao (0,75): nhiễu còn lại trên gyro và trên D-term, và độ trễ pha của chuỗi lọc ở 30 Hz
// (đo bằng một bản sao chuỗi lọc chạy trên sóng sin 30 Hz sạch, cùng hệ số từng mẫu).
#include "dynnotch.h"
#include "filters.h"
#include <cstdio>
#include <cmath>
#include <random>

static float curve(float t) { return t + 0.5f * t * (1 - t); }   // giống firmware (BF dyn_lpf_curve_expo 5)

struct Res { double nG = 0, nD = 0, lagG = 0, lagD = 0; };

static Res run(float thr, bool dyn, float gMin, float gMax, float dMin, float dMax) {
  const float fs = 3200, dt = 1 / fs;
  DynNotch::Config c; c.fs = 1600; c.count = 3; c.q = 3; c.minHz = 80; c.maxHz = 600;
  DynNotch::Analyzer an; an.reset(c);
  Biquad nf[3], nfT[3];
  Pt2 lp, lpT; Pt2 dl, dlT; Pt1 dl2, dl2T;
  std::mt19937 rng(3); std::normal_distribution<float> nd(0, 1);
  float dec = 0; int decN = 0; float since = 0; uint32_t seen = 0;
  float fm = 90 + 390 * thr, ph1 = 0, ph2 = 0, ph3 = 0;
  float prevG = 0, prevGT = 0, prevRef = 0;
  double sG = 0, sD = 0; int n = 0;
  // trễ: tương quan chéo của đầu ra bản sao với sin/cos 30 Hz
  double sc = 0, ss = 0, dc = 0, ds = 0;
  float gHz = dyn ? gMin + (gMax - gMin) * curve(thr) : gMin, dHz = dyn ? dMin + (dMax - dMin) * curve(thr) : dMin;
  for (int i = 0; i < (int)(4 * fs); i++) {
    float t = i * dt;
    ph1 += 6.2831853f * fm * dt; ph2 += 6.2831853f * 2 * fm * dt; ph3 += 6.2831853f * 210 * dt;
    float motion = 60 * sinf(6.2831853f * 4 * t) + 25 * sinf(6.2831853f * 19 * t);
    float noise = (25 + 40 * thr) * sinf(ph1) + 12 * sinf(ph2) + 6 * sinf(ph3) + 3 * nd(rng);
    float g = motion + noise;
    float test = sinf(6.2831853f * 30 * t);
    dec += g; if (++decN == 2) { an.push(dec / 2, 0, 0); dec = 0; decN = 0; }
    since += dt; if (since >= 0.003f) { an.analyze(0, c, since); since = 0; }
    if (an.seq[0] != seen) { seen = an.seq[0]; for (int k = 0; k < 3; k++) { nf[k].setNotchQ(an.freq[0][k], c.q, fs); nfT[k] = nf[k]; nfT[k].z1 = nfT[k].z2 = 0; } }
    // chuỗi lọc là tuyến tính: chạy riêng phần NHIỄU (đo nhiễu còn lại, không lẫn sai số do trễ) và sin 30 Hz (đo trễ)
    float y = noise, yt = test;
    for (int k = 0; k < 3; k++) { y = nf[k].apply(y); }
    // bản sao: cùng hệ số notch, trạng thái riêng
    static Biquad cp[3]; for (int k = 0; k < 3; k++) { cp[k].b0 = nf[k].b0; cp[k].b1 = nf[k].b1; cp[k].b2 = nf[k].b2; cp[k].a1 = nf[k].a1; cp[k].a2 = nf[k].a2; cp[k].active = nf[k].active; yt = cp[k].apply(yt); }
    y = lp.apply(y, gHz, dt); yt = lpT.apply(yt, gHz, dt);
    // D-term: đạo hàm + PT2 tầng 1 + PT1 150 Hz tầng 2 (như mặc định)
    float d = (y - prevG) * fs; prevG = y; d = dl2.apply(dl.apply(d, dHz, dt), 150, dt);
    float dt_ = (yt - prevGT) * fs; prevGT = yt; dt_ = dl2T.apply(dlT.apply(dt_, dHz, dt), 150, dt);
    // tham chiếu đạo hàm chuyển động thật
    float ref = motion; float dref = (ref - prevRef) * fs; prevRef = ref;
    if (t > 1.0f) {
      sG += y * y; sD += d * d; n++;
      float cs = cosf(6.2831853f * 30 * t), sn = sinf(6.2831853f * 30 * t);
      sc += yt * cs; ss += yt * sn; dc += dt_ * cs; ds += dt_ * sn;
    }
    (void)dref;
  }
  Res r; r.nG = sqrt(sG / n); r.nD = sqrt(sD / n);
  // pha đầu ra so với sin: atan2(cos-thành phần, sin-thành phần); trễ = -pha / (2π·30)
  double phG = atan2(sc, ss), phD = atan2(dc, ds) - M_PI / 2;   // đạo hàm sin = cos (+90°)
  while (phD > M_PI) phD -= 2 * M_PI; while (phD < -M_PI) phD += 2 * M_PI;
  r.lagG = -phG / (2 * M_PI * 30) * 1000; r.lagD = -phD / (2 * M_PI * 30) * 1000;
  return r;
}

int main() {
  printf("Chuỗi lọc: notch động 3 + PT2 gyro + D-term PT2 + PT1 150 Hz. Trễ đo ở 30 Hz.\n\n");
  printf("%-34s | ga | nhiễu gyro | nhiễu D-term | trễ gyro | trễ D-term\n", "Cấu hình");
  struct C { const char* n; bool dyn; float gMin, gMax, dMin, dMax; } cs[] = {
    {"Cố định: gyro 120, D 75 (hiện tại)", false, 120, 0, 75, 0},
    {"Động: gyro 120->250, D 75->140", true, 120, 250, 75, 140},
    {"Động: gyro 120->300, D 75->160", true, 120, 300, 75, 160},
  };
  for (auto& c : cs) for (float thr : {0.25f, 0.5f, 0.75f}) {
    Res r = run(thr, c.dyn, c.gMin, c.gMax, c.dMin, c.dMax);
    printf("%-34s |%4.2f| %7.2f dps | %8.0f dps/s | %5.2f ms | %6.2f ms\n", c.n, thr, r.nG, r.nD, r.lagG, r.lagD);
  }
}
