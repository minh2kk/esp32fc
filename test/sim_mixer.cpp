// So sánh mixer cũ (co đều 3 trục, biên tính trong miền ga, anti-windup chung) với mixer mới (src/mixer.h:
// ưu tiên roll/pitch, yaw dùng phần dư + tối thiểu MIX_YAW_MIN, biên trong miền lực đẩy, anti-windup từng trục).
//   g++ -O2 -std=c++17 -I../src sim_mixer.cpp -o sim_mixer && ./sim_mixer
#include "pid.h"
#include "mixer.h"
#include <cstdio>
#include <cmath>
#include <algorithm>

static const float MIX[4][3] = {{+1, +1, +1}, {-1, +1, -1}, {-1, -1, +1}, {+1, -1, -1}};
static unsigned rs = 11;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }

// ---- mixer cũ (y nguyên flight.cpp trước 15/10/2026) ----
static bool oldMix(const float u[3], float thr, float idle, float tmax, float e, float sh, float mot[4]) {
  float m[4], mn = 1e9f, mx = -1e9f;
  for (int i = 0; i < 4; i++) { m[i] = u[0] * MIX[i][0] + u[1] * MIX[i][1] + u[2] * MIX[i][2]; mn = fminf(mn, m[i]); mx = fmaxf(mx, m[i]); }
  float range = mx - mn, avail = tmax - idle; bool sat = false;
  if (range > avail && range > 0) { float s = avail / range; for (auto& v : m) v *= s; mn *= s; mx *= s; sat = true; }
  float t = std::clamp(thr, idle - mn, tmax - mx);
  if (e > 0.02f) { float T0 = Alt::thrustOf(t, e); for (int i = 0; i < 4; i++) mot[i] = std::clamp(Alt::throttleOf(T0 + sh * m[i], e), idle, tmax); }
  else for (int i = 0; i < 4; i++) mot[i] = std::clamp(t + m[i], idle, tmax);
  return sat;
}
// mô-men thật (miền lực đẩy, cùng đơn vị lệnh PID khi tuyến tính)
static void torque(const float mot[4], float e, float sh, float tq[3]) {
  for (int a = 0; a < 3; a++) { tq[a] = 0; for (int i = 0; i < 4; i++) tq[a] += Alt::thrustOf(mot[i], e) * MIX[i][a]; tq[a] /= 4 * sh; }
}

// ===== 1. Tĩnh: lệnh ngẫu nhiên, so mô-men thật với lệnh =====
static void staticTest(float e) {
  const float idle = 0.05f, tmax = 1.0f, hover = 0.35f, sh = e > 0.02f ? (1 - e) + 2 * e * hover : 1;
  int N = 200000, hidOld = 0, satOld = 0, satNew = 0, hidNew = 0; double rpDirOld = 0, rpDirNew = 0, yawOld = 0, yawNew = 0; int nSat = 0;
  for (int k = 0; k < N; k++) {
    float u[3] = {(rnd() - 0.5f) * 1.0f, (rnd() - 0.5f) * 1.0f, (rnd() - 0.5f) * 0.5f}, thr = 0.1f + rnd() * 0.85f;
    float mo[4], tqO[3], tqN[3];
    bool so = oldMix(u, thr, idle, tmax, e, sh, mo); torque(mo, e, sh, tqO);
    Mix::Out o; Mix::quad(MIX, u, thr, idle, tmax, e, sh, 0.2f, o); torque(o.mot, e, sh, tqN);
    // "kẹp ẩn": mô-men lệch > 3 % lệnh lớn nhất mà không báo bão hòa
    float big = fmaxf(fmaxf(fabsf(u[0]), fabsf(u[1])), fabsf(u[2]));
    float errO = 0, errN = 0;
    for (int a = 0; a < 3; a++) { errO = fmaxf(errO, fabsf(tqO[a] - u[a])); errN = fmaxf(errN, fabsf(tqN[a] - u[a] * o.k[a])); }
    if (!so && errO > 0.03f * big) hidOld++;
    if (errN > 0.03f * big) hidNew++;
    satOld += so; satNew += o.sat != 0;
    if (so || o.sat) {
      nSat++;
      // sai hướng nghiêng (roll/pitch): góc giữa mô-men thật và lệnh
      auto ang = [](float x, float y, float X, float Y) { float d = atan2f(y, x) - atan2f(Y, X); while (d > M_PI) d -= 2 * M_PI; while (d < -M_PI) d += 2 * M_PI; return fabsf(d) * 57.3f; };
      rpDirOld += ang(tqO[0], tqO[1], u[0], u[1]); rpDirNew += ang(tqN[0], tqN[1], u[0], u[1]);
      float rpm = hypotf(u[0], u[1]);
      yawOld += hypotf(tqO[0], tqO[1]) / fmaxf(rpm, 1e-6f); yawNew += hypotf(tqN[0], tqN[1]) / fmaxf(rpm, 1e-6f);
    }
  }
  printf("  e=%.1f: bão hòa cũ %.1f%% mới %.1f%% | KẸP ẨN (mô-men sai >3%% mà không báo): cũ %.2f%% mới %.3f%% | "
         "khi bão hòa: lệch hướng nghiêng TB cũ %.2f° mới %.2f°, roll/pitch thực hiện TB cũ %.0f%% mới %.0f%%\n",
         e, 100.0 * satOld / N, 100.0 * satNew / N, 100.0 * hidOld / N, 100.0 * hidNew / N, rpDirOld / nSat, rpDirNew / nSat,
         100 * yawOld / nSat, 100 * yawNew / nSat);
}

// ===== 2. Vòng kín: lật + vọt ga + xoay yaw, máy lệch yaw và lệch trọng tâm =====
struct Res { float rollErr, pitchMax, yawErr, rpInYaw, yawHold, satPct; };
static Res flight(int mode, float yawMin, float e) {
  using namespace Pid;
  const float fs = 3200, dt = 1 / fs, idle = 0.05f, tmax = 1.0f, hover = 0.35f;
  const float sh = e > 0.02f ? (1 - e) + 2 * e * hover : 1;
  RateConfig rc; rc.fs = fs; rc.ax[0] = rc.ax[1] = AxisGains{42, 70, 28, 20, 60}; rc.ax[2] = AxisGains{45, 80, 0, 0, 50};
  RateController pid;
  const float A[3] = {30000, 30000, 8000}, C[3] = {2, 2, 4};
  // nhiễu: lệch trọng tâm (roll cần 0,03 lệnh), motor lệch yaw (yaw cần 0,06 lệnh — như blackbox 14/10)
  const float dist[3] = {-A[0] * 0.03f, A[1] * 0.01f, -A[2] * 0.06f};
  float w[3] = {0, 0, 0}, th[3] = {0, 0, 0}, mot[4] = {hover, hover, hover, hover}, out[3] = {0, 0, 0};
  uint8_t mask = 0; double eR = 0, eY = 0, eH = 0; int nR = 0, nY = 0, nH = 0, nSat = 0, N = 0; float pMax = 0, rpY = 0;
  for (int k = 0; k < (int)(12 * fs); k++) {
    float t = k * dt, ph = fmodf(t, 2.0f);
    // mỗi 2 s: 0,0–0,5 s lật roll 720°/s + ga 0,9 ; 1,0–1,4 s xoay yaw 300°/s + ga 0,95 ; còn lại treo
    float sp[3] = {0, 0, 0}, thr = hover;
    if (t > 1 && ph < 0.5f) { sp[0] = 720; thr = 0.9f; }
    if (t > 1 && ph >= 1.0f && ph < 1.4f) { sp[2] = 300; thr = 0.95f; }
    float g[3]; for (int a = 0; a < 3; a++) g[a] = w[a] + (rnd() - 0.5f) * 2;
    pid.update(rc, sp, g, thr, k < 100, mode ? mask : (mask ? 7 : 0), dt, out);
    float m[4];
    if (mode == 0) { bool s = oldMix(out, thr, idle, tmax, e, sh, m); mask = s ? 7 : 0; }
    else { Mix::Out o; Mix::quad(MIX, out, thr, idle, tmax, e, sh, yawMin, o); for (int i = 0; i < 4; i++) m[i] = o.mot[i]; mask = o.sat; }
    for (int i = 0; i < 4; i++) mot[i] += (m[i] - mot[i]) * dt / (0.02f + dt);   // motor PT1 20 ms
    float tq[3]; torque(mot, e, sh, tq);
    for (int a = 0; a < 3; a++) { w[a] += (A[a] * tq[a] - C[a] * w[a] + dist[a]) * dt; th[a] += w[a] * dt; }
    if (t > 1) {
      N++; nSat += mask != 0;
      if (sp[0] > 0) { eR += (sp[0] - w[0]) * (sp[0] - w[0]); nR++; pMax = fmaxf(pMax, fabsf(w[1])); }
      if (sp[2] > 0) { eY += (sp[2] - w[2]) * (sp[2] - w[2]); nY++; rpY = fmaxf(rpY, fmaxf(fabsf(w[0]), fabsf(w[1]))); }
      if (ph >= 1.7f || (ph >= 0.8f && ph < 1.0f)) { eH += w[2] * w[2]; nH++; }
    }
  }
  return Res{(float)sqrt(eR / nR), pMax, (float)sqrt(eY / nY), rpY, (float)sqrt(eH / nH), 100.0f * nSat / N};
}

int main() {
  printf("1) Tĩnh — 200 000 lệnh ngẫu nhiên (roll/pitch ±0,5, yaw ±0,25, ga 0,1–0,95):\n");
  staticTest(0.0f); staticTest(0.5f);
  printf("\n2) Vòng kín 12 s: lật roll 720°/s + ga 0,9; xoay yaw 300°/s + ga 0,95; máy lệch trọng tâm + lệch yaw 0,06\n");
  printf("Sai lệch tốc độ quay (°/s): lật roll RMS | pitch văng khi lật (max) | xoay yaw RMS | roll/pitch văng khi xoay yaw (max) | yaw khi treo RMS | %% bão hòa\n");
  printf("%-34s | %8s | %8s | %8s | %8s | %8s | %6s\n", "Mixer", "lật roll", "pitch", "yaw", "r/p@yaw", "yaw treo", "bão hòa");
  for (float e : {0.0f, 0.5f}) {
    struct { const char* n; int mode; float ym; } cs[] = {{"cũ (co đều, AW chung)", 0, 0}, {"mới, MIX_YAW_MIN 0", 1, 0}, {"mới, MIX_YAW_MIN 0,2 (mặc định)", 1, 0.2f}, {"mới, MIX_YAW_MIN 0,5 (tối đa)", 1, 0.5f}};
    printf("  lực đẩy e = %.1f\n", e);
    for (auto& c : cs) { Res r = flight(c.mode, c.ym, e); printf("  %-32s | %8.1f | %8.1f | %8.1f | %8.1f | %8.2f | %5.1f%%\n", c.n, r.rollErr, r.pitchMax, r.yawErr, r.rpInYaw, r.yawHold, r.satPct); }
  }
}
