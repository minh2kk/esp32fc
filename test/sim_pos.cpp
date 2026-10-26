// Mô phỏng PosHold 2D: gió, GPS trễ + nhiễu, accel lệch, gạt cần/phanh, hướng mũi, GPS nhảy
//   g++ -O2 -std=c++17 -Isrc test/sim_pos.cpp -o simpos && ./simpos
//   WALK=0 ./simpos   (GPS không trôi: đo riêng chất lượng điều khiển)
//   ./simpos velP velI posP accel wPos wVel wBias   (quét tham số)
#include "navctl.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <deque>
static float WALK = 3;
using namespace Nav;

static float randn() { float u = (rand() + 1.0f) / (RAND_MAX + 2.0f), v = (rand() + 1.0f) / (RAND_MAX + 2.0f); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct Res { float rmsHold, maxGust, stopOver, stopTime, dirErr, glitchDev, maxBank; };

Res run(float headingDeg, CtrlConfig cc, EstConfig ec, bool verbose = false) {
  srand(11);
  const float dt = 0.002f, D2R = 0.0174533f;
  Estimator est; Controller ctl;
  float p[2] = {0, 0}, v[2] = {0, 0}, roll = 0, pitch = 0;
  float gpsWalk[2] = {0, 0};
  struct S { float t, p[2], v[2]; };
  std::deque<S> gq;
  float wind[2] = {0, 0};
  double errSq = 0; int nErr = 0;
  Res r{0, 0, 0, -1, 0, 0, 0};
  float stopPredict[2] = {0, 0}, maxOver = 0, relT = -1;
  float lastGpsT = 0;
  bool engaged = false;
  for (int i = 0; i < (int)(80 / dt); i++) {
    float t = i * dt;
    // ---- gió ----
    if (t > 10 && t < 30) { wind[0] = 5.0f; wind[1] = 2.0f; } else { wind[0] = wind[1] = 0; }
    // ---- phi công ----
    float sf = 0, sr = 0;
    if (t > 32 && t < 36) sf = 1.0f;              // đẩy cần tiến 4 s
    if (t > 50 && t < 53) sr = 1.0f;              // gạt phải 3 s
    // ---- vật lý ----
    float h = headingDeg * D2R, ch = cosf(h), sh = sinf(h);
    float aF = -G * tanf(pitch * D2R), aR = G * tanf(roll * D2R) / cosf(pitch * D2R);
    float a[2] = { aF * ch - aR * sh, aF * sh + aR * ch };
    for (int k = 0; k < 2; k++) a[k] += 0.35f * (wind[k] - v[k]);   // lực cản/gió
    for (int k = 0; k < 2; k++) { v[k] += a[k] * dt; p[k] += v[k] * dt; }
    // ---- cảm biến ----
    float aMeas[2] = { a[0] + 0.25f + 0.6f * randn(), a[1] - 0.2f + 0.6f * randn() };
    est.predict(aMeas[0], aMeas[1], dt);
    if (i % 5 == 0) gq.push_back({t, {p[0], p[1]}, {v[0], v[1]}});
    if (t - lastGpsT >= 0.1f) {                   // GPS 10 Hz, trễ 100 ms
      lastGpsT = t;
      while (gq.size() > 1 && gq[1].t <= t - 0.1f) gq.pop_front();
      S g = gq.front();
      for (int k = 0; k < 2; k++) gpsWalk[k] = 0.98f * gpsWalk[k] + 0.06f * randn();
      float gp[2] = { g.p[0] + gpsWalk[0] * WALK + 0.15f * randn(), g.p[1] + gpsWalk[1] * WALK + 0.15f * randn() };
      if (t > 65 && t < 66) gp[0] += 30;          // GPS nhảy 30 m trong 1 s
      est.correct(ec, gp[0], gp[1], g.v[0] + 0.08f * randn(), g.v[1] + 0.08f * randn(), 0.1f, 1.0f);
    }
    // ---- điều khiển ----
    if (t > 3 && !engaged && est.valid) { ctl.engage(cc, est.pos, est.vel); engaged = true; }
    float rc = 0, pc = 0;
    if (engaged) ctl.update(cc, est.pos, est.vel, sf, sr, headingDeg, dt, rc, pc);
    roll += (rc - roll) * dt / 0.12f; pitch += (pc - pitch) * dt / 0.12f;   // vòng góc ~0,12 s
    r.maxBank = fmaxf(r.maxBank, fmaxf(fabsf(rc), fabsf(pc)));
    // ---- đo ----
    if (t > 5 && t < 10) { errSq += p[0] * p[0] + p[1] * p[1]; nErr++; }
    if (t > 10 && t < 30) r.maxGust = fmaxf(r.maxGust, len2(p[0], p[1]));
    if (t > 35.998f && t < 36.0005f) {            // thả cần
      float vv = len2(v[0], v[1]); float s = vv * vv / (2 * cc.accel);
      stopPredict[0] = p[0] + v[0] / vv * s; stopPredict[1] = p[1] + v[1] / vv * s; relT = t;
      // hướng di chuyển so với hướng mũi
      float dirMove = atan2f(v[1], v[0]) / D2R; r.dirErr = fabsf(fmodf(dirMove - headingDeg + 540.0f, 360.0f) - 180.0f);
    }
    if (t > 36 && t < 46) {
      float fwd[2] = { ch, sh };
      float over = (p[0] - stopPredict[0]) * fwd[0] + (p[1] - stopPredict[1]) * fwd[1];
      maxOver = fmaxf(maxOver, over);
      if (r.stopTime < 0 && len2(v[0], v[1]) < 0.2f) r.stopTime = t - 36;
    }
    if (t > 52.998f && t < 53.0005f) {            // kiểm tra hướng gạt phải
      float dirMove = atan2f(v[1], v[0]) / D2R; float want = headingDeg + 90;
      r.dirErr = fmaxf(r.dirErr, fabsf(fmodf(dirMove - want + 540.0f, 360.0f) - 180.0f));
    }
    static float hold65[2];
    if (t > 64.998f && t < 65.0005f) { hold65[0] = p[0]; hold65[1] = p[1]; }
    if (t > 65 && t < 72) r.glitchDev = fmaxf(r.glitchDev, len2(p[0] - hold65[0], p[1] - hold65[1]));
  }
  r.rmsHold = sqrtf(errSq / nErr); r.stopOver = maxOver;
  if (verbose) printf("glitches=%u\n", est.glitches);
  return r;
}

int main(int argc, char** argv) {
  if (getenv("WALK")) WALK = atof(getenv("WALK"));
  if (argc > 1) {   // quét tham số: velP velI posP accel wPos wVel wBias
    CtrlConfig cc; EstConfig ec;
    cc.velP = atof(argv[1]); cc.velI = atof(argv[2]); cc.posP = atof(argv[3]); cc.accel = atof(argv[4]);
    ec.wPos = atof(argv[5]); ec.wVel = atof(argv[6]); ec.wBias = atof(argv[7]);
    float worst[7] = {0};
    for (float h : {0.f, 120.f, 250.f}) { Res r = run(h, cc, ec);
      float v[7] = {r.rmsHold, r.maxGust, r.stopOver, r.stopTime, r.dirErr, r.glitchDev, r.maxBank};
      for (int k = 0; k < 7; k++) worst[k] = fmaxf(worst[k], v[k]); }
    printf("%s %s %s %s %s %s %s | hold %.2f gust %.2f over %.2f stop %.2f dir %.1f glitch %.2f\n", argv[1], argv[2], argv[3], argv[4], argv[5], argv[6], argv[7],
           worst[0], worst[1], worst[2], worst[3], worst[4], worst[5]);
    return 0;
  }
  CtrlConfig cc; EstConfig ec;
  printf("%-8s | %-12s | %-14s | %-11s | %-10s | %-12s | %-12s | %s\n", "Mũi", "Giữ (RMS)", "Gió 5,4 m/s", "Vượt khi dừng", "Dừng sau", "Sai hướng", "GPS nhảy 30m", "Nghiêng max");
  for (float h : {0.f, 120.f, 250.f}) {
    Res r = run(h, cc, ec);
    printf("%5.0f°   | %8.2f m   | lệch %6.2f m  | %8.2f m  | %6.2f s  | %8.1f°   | lệch %5.2f m | %5.1f°\n",
           h, r.rmsHold, r.maxGust, r.stopOver, r.stopTime, r.dirErr, r.glitchDev, r.maxBank);
  }
  return 0;
}
