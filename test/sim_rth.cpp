// Mô phỏng RTH: g++ -O2 -std=c++17 -I../src sim_rth.cpp -o sim_rth && ./sim_rth
// Máy ở xa home, mất sóng -> RTH: leo, quay mũi, bay về (có gió), chờ, hạ cánh.
// Thêm kịch bản la bàn lệch 90° / 180° để kiểm tra chống bay mất.
#include <array>
#include <utility>
#include "navctl.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <deque>
using namespace Nav;

static float randn() { float u = (rand() + 1.0f) / (RAND_MAX + 2.0f), v = (rand() + 1.0f) / (RAND_MAX + 2.0f); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }
static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

struct Res { bool landed, aborted; float tLand, landErr, maxAlt, maxBank, maxDist; };

Res run(float startN, float startE, float startAlt, float magErrDeg, float windN, float windE, bool verbose) {
  srand(5);
  const float dt = 0.002f, D2R = 0.0174533f;
  Estimator est; Controller ctl; Rth rth; RthConfig rc; CtrlConfig cc; EstConfig ec;
  cc.maxSpeed = rc.speed;
  float p[2] = {startN, startE}, v[2] = {0, 0}, roll = 0, pitch = 0, hdg = 200, alt = startAlt, vz = 0;
  float home[2] = {0, 0};
  std::deque<std::pair<float, std::array<float, 4>>> gq;
  float lastGps = 0, walk[2] = {0, 0};
  Res r{false, false, -1, 0, 0, 0, 0};
  bool started = false;
  for (int i = 0; i < (int)(300 / dt); i++) {
    float t = i * dt;
    // ---- vật lý ----
    float h = hdg * D2R, ch = cosf(h), sh = sinf(h);
    float aF = -G * tanf(pitch * D2R), aR = G * tanf(roll * D2R) / cosf(pitch * D2R);
    float a[2] = { aF * ch - aR * sh, aF * sh + aR * ch };
    a[0] += 0.35f * (windN - v[0]); a[1] += 0.35f * (windE - v[1]);
    for (int k = 0; k < 2; k++) { v[k] += a[k] * dt; p[k] += v[k] * dt; }
    // ---- cảm biến (la bàn lệch magErr: máy tưởng hướng = thật - magErr, gia tốc đất cũng bị xoay sai) ----
    float hb = (hdg - magErrDeg) * D2R, eh = -magErrDeg * D2R;
    float am[2] = { a[0] * cosf(eh) - a[1] * sinf(eh), a[0] * sinf(eh) + a[1] * cosf(eh) };
    (void)hb;
    est.predict(am[0] + 0.5f * randn(), am[1] + 0.5f * randn(), dt);
    if (i % 5 == 0) gq.push_back({t, {p[0], p[1], v[0], v[1]}});
    if (t - lastGps >= 0.1f) {
      lastGps = t;
      while (gq.size() > 1 && gq[1].first <= t - 0.1f) gq.pop_front();
      auto g = gq.front().second;
      for (int k = 0; k < 2; k++) walk[k] = 0.98f * walk[k] + 0.06f * randn();
      est.correct(ec, g[0] + 3 * walk[0] + 0.15f * randn(), g[1] + 3 * walk[1] + 0.15f * randn(), g[2] + 0.08f * randn(), g[3] + 0.08f * randn(), 0.1f, 1.0f);
    }
    // ---- RTH ----
    float rollC = 0, pitchC = 0, climb = 0, yawRate = 0;
    if (t > 2 && !started && est.valid) { started = true; ctl.engage(cc, est.pos, est.vel); rth.start(rc, est.pos, alt, home); }
    if (started && rth.active()) {
      Rth::Out o;
      rth.update(rc, est.pos, est.vel, alt, home, dt, o);
      if (o.goHome) ctl.setTarget(home[0], home[1]);
      ctl.update(cc, est.pos, est.vel, 0, 0, hdg - magErrDeg, dt, rollC, pitchC);
      climb = o.climb;
      if (o.yawValid) yawRate = fmaxf(-90.0f, fminf(90.0f, 2.0f * wrap180(o.yawDeg - (hdg - magErrDeg))));
    }
    if (rth.state == RTH_ABORT && !r.aborted) { r.aborted = true; if (verbose) printf("  t=%.1fs HỦY RTH: xa home %.0f m (gần nhất %.0f m)\n", t, rth.dist, rth.minDist); }
    if (rth.state == RTH_ABORT) climb = -rc.landSpeed;      // hạ tại chỗ, tự cân bằng
    roll += (rollC - roll) * dt / 0.12f; pitch += (pitchC - pitch) * dt / 0.12f;
    hdg += yawRate * dt; if (hdg < 0) hdg += 360; if (hdg >= 360) hdg -= 360;
    vz += (climb - vz) * dt / 0.4f; alt += vz * dt;
    r.maxBank = fmaxf(r.maxBank, fmaxf(fabsf(rollC), fabsf(pitchC)));
    r.maxAlt = fmaxf(r.maxAlt, alt);
    r.maxDist = fmaxf(r.maxDist, len2(p[0], p[1]));
    if (alt <= 0 && started) { r.landed = true; r.tLand = t - 2; r.landErr = len2(p[0], p[1]); break; }
    if (verbose && i % (int)(5 / dt) == 0)
      printf("  t=%5.1fs trạng thái %d | cách home %6.1f m | cao %5.1f m | tốc độ %4.1f m/s | mũi %3.0f° (hướng home %3.0f°)\n",
             t, rth.state, len2(p[0], p[1]), alt, len2(v[0], v[1]), hdg, rth.bearing);
  }
  return r;
}

int main() {
  printf("1) Mất sóng cách home 134 m, cao 5 m, gió 4 m/s:\n");
  Res r = run(120, -60, 5, 0, 3, -2.5f, true);
  printf("   => hạ cánh %s sau %.0f s, cách home %.2f m, cao nhất %.1f m, nghiêng max %.1f°\n\n", r.landed ? "OK" : "KHÔNG", r.tLand, r.landErr, r.maxAlt, r.maxBank);
  printf("2) Bắt đầu gần home (3 m): hạ luôn\n");
  r = run(2, 2, 6, 0, 0, 0, false);
  printf("   => hạ cánh sau %.0f s, cách home %.2f m, cao nhất %.1f m\n\n", r.tLand, r.landErr, r.maxAlt);
  for (float err : {30.f, 90.f, 180.f}) {
    printf("3) La bàn lệch %.0f°:\n", err);
    r = run(120, -60, 5, err, 0, 0, false);
    printf("   => %s; xa home nhất %.0f m; %s cách home %.0f m\n\n", r.aborted ? "PHÁT HIỆN bay mất, hủy RTH, hạ tại chỗ" : "không hủy",
           r.maxDist, r.landed ? "hạ cánh" : "chưa hạ", r.landErr);
  }
}
