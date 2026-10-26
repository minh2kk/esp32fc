// Mô phỏng dẫn đường tự động (src/mission.h + navctl.h): mission 5 điểm, orbit, follow-me người đi bộ, cruise.
//   g++ -O2 -std=c++17 -I../src sim_mission.cpp -o sim_mission && ./sim_mission
// Máy: góc nghiêng bám lệnh với trễ 0,1 s, gia tốc = g·tan(góc), cản khí 0,35·(gió − v), gió 3 m/s; độ cao bậc 1.
#include "navctl.h"
#include "mission.h"
#include <cstdio>
#include <cmath>
#include <vector>

struct Quad {
  float p[2] = {0, 0}, v[2] = {0, 0}, roll = 0, pitch = 0, yaw = 0, alt = 2;
  void step(float rc, float pc, float yawRate, float climb, float dt) {
    roll += (rc - roll) * dt / 0.1f; pitch += (pc - pitch) * dt / 0.1f;
    yaw += yawRate * dt;
    float h = yaw * 0.01745f, ch = cosf(h), sh = sinf(h);
    float aF = -9.81f * tanf(pitch * 0.01745f), aR = 9.81f * tanf(roll * 0.01745f);
    float aN = aF * ch - aR * sh + 0.35f * (3.0f - v[0]), aE = aF * sh + aR * ch + 0.35f * (0 - v[1]);
    v[0] += aN * dt; v[1] += aE * dt; p[0] += v[0] * dt; p[1] += v[1] * dt;
    alt += climb * dt;
  }
};
static float yawCtl(float want, float yaw) { return clampf(2.5f * Mis::wrap180(want - yaw), -90, 90); }

int main() {
  const float dt = 0.002f;
  Nav::CtrlConfig cc; Nav::Controller nc;
  // ---- Mission: 5 điểm (N, E, cao, chờ) ----
  {
    Quad q; nc.engage(cc, q.p, q.v);
    Mis::Plan plan; float pts[5][4] = {{0, 30, 10, 2}, {40, 30, 15, 0}, {40, -20, 15, 3}, {0, -20, 8, 0}, {0, 0, 5, 0}};
    plan.n = 5; for (int i = 0; i < 5; i++) { plan.wp[i].lat = pts[i][0]; plan.wp[i].lon = pts[i][1]; plan.wp[i].alt = pts[i][2]; plan.wp[i].holdS = pts[i][3]; }
    plan.wp[4].act = 1;
    Mis::Runner r; r.start();
    float t = 0, maxCross = 0; int last = -1; float tReach[5];
    for (; t < 200 && r.state != 3; t += dt) {
      float wpNE[2] = {(float)plan.wp[r.idx < plan.n ? r.idx : 0].lat, (float)plan.wp[r.idx < plan.n ? r.idx : 0].lon};
      Mis::Cmd c = r.update(plan, wpNE, q.p, q.alt, 2.0f, 5.0f, dt);
      if (r.idx != last) { if (last >= 0) tReach[last] = t; last = r.idx; }
      nc.setTarget(c.tgt[0], c.tgt[1]); cc.maxSpeed = c.speed;
      float rd, pd; nc.update(cc, q.p, q.v, 0, 0, q.yaw, dt, rd, pd);
      float climb = c.land ? -0.6f : c.altValid ? clampf(0.8f * (c.alt - q.alt), -1.5f, 2.0f) : 0;
      if (c.land && q.alt <= 0) { r.state = 3; break; }
      q.step(rd, pd, c.yawValid ? yawCtl(c.yaw, q.yaw) : 0, climb, dt);
    }
    printf("Mission 5 điểm (gió 3 m/s): ");
    for (int i = 0; i < 4; i++) printf("WP%d t=%.0fs  ", i + 1, tReach[i]);
    printf("| hạ cánh tại WP5 cách điểm %.2f m, tổng %.0f s\n", hypotf(q.p[0], q.p[1]), t);
  }
  // ---- Orbit bán kính 8 m, 3 m/s ----
  {
    Quad q; q.alt = 10; nc.engage(cc, q.p, q.v);
    Mis::Orbit o; o.start(q.p, q.yaw, 8, 3);
    double e2 = 0; int n = 0; float yawErr = 0;
    for (float t = 0; t < 60; t += dt) {
      Mis::Cmd c = o.update(0, 0, 6, dt);
      nc.setMovingTarget(c.tgt[0], c.tgt[1], c.tgtVel[0], c.tgtVel[1]); cc.maxSpeed = c.speed;
      float rd, pd; nc.update(cc, q.p, q.v, 0, 0, q.yaw, dt, rd, pd);
      q.step(rd, pd, yawCtl(c.yaw, q.yaw), 0, dt);
      if (t > 15) { float rr = hypotf(q.p[0] - o.c[0], q.p[1] - o.c[1]) - 8; e2 += rr * rr; n++; yawErr = fmaxf(yawErr, fabsf(Mis::wrap180(c.yaw - q.yaw))); }
    }
    printf("Orbit R 8 m, 3 m/s (gió 3 m/s): sai số bán kính RMS %.2f m, mũi lệch tâm tối đa %.0f°\n", sqrt(e2 / n), yawErr);
  }
  // ---- Follow-me: người đi 1,5 m/s, rẽ, dừng, chạy 3 m/s ----
  {
    Quad q; q.alt = 5; q.p[0] = -6; nc.engage(cc, q.p, q.v); Mis::Follow f;
    float per[2] = {0, 0}, pv[2] = {0, 0}; double e2 = 0; int n = 0; float emax = 0;
    for (float t = 0; t < 90; t += dt) {
      float sp = t < 30 ? 1.5f : t < 40 ? 0 : t < 60 ? 3.0f : 1.5f, hd = t < 20 ? 0 : t < 50 ? 90 : 200;
      pv[0] = sp * cosf(hd * 0.01745f); pv[1] = sp * sinf(hd * 0.01745f); per[0] += pv[0] * dt; per[1] += pv[1] * dt;
      // GPS điện thoại 1 Hz, nhiễu 2 m — FC chỉ biết điểm cập nhật mỗi giây (giữ + ngoại suy theo vận tốc)
      static float rp[2], rv[2], last = -1;
      if (t - last >= 1.0f) { last = t; rp[0] = per[0] + 1.5f * sinf(t * 7); rp[1] = per[1] + 1.5f * cosf(t * 5); rv[0] = pv[0]; rv[1] = pv[1]; }
      float ep[2] = {rp[0] + rv[0] * (t - last), rp[1] + rv[1] * (t - last)};
      Mis::Cmd c = f.update(q.p, ep, rv, 6, 5, 6);
      nc.setMovingTarget(c.tgt[0], c.tgt[1], c.tgtVel[0], c.tgtVel[1]); cc.maxSpeed = c.speed;
      float rd, pd; nc.update(cc, q.p, q.v, 0, 0, q.yaw, dt, rd, pd);
      q.step(rd, pd, yawCtl(c.yaw, q.yaw), 0, dt);
      if (t > 10) { float d = hypotf(q.p[0] - per[0], q.p[1] - per[1]) - 6; e2 += d * d; n++; emax = fmaxf(emax, fabsf(d)); }
    }
    printf("Follow-me (người đi 1,5 m/s, rẽ, dừng, chạy 3 m/s; GPS điện thoại 1 Hz nhiễu ±1,5 m): khoảng cách lệch RMS %.2f m, xa nhất %.2f m (đặt 6 m)\n", sqrt(e2 / n), emax);
  }
  // ---- Cruise 6 m/s hướng 45°, gió ngang ----
  {
    Quad q; q.alt = 10; q.yaw = 45; nc.engage(cc, q.p, q.v); Mis::Cruise cr; cr.start(q.p);
    double e2 = 0; int n = 0; float vavg = 0;
    for (float t = 0; t < 40; t += dt) {
      Mis::Cmd c = cr.update(q.p, q.yaw, t < 1 ? 0.6f : 0, 0, 10, dt);
      nc.setMovingTarget(c.tgt[0], c.tgt[1], c.tgtVel[0], c.tgtVel[1]); cc.maxSpeed = c.speed;
      float rd, pd; nc.update(cc, q.p, q.v, 0, 0, q.yaw, dt, rd, pd);
      q.step(rd, pd, 0, 0, dt);
      if (t > 10) { float cross = -q.p[0] * sinf(0.785f) + q.p[1] * cosf(0.785f); e2 += cross * cross; vavg += q.v[0] * 0.707f + q.v[1] * 0.707f; n++; }
    }
    printf("Cruise (đẩy cần 1 s rồi thả, hướng 45°, gió 3 m/s): giữ tốc độ %.2f m/s (đặt 6), lệch khỏi đường thẳng RMS %.2f m\n", vavg / n, sqrt(e2 / n));
  }
  // ---- Headless ----
  { float f = 1, r = 0; Mis::headless(f, r, 90, 0); printf("Headless: mũi quay 90° phải, đẩy cần tiến -> thân nhận tiến %.2f, phải %.2f (tức là đi sang TRÁI thân = hướng lúc ARM)\n", f, r); }
}
