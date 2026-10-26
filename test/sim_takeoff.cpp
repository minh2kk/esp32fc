// Mô phỏng tự cất cánh / tự hạ cánh (công tắc AUTO) với chuỗi xử lý giống flight.cpp:
//  accel 500 Hz + baro BMP388 50 Hz (+ hiệu ứng mặt đất) + laser MTF-01P 100 Hz -> ước lượng -> chọn nguồn ->
//  AutoFly::Pilot -> Alt::Hold -> lực đẩy (trễ motor) -> vật lý có càng đáp đàn hồi (nảy được).
//   g++ -O2 -std=c++17 -I../src sim_takeoff.cpp -o sim_takeoff && ./sim_takeoff
#include "altctl.h"
#include "rangeflow.h"
#include "autofly.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>

static unsigned rs = 5;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }
static float randn() { float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct Res { float liftT, reachT, over, bob, touchV, bounce, disarmT, maxTilt; bool disarmed; float gndThrMax; int msgs; };

Res run(bool useRf, float hoverTrue, float hoverEst, bool verbose) {
  rs = 5;
  const float dt = 0.002f, g = 9.80665f, MOUNT = 0.06f;
  float z = 0, vz = 0, thrLag = 0, turb = 0, aPrev = 0, accL1 = 0, accL2 = 0, bmp = 0, washP = 0;
  Alt::Estimator est; Alt::EstConfig ec; ec.baroIir = 4; ec.baroDt = 0.02f; ec.w = 0.5f;
  RF::RfEst rf; RF::RfConfig rc;
  Alt::Hold hold; Alt::HoldConfig hc; hc.accP = 0.04f; hc.climbAcc = 2.0f;
  AutoFly::Pilot af; AutoFly::Config cfg;
  hc.descMax = fmaxf(1.2f, cfg.landSpd);
  bool surface = false, armed = false, sw = false, swPrev = false;
  float lastThr = 0, stick = 0;
  int bd = 0, rd = 0;
  Res r{-1, -1, 0, 0, 0, 0, -1, 0, false, 0, 0};
  double bobSq = 0; int bobN = 0; float bobM = -1;
  bool contactSeen = false; float tContact = -1;
  for (int i = 0; i < (int)(40 / dt); i++) {
    float t = i * dt;
    // ---- phi công ----
    if (t >= 1.0f && !armed && t < 1.01f) armed = true;
    sw = t >= 2.0f && t < 20.0f;
    stick = t < 8.0f ? 0.0f : 0.5f + 0.01f * sinf(t);     // gạt cần ga về giữa sau khi đã treo
    // hiệu ứng mặt đất: giống flight.cpp (sát đất lúc chưa nhấc / 4 s đầu sau khi nhấc / đang hạ tự động)
    static float tLift = -1; if (i == 0) tLift = -1;
    if (tLift < 0 && af.state >= AutoFly::AF_CLIMB) tLift = t;
    bool gndEff = !surface && armed && est.alt < 1.0f && (tLift < 0 || t - tLift < 4.0f || (hold.active && hold.velSp < -0.1f));
    // ---- cảm biến ----
    turb += (-turb * 3 + 1.5f * randn() / sqrtf(dt)) * dt;
    float accRaw = aPrev + 0.15f + 0.9f * randn() + (thrLag > 0.1f ? 3.0f * sinf(6.2831853f * 170 * t) : 0);
    float wc = 6.2831853f * 20 * 1.5538f, kk = dt * wc / (1 + dt * wc);
    accL1 += (accRaw - accL1) * kk; accL2 += (accL1 - accL2) * kk;
    washP += (-washP * 2 + 0.15f * 2.5f * randn() / sqrtf(dt)) * dt;
    float ge = (z < 0.6f && thrLag > 0.15f) ? -0.25f * (1 - z / 0.6f) * thrLag / hoverTrue : 0;   // hiệu ứng mặt đất: baro báo thấp
    if (++bd >= 10) { bd = 0; bmp += (z + washP * (thrLag > 0.15f ? 1 : 0.2f) + ge + 0.02f * randn() - bmp) / 4; est.baro(ec, bmp, 1, gndEff); }
    est.predict(ec, accL2, dt);
    if (!armed || (af.state == AutoFly::AF_SPOOL && af.thr < 0.6f * hoverEst)) est.zupt(dt);   // đứng yên trên đất
    rf.predict(accL2, dt);
    if (useRf && ++rd >= 5) {
      rd = 0;
      float m = z + MOUNT + 0.012f * randn();
      if (rnd() < 0.01f) m += 2.0f;                         // mẫu lỗi
      if (m > 0.02f && m < 6) rf.update(rc, m, 0.01f, est.vz, est.bias);
    }
    // ---- chọn nguồn (giống flight.cpp) ----
    bool rfOk = useRf && rf.healthy(rc);
    bool want = rfOk && rf.alt < (surface ? 4.5f : 4.0f);
    if (want != surface) { float sh = want ? rf.alt - est.alt : est.alt - rf.alt; if (hold.active) hold.target += sh; af.shift(sh); surface = want; }
    if (surface) { float st = rf.takeStep(); if (hold.active) hold.target += st; af.shift(st); } else rf.takeStep();
    float cAlt = surface ? rf.alt : est.alt, cVz = surface ? rf.vz : est.vz, cAcc = surface ? rf.acc : est.acc;
    // ---- AUTO ----
    AutoFly::In in{cAlt, cVz, cAcc, rfOk ? rf.alt : -1.0f, hoverEst, 0.055f, stick, lastThr, 0.0f, dt};
    if (armed && sw && !swPrev && !af.active()) af.startTakeoff(in, cfg);
    if (armed && !sw && swPrev && af.active() && af.state != AutoFly::AF_SPOOL) af.startLand();
    swPrev = sw;
    float thr = 0;
    if (armed) {
      AutoFly::Out o = af.update(in, cfg);
      if (o.msg) { r.msgs++; if (verbose) printf("    t=%5.2f  %s\n", t, o.msg); }
      if (o.engageHold) hold.engage(cAlt, o.thr, 0.5f, hoverEst);
      if (o.disarm) { armed = false; r.disarmed = true; r.disarmT = tContact >= 0 ? t - tContact : t; hold.disengage(); }
      else if (o.direct) { thr = o.thr; hold.disengage(); }
      else if (af.active() && hold.active) {
        if (o.pilotAlt) { hold.neutral = 0.5f; thr = hold.update(hc, stick, cAlt, cVz, hoverEst, dt, cAcc); }
        else { thr = hold.updateRate(hc, o.climb, cAlt, cVz, hoverEst, dt, cAcc); hold.target = fminf(hold.target, o.targetCap); }
      } else thr = 0.055f;
      if (af.state == AutoFly::AF_HOLD && o.pilotAlt == false && hold.active) {}
    }
    lastThr = thr;
    // ---- vật lý ----
    thrLag += ((armed ? thr : 0) - thrLag) * dt / 0.04f;
    float a = g * thrLag / hoverTrue - g - 0.3f * vz + (z > 0.02f ? turb : 0);
    if (z <= 0) { float fN = -2000.0f * z - 40.0f * vz; if (fN > 0) a += fN; }   // càng đáp đàn hồi
    aPrev = a; vz += a * dt; z += vz * dt;
    if (z < -0.05f) { z = -0.05f; vz = 0; }
    // ---- đo ----
    if (r.liftT < 0 && z > 0.02f && t > 2) r.liftT = t - 2;
    if (r.reachT < 0 && z + MOUNT * 0 >= cfg.toAlt * 0.95f && t < 20) r.reachT = t - 2;
    if (t > 2 && t < 20) r.over = fmaxf(r.over, z - cfg.toAlt);
    if (t > 10 && t < 20) { if (bobM < 0) bobM = z; bobM += (z - bobM) * 0.002f; bobSq += (z - bobM) * (z - bobM); bobN++; }
    if (t > 20 && !contactSeen && z <= 0.0f) { contactSeen = true; tContact = t; r.touchV = -vz; }
    if (contactSeen) { r.bounce = fmaxf(r.bounce, z); if (armed) r.gndThrMax = fmaxf(r.gndThrMax, thr); }
  }
  r.bob = sqrtf((float)(bobSq / (bobN ? bobN : 1)));
  return r;
}

int main() {
  struct Case { const char* name; bool rf; float ht, he; } cases[] = {
    {"Laser + baro, ga treo đúng",         true, 0.45f, 0.45f},
    {"Laser + baro, ALT_HOVER thấp 0,35",  true, 0.45f, 0.35f},
    {"Laser + baro, ALT_HOVER cao 0,55",   true, 0.45f, 0.55f},
    {"Chỉ baro (chưa lắp laser)",          false, 0.45f, 0.45f},
    {"Chỉ baro, ALT_HOVER thấp 0,35",      false, 0.45f, 0.35f},
  };
  printf("Cất cánh lên %.1f m, treo, gạt cần về giữa, rồi tự hạ (t = 20 s):\n", AutoFly::Config().toAlt);
  printf("%-36s | nhấc  | đạt 95%% | vọt lố | nhấp nhô | chạm đất | nảy    | tắt máy sau\n", "Trường hợp");
  for (auto& c : cases) {
    Res r = run(c.rf, c.ht, c.he, getenv("V") != nullptr);
    printf("%-36s | %4.2fs | %5.2fs  | %4.0f cm | %5.1f cm | %4.2f m/s | %4.1f cm | %s %.2fs\n", c.name, r.liftT, r.reachT, r.over * 100, r.bob * 100,
           r.touchV, r.bounce * 100, r.disarmed ? "" : "KHÔNG DISARM", r.disarmT);
  }
}
