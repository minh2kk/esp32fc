// Mô phỏng trục đứng: ước lượng độ cao + AltHold + tự học ga treo
//   g++ -O2 -std=c++17 -Isrc test/sim_alt.cpp -o simalt && ./simalt
#include "altctl.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
using namespace Alt;

static float randn() { float u = (rand() + 1.0f) / (RAND_MAX + 2.0f), v = (rand() + 1.0f) / (RAND_MAX + 2.0f); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

void run(bool useGpsVz, float tiltDeg) {
  srand(7);
  const float dt = 0.002f, g = 9.80665f, hoverTrue = 0.45f;
  float z = 2.0f, vzTrue = 0, thrLag = hoverTrue, baroDrift = 0;
  Estimator est; BaroFilter bf; HoverLearner hl; hl.est = 0.40f; Hold hold; HoldConfig cfg; cfg.accP = 0.04f;
  float baroHold = z; int baroDiv = 0, gpsDiv = 0;
  float zAtEngage = 0, maxDevEngage = 0, errSq = 0; int nErr = 0;
  float climbPeak = 0, zStop = 0, overshoot = 0;
  for (int i = 0; i < (int)(30 / dt); i++) {
    float t = i * dt;
    // ---- cảm biến ----
    baroDrift += 0.02f * dt;                                // trôi 2 cm/s do thời tiết/nhiệt
    EstConfig ec; ec.baroIir = 1; ec.baroDt = 12 * dt; ec.w = 0.5f;
    bool bn = false;
    if (++baroDiv >= 12) { baroDiv = 0; bn = true; baroHold = z + baroDrift + 0.25f * randn(); (void)bf; }
    float aTrue = 0;  // tính bên dưới, dùng gia tốc vòng trước
    static float aPrev = 0; aTrue = aPrev;
    float accUp = aTrue + 0.25f + 0.3f * randn();          // bias 0,25 m/s² + nhiễu
    if (bn) est.baro(ec, baroHold);
    est.predict(ec, accUp, dt);
    if (useGpsVz && ++gpsDiv >= 50) { gpsDiv = 0; est.gpsVz(vzTrue + 0.1f * randn(), 50 * dt, 1.5f); }

    // ---- phi công + điều khiển ----
    float stick = 0.45f;                                     // phi công giữ ga treo
    if (t > 15 && t < 18) stick = 0.75f;                     // đẩy ga lên để leo
    bool wantHold = t > 5;
    float thrLevel;
    if (wantHold && !hold.active) { hold.engage(est.alt, stick, stick, hl.est); zAtEngage = z; }
    if (hold.active) thrLevel = hold.update(cfg, stick, est.alt, est.vz, hl.est, dt, est.acc);
    else { thrLevel = stick; hl.update(stick, est.vz, 0, true, true, dt); }
    float thr = tiltCompensate(thrLevel, tiltDeg, 1.0f);

    // ---- vật lý ----
    thrLag += (thr - thrLag) * (dt / 0.05f);
    float a = (thrLag / hoverTrue) * g * cosf(tiltDeg * 0.0174533f) - g;
    aPrev = a;
    vzTrue += a * dt; z += vzTrue * dt;

    // ---- đo ----
    if (t > 5 && t < 7) maxDevEngage = fmaxf(maxDevEngage, fabsf(z - zAtEngage));
    if (t > 8 && t < 15) { errSq += (z - zAtEngage) * (z - zAtEngage); nErr++; }
    if (t > 15 && t < 18) climbPeak = fmaxf(climbPeak, vzTrue);
    if (t >= 18 && t < 18.002f) zStop = z;
    if (t > 18 && t < 25) overshoot = fmaxf(overshoot, z - zStop);
  }
  printf("GPS vz %-3s nghiêng %2.0f° | ga treo học được %.3f (thật 0.450) | lệch khi bật AltHold %.2f m | sai số giữ (RMS) %.2f m | leo tối đa %.2f m/s | vọt sau khi thả cần %.2f m\n",
         useGpsVz ? "bật" : "tắt", tiltDeg, hl.est, maxDevEngage, sqrtf(errSq / nErr), climbPeak, overshoot);
}

int main() {
  run(false, 0);
  run(true, 0);
  run(true, 20);
  return 0;
}
