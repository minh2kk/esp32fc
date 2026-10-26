// Mô phỏng: failsafe hạ có kiểm soát + phát hiện chạm đất + AltHold khi rung mạnh
//   g++ -O2 -std=c++17 -Isrc test/sim_land.cpp -o simland && ./simland
#include "altctl.h"
#include "filters.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
using namespace Alt;

static float randn() { float u = (rand() + 1.0f) / (RAND_MAX + 2.0f), v = (rand() + 1.0f) / (RAND_MAX + 2.0f); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct World {
  float z = 10, vz = 0, thrLag = 0.45f, hoverTrue = 0.45f;
  bool onGround = false;
  float step(float thr, float dt) {                 // trả về gia tốc thật (m/s²)
    const float g = 9.80665f;
    thrLag += (thr - thrLag) * (dt / 0.05f);
    float a = thrLag / hoverTrue * g - g;
    if (onGround && a <= 0) { vz = 0; return 0; }   // mặt đất đỡ máy
    onGround = false;
    vz += a * dt; z += vz * dt;
    if (z <= 0) { z = 0; vz = 0; onGround = true; }
    return a;
  }
};

// vibAmp: biên độ rung (m/s²) ở 180 Hz trên trục đứng, accelLpf: tần số lọc accel (0 = không lọc)
void runFailsafe(float vibAmp, float accLpfHz, const char* label) {
  srand(3);
  const float dtFast = 1.0f / 3200, dt = 0.002f;    // core 1: 3,2 kHz ; core 0: 500 Hz
  World w; Estimator est; BaroFilter bf; Hold hold; HoldConfig cfg; cfg.accP = 0.04f; Pt2 lp;
  cfg.climbMax = 2.0f; cfg.altMax = 50;
  float hover = 0.44f, baro = w.z, landT = 0, tLanded = -1, tDisarm = -1, maxV = 0, tOnGround = -1;
  float lastThr = 0.45f, a = 0, errSq = 0; int nErr = 0;
  bool armed = true, engaged = false;
  est.reset(w.z);
  for (int i = 0; i < (int)(40 / dt); i++) {
    float t = i * dt;
    // core 1: 6–7 mẫu accel 3,2 kHz -> lọc -> trung bình
    float sum = 0; int n = 0;
    for (int k = 0; k < 6; k++) {
      float tf = t + k * dtFast;
      float raw = a + vibAmp * sinf(6.2831853f * 180 * tf) + 0.3f * randn();
      float f = accLpfHz > 0 ? lp.apply(raw, accLpfHz, dtFast) : raw;
      sum += f; n++;
    }
    float accUp = sum / n + 0.2f;                    // + bias
    EstConfig ec; ec.baroIir = 1; ec.baroDt = 20 * dt; ec.w = 0.5f;
    if (i % 20 == 0) { baro = w.z + 0.05f * randn(); est.baro(ec, baro); (void)bf; }
    est.predict(ec, fmaxf(-20.f, fminf(20.f, accUp)), dt);

    bool fs = t > 5;                                 // mất sóng ở giây thứ 5
    float thr = 0.45f;
    if (armed) {
      if (!fs) {
        if (!engaged) { hold.engage(est.alt, lastThr, 0.5f, hover); engaged = true; }
        thr = hold.update(cfg, 0.5f, est.alt, est.vz, hover, dt, est.acc);
        if (t > 1) { errSq += (w.z - 10) * (w.z - 10); nErr++; }
      } else {
        thr = hold.updateRate(cfg, -0.7f, est.alt, est.vz, hover, dt, est.acc);
      }
      // phát hiện chạm đất (giống firmware)
      bool still = fabsf(est.vz) < 0.3f;
      bool autoDesc = hold.velSp < -0.25f && est.vz > hold.velSp + 0.2f && thr < hover * 0.85f;
      landT = (still && autoDesc) ? landT + dt : 0;
      if (landT > 1.0f) { armed = false; tDisarm = t; }
    } else thr = 0;
    lastThr = thr;
    a = w.step(armed ? thr : 0, dt);
    if (fs && armed) maxV = fmaxf(maxV, -w.vz);
    if (w.onGround && tOnGround < 0) tOnGround = t;
  }
  printf("%-28s | giữ 10 m: sai số RMS %.2f m | hạ tối đa %.2f m/s | chạm đất t=%.1fs | tự DISARM t=%.1fs (sau %.1fs)\n",
         label, sqrtf(errSq / nErr), maxV, tOnGround, tDisarm, tDisarm - tOnGround);
}

int main() {
  runFailsafe(0, 20, "Không rung");
  runFailsafe(40, 20, "Rung 40 m/s², lọc 20 Hz");
  runFailsafe(40, 0, "Rung 40 m/s², KHÔNG lọc");
  return 0;
}
