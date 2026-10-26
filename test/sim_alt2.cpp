// Mô phỏng trục đứng sát thực tế để so sánh các phương án ước lượng + giữ độ cao
//   g++ -O2 -std=c++17 -I../src sim_alt2.cpp -o sim_alt2 && ./sim_alt2
// Mô hình:
//  * Quad: lực đẩy ~ ga (quanh điểm treo), motor trễ 45 ms, lực cản đứng, gió đứng (giật + nhiễu loạn),
//    pin sụt làm lực đẩy giảm 12% trong 120 s.
//  * Accel (ICM45686): gia tốc thật + bias 0,15 m/s² trôi theo nhiệt + rung (đã qua PT2 20 Hz còn ~0,35 m/s² RMS)
//    + đoạn rung mạnh làm lệch trung bình (rectification) 0,3 m/s² trong 8 s.
//  * Baro (BMP280 ~26 Hz, IIR trong chip ×16 hoặc ×4): nhiễu điện tử, nhiễu áp do luồng gió cánh (tăng theo ga,
//    tần số thấp 0,3–3 Hz), trôi 1 cm/s, hiệu ứng mặt đất.
#include "altctl.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <initializer_list>
using namespace Alt;
static float AP = 0.04f, AI = 0.0f, W = 0.5f, VP = 0.12f, VI = 0.06f, ALP = 1.2f;   // = mặc định firmware

static unsigned rs = 1;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }
static float randn() { float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

// ---------------- phiên bản cũ (để so sánh) ----------------
struct LegacyEst {
  float alt = 0, vz = 0, bias = 0; bool init = false;
  void update(float accUp, float baroAlt, float dt, float w) {
    if (!init) { alt = baroAlt; init = true; return; }
    float a = accUp - bias;
    alt += vz * dt + 0.5f * a * dt * dt; vz += a * dt;
    float err = baroAlt - alt;
    alt += 3 * w * err * dt; vz += 3 * w * w * err * dt; bias -= w * w * w * err * dt;
    bias = clampf(bias, -2, 2);
  }
};
struct LegacyHold {
  float target = 0, velI = 0;
  float update(float alt, float vz, float hover, float dt) {
    float velSp = clampf(1.2f * (target - alt), -2, 2), ve = velSp - vz;
    velI = clampf(velI + 0.06f * ve * dt, -0.3f, 0.3f);
    return clampf(hover + 0.12f * ve + velI, 0.05f, 1.0f);
  }
};

struct Res { float rms, p2p, bob, dip, climbOver, estErr, rect; };

// variant: 0 = cũ (IIR16 + PT1 4 Hz, w=1, vòng vận tốc), 1 = ước lượng mới + điều khiển cũ, 2 = mới hoàn toàn
Res run(int variant, int baroIir, bool verbose = false) {
  rs = 12345;
  const float dt = 0.002f, g = 9.80665f;
  float z = 3.0f, vzT = 0, thrLag = 0.45f, gustV = 0, turb = 0, washP = 0, baroDrift = 0;
  float hoverTrue = 0.45f;
  // cảm biến
  float bmpIir = z, baroOut = z; BaroFilter bfLegacy; int baroDiv = 0;
  float biasT = 0.15f;
  float accLp1 = 0, accLp2 = 0;     // PT2 20 Hz trên core 1
  LegacyEst le; LegacyHold lh;
  Estimator est; Hold hold; HoldConfig hc; hc.idle = 0.05f; hc.tmax = 1.0f; hc.accP = AP; hc.accI = AI; hc.velP = VP; hc.velI = VI; hc.altP = ALP;
  float hover = getenv("HERR") ? 0.38f : 0.45f;   // ga treo đã học (đúng lúc đầu, sau đó pin sụt)
  double errSq = 0, estSq = 0; int n = 0; float zMin = 1e9, zMax = -1e9, dip = 0, climbOver = 0, zClimbEnd = 0;
  float hpz = 0, hpzLp = 0; double bobSq = 0;
  float target = z; bool engaged = false; float rectMax = 0;
  float aPrev = 0;
  for (int i = 0; i < (int)(150 / dt); i++) {
    float t = i * dt, tt = t - 30;   // 30 s đầu: khởi động, bộ ước lượng học bias (như khi FC nằm trên đất rồi cất cánh)
    // ---- môi trường ----
    gustV += (-gustV * 0.5f + 0.6f * randn() / sqrtf(dt)) * dt;          // gió đứng ngẫu nhiên (m/s)
    float gustStep = (tt > 40 && tt < 41.5f) ? -2.5f : 0;                  // luồng gió giật xuống 1,5 s
    turb += (-turb * 3.0f + 4.0f * randn() / sqrtf(dt)) * dt;            // nhiễu loạn lực (m/s²)
    hoverTrue = 0.45f * (1 + 0.12f * fmaxf(0, tt) / 120);                           // pin sụt
    // ---- phi công ----
    float climbCmd = (tt > 70 && tt < 74) ? 1.5f : 0;
    // ---- cảm biến: accel ----
    biasT = 0.15f + 0.08f * sinf(t * 0.05f);
    float rect = (tt > 85 && tt < 93) ? 0.3f : 0;
    float vib = ((getenv("VIB2") ? 0.7f : 0.35f) + (tt > 85 && tt < 93 && !getenv("NOVIB") ? 0.6f : 0)) * randn();
    float accMeasRaw = aPrev + biasT + rect + vib * 2.5f;
    float wc = 6.2831853f * 20 * 1.5538f, k = dt * wc / (1 + dt * wc);
    accLp1 += (accMeasRaw - accLp1) * k; accLp2 += (accLp1 - accLp2) * k;
    float accUp = accLp2;
    // ---- cảm biến: baro ~26 Hz ----
    washP += (-washP * 2.0f + (0.15f + 0.4f * fmaxf(0, thrLag - 0.3f)) * 2.5f * randn() / sqrtf(dt)) * dt;
    baroDrift += 0.01f * dt;
    bool baroNew = false;
    if (++baroDiv >= 19) {   // 38 ms
      baroDiv = 0; baroNew = true;
      float ge = z < 0.6f ? -0.3f * (0.6f - z) / 0.6f : 0;                // hiệu ứng mặt đất
      float raw = z + baroDrift + washP + ge + 0.08f * randn();
      bmpIir += (raw - bmpIir) / baroIir;
      baroOut = bmpIir;
    }
    // ---- ước lượng ----
    float estAlt, estVz, estAcc;
    if (variant == 0) {
      static float bl = 0;
      if (baroNew) bl = bfLegacy.apply(baroOut, 0.038f, 4.0f);
      if (i == 0) bl = baroOut;
      le.update(accUp, bl, dt, 1.0f);
      estAlt = le.alt; estVz = le.vz; estAcc = accUp - le.bias;
    } else {
      EstConfig ec; ec.baroIir = (float)baroIir; ec.baroDt = 0.038f; ec.w = W; if (getenv("GATE")) ec.gate = atof(getenv("GATE"));
      if (baroNew) est.baro(ec, baroOut, (tt > 85 && tt < 93 && !getenv("NOVS")) ? 2.0f : 1.0f);   // FC tự tăng độ tin baro khi đo thấy rung lớn
      est.predict(ec, accUp, dt);
      { static float vzHist[64]; static int vh = 0; vzHist[vh++ & 63] = vzT;   // GPS Doppler 10 Hz, trễ 100 ms
        if (getenv("GPSVZ") && i % 50 == 0) est.gpsVz(vzHist[(vh - 50) & 63] + 0.08f * randn(), 0.1f, atof(getenv("GPSVZ")), getenv("GDEL") ? 0.1f : 0.0f); }
      estAlt = est.alt; estVz = est.vz; estAcc = est.acc;
    }
    // ---- điều khiển ----
    float thr;
    if (t > 2 && !engaged) { engaged = true; target = estAlt; lh.target = estAlt; hold.engage(estAlt, 0.45f, 0.5f, hover); }
    if (!engaged) thr = 0.45f;
    else if (variant <= 1) { lh.target += climbCmd * dt; thr = lh.update(estAlt, estVz, hover, dt); }
    else thr = hold.updateRate(hc, climbCmd, estAlt, estVz, hover, dt, estAcc);
    // ---- vật lý ----
    thrLag += (thr - thrLag) * (dt / (getenv("MLAG") ? 0.09f : 0.045f));
    float a = (thrLag / hoverTrue) * g - g - 0.4f * (vzT - gustV - gustStep) + turb;
    aPrev = a; vzT += a * dt; z += vzT * dt;
    // ---- đo ----
    if (variant <= 1) target = lh.target; else target = hold.target;
    if (tt > 10 && tt < 70) {
      float e = z + baroDrift - target; errSq += e * e; n++; zMin = fminf(zMin, z + baroDrift); zMax = fmaxf(zMax, z + baroDrift);   // trôi baro chậm (1 cm/s) không tính là lỗi giữ
      hpz += (z - hpz) * dt * 6.2831853f * 0.1f; float hp = z - hpz; hpzLp += (hp - hpzLp) * dt * 6.2831853f * 2.0f; bobSq += hpzLp * hpzLp;
      estSq += (estAlt - (z + baroDrift)) * (estAlt - (z + baroDrift));
    }
    if (tt > 39 && tt < 45) dip = fmaxf(dip, fabsf(z + baroDrift - target));
    if (tt > 84 && tt < 105) rectMax = fmaxf(rectMax, fabsf(z + baroDrift - target));
    if (tt >= 74 && tt < 74.002f) zClimbEnd = z;
    if (tt > 74 && tt < 80) climbOver = fmaxf(climbOver, z - zClimbEnd);
    if (verbose && i % 2500 == 0) printf("  t=%5.1f z=%6.2f est=%6.2f tgt=%6.2f vz=%5.2f/%5.2f thr=%.3f\n", t, z, estAlt, target, vzT, estVz, thr);
  }
  Res r; r.rms = sqrtf(errSq / n); r.p2p = zMax - zMin; r.bob = sqrtf(bobSq / n); r.dip = dip; r.climbOver = climbOver; r.estErr = sqrtf(estSq / n); r.rect = rectMax;
  return r;
}

int main(int argc, char** argv) {
  if (argc > 2) { AP = atof(argv[2]); AI = atof(argv[3]); W = atof(argv[4]); if (argc > 5) { VP = atof(argv[5]); VI = atof(argv[6]); ALP = atof(argv[7]); } }
  const char* name[] = {"Cũ: baro lọc thêm 4 Hz, vòng vận tốc", "Ước lượng mới + điều khiển cũ", "Mới: ước lượng + vòng gia tốc"};
  printf("%-40s %-6s | %-9s | %-9s | %-12s | %-11s | %-10s | %s\n", "Phương án", "IIR", "lệch RMS", "đỉnh-đỉnh", "nhấp nhô 0,1-2Hz", "gió giật", "vọt khi leo", "sai số ước lượng | rung lệch accel");
  for (int v = 0; v < 3; v++)
    for (int iir : {16, 4}) {
      if (v == 0 && iir == 4) continue;
      Res r = run(v, iir, argc > 1 && atoi(argv[1]) == v * 100 + iir);
      printf("%-40s x%-5d | %6.3f m | %6.2f m  | %9.3f m    | %8.2f m  | %7.2f m  | %.3f m        | %.2f m\n", name[v], iir, r.rms, r.p2p, r.bob, r.dip, r.climbOver, r.estErr, r.rect);
    }
}
