// Mô phỏng giữ độ cao bằng ToF (MTF-01P) + baro + accel:
//  treo 1,2 m, bay qua cái bàn cao 0,7 m (bậc địa hình), leo lên 6 m (vượt tầm -> chuyển sang baro) rồi hạ lại,
//  ToF có nhiễu 1,5 cm + 2% mẫu lỗi (0 / phản xạ xa / bụi). So sánh với chỉ dùng baro.
//   g++ -O2 -std=c++17 -I../src sim_rf.cpp -o sim_rf && ./sim_rf
#include "altctl.h"
#include "rangeflow.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>

static unsigned rs = 9;
static float REF = 0;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }
static float randn() { float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct Res { float bobLow, rmsLow, tableJump, switchUp, switchDn, highRms; int steps, spikes; };

Res run(bool useRf, bool stepComp) {
  rs = 9;
  const float dt = 0.002f, g = 9.80665f;
  float z = 0, vz = 0, thrLag = 0, turb = 0, washP = 0, bmp = 0, aPrev = 0, accL1 = 0, accL2 = 0;
  Alt::Estimator est; Alt::EstConfig ec; ec.baroIir = 4; ec.baroDt = 0.02f; ec.w = 0.5f;
  RF::RfEst rf; RF::RfConfig rc; struct { bool surface = false; } src;
  Alt::Hold hold; Alt::HoldConfig hc; hc.accP = 0.04f;
  float hover = 0.45f; bool engaged = false; int bd = 0, rd = 0;
  double sLow = 0, sB = 0; int nLow = 0; float hp = -1e9f, hpl = 0;
  float zBeforeTable = 0, tableJump = 0, zAtSw = 0, swUp = 0, swDn = 0; double hiSq = 0; int nHi = 0;
  float swUpT = -1, swDnT = -1;
  for (int i = 0; i < (int)(110 / dt); i++) {
    float t = i * dt;
    float terrain = (t > 30 && t < 36) ? 0.7f : 0.0f;     // bàn cao 0,7 m
    // ---- cảm biến ----
    turb += (-turb * 3 + 3.0f * randn() / sqrtf(dt)) * dt;
    float accRaw = aPrev + 0.15f + 0.9f * randn();
    float wc = 6.2831853f * 20 * 1.5538f, kk = dt * wc / (1 + dt * wc);
    accL1 += (accRaw - accL1) * kk; accL2 += (accL1 - accL2) * kk;
    washP += (-washP * 2 + 0.3f * 2.5f * randn() / sqrtf(dt)) * dt;
    if (++bd >= 10) { bd = 0; bmp += (z + washP + 0.03f * randn() - bmp) / 4; est.baro(ec, bmp, 1, false); }
    est.predict(ec, accL2, dt);
    rf.predict(accL2, dt);
    if (++rd >= 5) {                                         // ToF 100 Hz
      rd = 0;
      float agl = z - terrain;
      float m = agl + 0.015f * randn();
      float r = rnd();
      bool ok = agl > 0.03f && agl < 8.0f;
      if (r < 0.007f) m = 0, ok = false;                     // mất phản xạ
      else if (r < 0.014f) m = agl + 2.5f + rnd();           // phản xạ xa
      else if (r < 0.02f) m = agl - 0.4f * rnd();            // bụi / cỏ
      if (ok && m > 0.02f && m < 6.0f) rf.update(rc, m, 0.01f, est.vz, est.bias);
    }
    // ---- chọn nguồn độ cao (giống flight.cpp) ----
    bool rfOk = useRf && rf.healthy(rc);
    bool want = rfOk && rf.alt < (src.surface ? 4.5f : 4.0f);
    if (want != src.surface) {
      float sh = want ? rf.alt - est.alt : est.alt - rf.alt;
      if (hold.active) hold.target += sh;
      src.surface = want;
      if (t > 40) { if (!want) swUpT = t; else swDnT = t; }
    }
    if (src.surface) { float st = rf.takeStep(); if (stepComp && hold.active) hold.target += st; } else rf.takeStep();
    float cAlt = src.surface ? rf.alt : est.alt, cVz = src.surface ? rf.vz : est.vz, cAcc = src.surface ? rf.acc : est.acc;
    // ---- phi công ----
    float stick = 0.5f;
    if (t > 50 && t < 53) stick = 1.0f;                      // leo ~6 m
    if (t > 75 && t < 79) stick = 0.0f;                      // hạ về ~1,5 m
    float thr;
    if (t < 4) thr = t < 1 ? 0 : 0.52f;
    else {
      if (!engaged) { engaged = true; hold.engage(cAlt, thrLag, 0.5f, hover); }
      thr = hold.update(hc, stick, cAlt, cVz, hover, dt, cAcc);
    }
    // ---- vật lý ----
    thrLag += (thr - thrLag) * dt / 0.045f;
    float a = (z <= 0 && thrLag < 0.3f) ? 0 : g * thrLag / 0.45f - g - 0.4f * vz + turb;
    aPrev = a; vz += a * dt; z += vz * dt; if (z < 0) { z = 0; vz = fmaxf(vz, 0); }
    // ---- đo ----
    if (t > 10 && t < 29) { if (hp < -1e8f) hp = z; hp += (z - hp) * dt * 0.628f; hpl += (z - hp - hpl) * dt * 12.57f; sB += hpl * hpl; nLow++;
      float e = z - 1.2f * 0 - zBeforeTable * 0; (void)e; }
    if (t > 10 && t < 29) { static float zm = 0; zm += (z - zm) * 0.001f; sLow += (z - zm) * (z - zm); }
    if (t >= 29 && t < 29.002f) zBeforeTable = z;
    if (t > 30 && t < 40) tableJump = fmaxf(tableJump, fabsf(z - zBeforeTable));
    // bước nhảy ga lúc chuyển nguồn: ga 10 ms sau so với 10 ms trước (so với dao động ga bình thường)
    { static float thrHist[8]; static int th = 0; thrHist[th++ & 7] = thr;
      static float jumpRef = 0; static int nRef = 0;
      float d10 = fabsf(thr - thrHist[(th - 6) & 7]);
      if (t > 10 && t < 29) { jumpRef += d10; nRef++; zAtSw = jumpRef / nRef; }
      if (swUpT > 0 && t >= swUpT + 0.01f && t < swUpT + 0.012f) swUp = d10;
      if (swDnT > 0 && t >= swDnT + 0.01f && t < swDnT + 0.012f) swDn = d10; }
    if (t > 58 && t < 74) { static float zm2 = -1; if (zm2 < 0) zm2 = z; zm2 += (z - zm2) * 0.001f; hiSq += (z - zm2) * (z - zm2); nHi++; }
  }
  REF = zAtSw;
  return { sqrtf((float)(sB / nLow)), sqrtf((float)(sLow / nLow)), tableJump, swUp, swDn, sqrtf((float)(hiSq / nHi)), (int)rf.steps, (int)rf.spikes };
}

int main() {
  Res b = run(false, false), r = run(true, true), n = run(true, false);
  printf("%-38s | nhấp nhô khi treo | lệch khi treo | qua bàn 0,7 m | nhảy ga sang baro | nhảy ga về ToF | ở 6 m (baro)\n", "Phương án");
  auto pr = [](const char* nm, Res x) {
    printf("%-38s | %10.3f m      | %8.3f m    | %8.2f m     | %10.3f        | %9.3f       | %7.2f m\n", nm, x.bobLow, x.rmsLow, x.tableJump, x.switchUp, x.switchDn, x.highRms);
  };
  pr("Chỉ baro (hiện tại)", b);
  pr("ToF + baro, bù bậc địa hình", r);
  pr("ToF, KHÔNG bù bậc (bám mặt đất thuần)", n);
  printf("ToF: phát hiện %d bậc địa hình, bỏ %d chuỗi mẫu lỗi. Ga thay đổi trung bình mỗi 10 ms khi treo: %.3f\n", r.steps, r.spikes, r.rmsLow * 0 + REF);
}
