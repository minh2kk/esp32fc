// Mô phỏng các chi tiết làm AltHold êm hơn: tuyến tính hóa lực đẩy, bù điện áp pin, làm mượt lệnh leo,
// giới hạn tốc độ hạ, học ga treo khi đang AltHold.
//   g++ -O2 -std=c++17 -I../src sim_alt3.cpp -o sim_alt3 && ./sim_alt3
// Quad: lực đẩy ∝ (V/Vdanh)² · T(ga) với T(x) = 0,35x + 0,65x² (cánh thật); pin 3S 12,6 V -> 11,1 V trong 150 s,
// nội trở 0,04 Ω, dòng ~ 45 A x lực đẩy. Hạ nhanh > 1,5 m/s vào luồng xoáy của chính cánh -> nhiễu lực tăng mạnh.
#include "altctl.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
using namespace Alt;

static unsigned rs = 1;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }
static float randn() { float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct Opt { float expo = 0; bool batt = false, shape = false, learn = false; };
struct Res { float rms, bob, overUp, overDn, vzDnMax, thrJerk, lateErr, hoverEnd, tiltDev; };

static int SEED = 0;
Res run(const Opt& o) {
  rs = 777 + SEED * 7919;
  const float dt = 0.002f, g = 9.80665f, PEXPO = 0.65f;
  auto Tp = [&](float x) { x = clampf(x, 0, 1); return (1 - PEXPO) * x + PEXPO * x * x; };
  const float Tn = Tp(0.45f);            // ga 0,45 treo được khi pin 11,6 V
  float z = 0, vzT = 0, thrLag = 0, turb = 0, washP = 0, bmp = 0, accL1 = 0, accL2 = 0, aPrev = 0, vF = 12.6f;
  Estimator est; EstConfig ec; ec.baroIir = 4; ec.baroDt = 0.038f; ec.w = 0.5f;
  Hold hold; HoldConfig hc; hc.accP = 0.04f; hc.expo = o.expo;
  if (!o.shape) { hc.climbAcc = 0; hc.descMax = 2.0f; } else { hc.climbAcc = 2.0f; hc.descMax = 1.2f; }
  float hover = 0.42f;                   // ga treo học từ chuyến trước (hơi thấp)
  bool engaged = false; float thrPrev = 0, jerkLp = 0, jerkMax = 0;
  double eSq = 0, bSq = 0, lSq = 0; int n = 0, nl = 0; float hp = -1e9f, hpl = 0, zMaxUp = -1e9f, zMinDn = 1e9f;
  float tiltDev = 0, zUpEnd = 0, zDnEnd = 0, overUp = 0, overDn = 0, vzDnMax = 0; int baroDiv = 0;
  for (int i = 0; i < (int)(150 / dt); i++) {
    float t = i * dt;
    // ---- pin ----
    float Voc = 12.6f - 1.4f * t / 150, I = 45 * Tp(thrLag), V = Voc - 0.04f * I;
    vF += (V - vF) * dt * 6.2831853f * 0.5f;                       // FC đo, lọc 0,5 Hz
    float comp = o.batt ? clampf(11.7f / vF, 0.85f, 1.3f) : 1.0f;
    // ---- phi công: cất cánh tay rồi bật AltHold; gạt ga leo/hạ hết cỡ ----
    float stick = 0.5f;
    if (t > 30 && t < 34) stick = 1.0f;                            // leo hết ga 4 s
    if (t > 45 && t < 48.5f) stick = 0.0f;                         // hạ hết ga 3,5 s
    if (t > 70 && t < 71.5f) stick = 0.85f;
    // ---- cảm biến ----
    turb += (-turb * 3 + 3.0f * randn() / sqrtf(dt)) * dt;
    float vrs = vzT < -1.5f ? (-vzT - 1.5f) * 6.0f : 0;            // vùng xoáy khi hạ nhanh
    float accRaw = aPrev + 0.15f + 0.9f * randn();
    float wc = 6.2831853f * 20 * 1.5538f, kk = dt * wc / (1 + dt * wc);
    accL1 += (accRaw - accL1) * kk; accL2 += (accL1 - accL2) * kk;
    washP += (-washP * 2 + 0.35f * 2.5f * randn() / sqrtf(dt)) * dt;
    if (++baroDiv >= 19) { baroDiv = 0; bmp += (z + washP + 0.05f * randn() - bmp) / 4; est.baro(ec, bmp); }
    est.predict(ec, accL2, dt);
    if (i % 50 == 0) est.gpsVz(vzT + 0.08f * randn(), 0.1f, 1.5f);
    // ---- điều khiển ----
    float thr;
    if (t < 4) thr = t < 1 ? 0 : 0.5f;                             // cất cánh tay
    else {
      if (!engaged) { engaged = true; hold.engage(est.alt, thrLag, 0.5f, hover); }
      thr = hold.update(hc, stick, est.alt, est.vz, hover, dt, est.acc);
      if (o.learn) hover += hold.learnHover(hover, est.vz, dt);
    }
    // nghiêng 25° (bay ngang 3 s) hai lần; FC bù ga theo góc nghiêng
    float tilt = ((t > 90 && t < 93) || (t > 100 && t < 103)) ? 25.0f : 0.0f;
    static float tiltS = 0; tiltS += (tilt - tiltS) * dt / 0.15f;
    if (t >= 4) thr = tiltCompensate(thr, tiltS, 1.0f, o.expo);
    float motor = clampf(thr * comp, 0, 1);
    // ---- vật lý ----
    thrLag += (motor - thrLag) * dt / 0.045f;
    float a = (z <= 0 && thrLag < 0.3f) ? 0 : g * Tp(thrLag) / Tn * (V / 11.6f) * (V / 11.6f) * cosf(tiltS * 0.0174533f) - g - 0.4f * vzT + turb + vrs * randn();
    aPrev = a; vzT += a * dt; z += vzT * dt; if (z < 0) { z = 0; vzT = fmaxf(vzT, 0); }
    // ---- đo ----
    float dthr = (thr - thrPrev) / dt; thrPrev = thr; jerkLp += (fabsf(dthr) - jerkLp) * 0.02f; if (t > 5) jerkMax = fmaxf(jerkMax, jerkLp);
    if (t > 8 && t < 29) { float e = z - hold.target; eSq += e * e; n++; if (hp < -1e8f) hp = z; hp += (z - hp) * dt * 0.628f; hpl += (z - hp - hpl) * dt * 12.57f; bSq += hpl * hpl; }
    if (t > 89 && t < 108) tiltDev = fmaxf(tiltDev, fabsf(z - hold.target));
    if (t > 120) { float e = z - hold.target; lSq += e * e; nl++; }
    // vọt / hụt so với độ cao mục tiêu cuối cùng (sau khi thả cần và máy đã dừng)
    if (t > 34 && t < 44) zMaxUp = fmaxf(zMaxUp, z);
    if (t >= 44 && t < 44.002f) { zUpEnd = hold.target; overUp = zMaxUp - zUpEnd; }
    if (t > 48.5f && t < 62) zMinDn = fminf(zMinDn, z);
    if (t >= 62 && t < 62.002f) { zDnEnd = hold.target; overDn = zDnEnd - zMinDn; }
    if (t > 45 && t < 48.5f) vzDnMax = fmaxf(vzDnMax, -vzT);
  }
  return { sqrtf(eSq / n), sqrtf(bSq / n), overUp, overDn, vzDnMax, jerkMax, sqrtf(lSq / nl), hover, tiltDev };
}

int main() {
  struct { const char* n; Opt o; } cases[] = {
    {"Hiện tại (chưa có các chi tiết mới)", {0, false, false, false}},
    {"+ tuyến tính hóa lực đẩy (expo 0,5)", {0.5f, false, false, false}},
    {"+ tuyến tính hóa lực đẩy (expo 0,65 đúng)", {0.65f, false, false, false}},
    {"+ bù điện áp pin", {0, true, false, false}},
    {"+ làm mượt lệnh leo, hạ tối đa 1,2 m/s", {0, false, true, false}},
    {"+ học ga treo trong AltHold", {0, false, false, true}},
    {"Tất cả", {0.5f, true, true, true}},
  };
  printf("(trung bình 12 lần chạy)\n%-40s | giữ RMS | nhấp nhô | vọt sau leo | hụt sau hạ | hạ nhanh nhất | giật ga | cuối pin | ga treo cuối | nghiêng 25°\n", "Phương án");
  for (auto& c : cases) {
    Res r{0, 0, 0, 0, 0, 0, 0, 0, 0}; const int NS = 12;
    for (SEED = 0; SEED < NS; SEED++) { Res q = run(c.o); r.rms += q.rms / NS; r.bob += q.bob / NS; r.overUp += q.overUp / NS; r.overDn += q.overDn / NS;
      r.vzDnMax += q.vzDnMax / NS; r.thrJerk += q.thrJerk / NS; r.lateErr += q.lateErr / NS; r.hoverEnd += q.hoverEnd / NS; r.tiltDev += q.tiltDev / NS; }
    printf("%-40s | %5.2f m | %6.2f m | %8.2f m  | %7.2f m  | %8.2f m/s  | %5.1f/s | %5.2f m | %.3f        | %.2f m\n",
           c.n, r.rms, r.bob, r.overUp, r.overDn, r.vzDnMax, r.thrJerk, r.lateErr, r.hoverEnd, r.tiltDev);
  }
}
