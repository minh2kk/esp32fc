// Kiểm tra các bộ phát hiện an toàn (src/safety.h): phải phát hiện đúng tình huống thật, không báo nhầm khi bay mạnh.
//   g++ -O2 -std=c++17 -I../src sim_safety.cpp -o sim_safety && ./sim_safety
// (Đã chạy lại trên blackbox bay thật 14/10/2026 — rung 3–4 g, |a| đã lọc tới 6,4 g: không báo nhầm lần nào.)
#include "safety.h"
#include <cstdio>
#include <cmath>
using namespace Safety;

static unsigned rs = 1;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }
static float randn() { float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct Sample { float accG, gyro, tilt, spErr; bool acro; float mot = 0.5f; };
typedef Sample (*Scenario)(float t);

static float detect(Scenario sc, float T, float eventT, const char* name, bool expect) {
  CrashDetector cd; CrashConfig cc; const float dt = 0.002f; float hit = -1;
  for (float t = 0; t < T; t += dt) {
    Sample s = sc(t);
    if (cd.update(cc, s.accG, s.gyro, s.tilt, s.spErr, s.acro, true, dt, s.mot)) { hit = t; break; }
  }
  bool ok = expect ? (hit >= eventT) : (hit < 0);
  if (expect) printf("  %-44s: %s, phát hiện sau %.2f s (lý do %s)\n", name, ok ? "ĐÚNG" : "SAI", hit - eventT,
                     hit < 0 ? "-" : cd.why == 1 ? "va chạm" : cd.why == 2 ? "lật ngửa" : "mất bám lệnh");
  else printf("  %-44s: %s\n", name, ok ? "không báo nhầm — ĐÚNG" : "BÁO NHẦM");
  return hit;
}

// ---- 4) Nằm trên đất (CrashDetector::onGround): vectơ lực riêng lệch khỏi trục Z thân ----
// Mô hình đơn giản cho vòng tư thế 500 Hz: accel thân (g) có rung, gyro (dps), vận tốc đứng ước lượng.
struct G4 { float ax, ay, az, gyro, vz; };
static float side(G4 (*sc)(float), float T, float eventT, const char* name, bool expect, float holdS = 0.6f) {
  CrashDetector cd; const float dt = 0.002f; float hit = -1;
  for (float t = 0; t < T; t += dt) {
    G4 s = sc(t); float aG = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    if (cd.onGround(s.ax, s.ay, s.az, aG, s.gyro, s.vz, holdS, dt)) { hit = t; break; }
  }
  bool ok = expect ? (hit >= eventT) : (hit < 0);
  if (expect) printf("  %-52s: %s, ngắt sau %.2f s\n", name, ok ? "ĐÚNG" : "SAI", hit < 0 ? -1.0f : hit - eventT);
  else printf("  %-52s: %s\n", name, ok ? "không ngắt nhầm — ĐÚNG" : "NGẮT NHẦM");
  return hit;
}
static G4 tilted(float tiltDeg, float thrustG, float vib, float gyro) {   // đang bay: lực riêng = lực đẩy dọc Z thân
  (void)tiltDeg; return G4{vib * randn(), vib * randn(), thrustG + vib * randn(), fabsf(gyro + 10 * randn()), 0.3f * randn()};
}

int main() {
  printf("4) Nằm nghiêng/ngửa trên đất (đổ nhẹ, không va mạnh) — phải ngắt, không được ngắt nhầm khi bay:\n");
  side([](float t) { float th = t < 2 ? 0 : fminf(1, (t - 2) / 0.4f) * 75 * 0.01745f;   // đổ chậm sang 75° lúc 2 s
                     G4 s{sinf(th) + 0.6f * randn(), 0.6f * randn(), cosf(th) + 0.6f * randn(), fabsf(25 * randn()), 0.2f * randn()};
                     if (t > 2 && t < 2.4f) s.gyro = 190; return s; }, 6, 2.4f, "Đổ nghiêng 75° lúc hạ cánh, cánh đập đất (rung 0,6 g)", true);
  side([](float t) { float th = t < 1 ? 0 : 50 * 0.01745f;
                     return G4{0.5f * randn(), sinf(th) + 0.5f * randn(), cosf(th) + 0.5f * randn(), fabsf(20 * randn()), 0.1f * randn()}; },
       5, 1, "Mắc cỏ lúc cất cánh, nghiêng 50° (chưa tới 60°)", false);
  side([](float t) { float th = t < 1 ? 0 : 65 * 0.01745f;
                     return G4{0.5f * randn(), sinf(th) + 0.5f * randn(), cosf(th) + 0.5f * randn(), fabsf(20 * randn()), 0.1f * randn()}; },
       5, 1, "Mắc cỏ lúc cất cánh, nghiêng 65°", true);
  side([](float t) { G4 s{0.3f * randn(), 0.3f * randn(), 1 + 0.3f * randn(), fabsf(5 * randn()), 0};
                     if (t > 1) { s.az = -1 + 0.3f * randn(); } return s; }, 4, 1, "Úp ngửa trên đất", true);
  side([](float t) { G4 s{0.1f * randn(), 0.1f * randn(), 1 + 0.1f * randn(), fabsf(3 * randn()), 0}; (void)t; return s; },
       10, 0, "ARM trên đất phẳng, chưa cất cánh", false);
  side([](float t) { (void)t; return tilted(30, 1.15f, 1.5f, 40); }, 10, 0, "Treo, rung rất mạnh 1,5 g", false);
  side([](float t) { (void)t; return tilted(70, 2.9f, 0.6f, 30); }, 10, 0, "ACRO: quay vòng gắt nghiêng 70° (2,9 g)", false, 1.0f);
  side([](float t) { float w = 600, th = w * t * 0.01745f; (void)th;        // flip liên tục: lực đẩy vẫn dọc Z thân
                     return G4{0.4f * randn(), 0.4f * randn(), 0.3f + 0.4f * randn(), w, -2}; }, 6, 0, "ACRO: flip/roll liên tục, ga thấp", false, 1.0f);
  side([](float t) { (void)t; return G4{0.05f * randn(), 0.05f * randn(), 0.05f * randn(), fabsf(5 * randn()), -4}; },
       6, 0, "Rơi tự do / cắt ga (|a| ≈ 0)", false, 1.0f);
  side([](float t) { (void)t; return G4{-0.9f + 0.3f * randn(), 0.2f * randn(), 0.3f + 0.3f * randn(), fabsf(8 * randn()), -22}; },
       6, 0, "ACRO: lao thẳng đứng ga idle (cản ~1 g dọc thân X)", false, 1.0f);
  side([](float t) { (void)t; return G4{0.35f + 0.2f * randn(), 0.2f * randn(), 1.0f + 0.3f * randn(), fabsf(15 * randn()), 0.2f * randn()}; },
       10, 0, "Bay nhanh 20 m/s, cản gió 0,35 g", false);
  if (getenv("BBLOG")) {                   // chạy lại blackbox thật: accel/gyro/vz, chỉ đoạn đang ARM
    FILE* f = fopen(getenv("BBLOG"), "r"); if (!f) { printf("  không mở được %s\n", getenv("BBLOG")); return 1; }
    CrashDetector cd; int sess = -1, hits = 0; double tPrev = 0, armedS = 0; char line[256];
    float sx = 0, sy = 0, sz = 0, sgy = 0; int ns = 0; double tAcc = 0;
    while (fgets(line, sizeof line, f)) {
      int si, fl; double t; float ax, ay, az, gx, gy, gz, vz, rl, pt;
      if (sscanf(line, "%d,%lf,%f,%f,%f,%f,%f,%f,%f,%d,%f,%f", &si, &t, &ax, &ay, &az, &gx, &gy, &gz, &vz, &fl, &rl, &pt) != 12) continue;
      if (si != sess) { sess = si; cd = CrashDetector(); tPrev = t; ns = 0; sx = sy = sz = sgy = 0; tAcc = 0; }
      double dt = t - tPrev; tPrev = t; if (!(fl & 8)) continue;
      armedS += dt; tAcc += dt; sx += ax; sy += ay; sz += az; sgy += sqrtf(gx * gx + gy * gy + gz * gz); ns++;
      if (tAcc >= 0.002) {                   // gom về ~500 Hz như vòng tư thế
        float a0 = sx / ns, a1 = sy / ns, a2 = sz / ns;
        if (cd.onGround(a0, a1, a2, sqrtf(a0 * a0 + a1 * a1 + a2 * a2), sgy / ns, vz, 0.6f, (float)tAcc)) {
          hits++; printf("  [log] phiên %d t=%.2f s: NGẮT (roll %.0f pitch %.0f, cờ airborne %d landed %d)\n", si + 1, t, rl, pt, !!(fl & 128), !!(fl & 2048));
        }
        sx = sy = sz = sgy = 0; ns = 0; tAcc = 0;
      }
    }
    printf("  Blackbox thật 14/10 (%.0f s đang ARM, rung 3–4 g): %d lần ngắt %s\n", armedS, hits, hits ? "— XEM LẠI" : "— không ngắt nhầm");
  }
  printf("\n");
  printf("1) Phát hiện va chạm / lật / mất bám lệnh (rung nền 0,4 g, gyro nhiễu 15 dps):\n");
  detect([](float t) { Sample s{1 + 0.4f * randn(), fabsf(15 * randn()), 5, 10, false};
                       if (t > 3 && t < 3.03f) s.accG = 9;                    // đâm đất
                       if (t > 3.03f) { s.accG = 1 + 0.03f * randn(); s.gyro = fabsf(3 * randn()); s.tilt = 40; }
                       return s; }, 8, 3, "Rơi đâm đất rồi nằm nghiêng", true);
  detect([](float t) { Sample s{1 + 0.4f * randn(), fabsf(15 * randn()), 5, 10, false};
                       if (t > 2) { s.tilt = 175; s.gyro = fabsf(20 * randn()); s.accG = 1 + 0.2f * randn(); }
                       return s; }, 8, 2, "Lật ngửa (ANGLE), motor vẫn quay", true);
  detect([](float t) { Sample s{1 + 0.4f * randn(), fabsf(15 * randn()), 5, 10, false};
                       if (t > 2) { s.spErr = 500; s.gyro = 60; }
                       return s; }, 8, 2, "Gãy cánh: lệnh 500 dps, máy chỉ quay 60", true);
  detect([](float t) { Sample s{1 + 0.4f * randn(), fabsf(15 * randn()), 5, 10, false};
                       if (t > 2) { s.spErr = 400; s.gyro = 40; s.tilt = 35; s.mot = 0.97f; }   // cả 4 motor gần 100 %
                       return s; }, 8, 0, "Pin kiệt: nghiêng không gỡ được, motor ~100% (không tắt)", false);
  detect([](float t) { Sample s{1 + 0.6f * randn(), fabsf(40 * randn()), 20, 60, true};
                       float ph = fmodf(t, 3.0f);
                       if (ph < 0.6f) { s.tilt = ph / 0.6f * 360; if (s.tilt > 180) s.tilt = 360 - s.tilt; s.gyro = 600; s.spErr = 150; }
                       if (ph > 1.0f && ph < 1.3f) s.accG = 3.5f;             // kéo ga mạnh 3,5 g
                       return s; }, 30, 0, "ACRO: flip liên tục + kéo ga 3,5 g (30 s)", false);
  detect([](float t) { Sample s{1 + 0.5f * randn(), fabsf(30 * randn()), 25, 80, false};
                       if (fmodf(t, 2.0f) < 0.05f) s.accG = 5;                 // va gió / chạm cành nhẹ rồi bay tiếp
                       return s; }, 20, 0, "Chạm nhẹ 5 g mỗi 2 s nhưng vẫn bay tiếp", false);

  printf("\n2) Motor hỏng (motor chéo yếu -> motor đối diện phải chạy 100%%):\n");
  { MotorFail mf; float hit = -1;
    for (float t = 0; t < 6; t += 0.002f) {
      float m[4] = {0.5f, 0.5f, 0.5f, 0.5f}, tilt = 3;
      if (t > 2) { m[1] = 1.0f; m[3] = 0.3f; m[0] = 0.55f; m[2] = 0.55f; tilt = 25; }
      if (mf.update(m, tilt, true, 0.002f)) { hit = t; break; }
    }
    printf("  M2 phải chạy 100%%, máy nghiêng 25°: phát hiện sau %.2f s, nghi motor M%d\n", hit - 2, mf.idx + 1); }
  { MotorFail mf; bool hit = false;
    for (float t = 0; t < 20; t += 0.002f) {
      float m[4] = {0.5f, 0.5f, 0.5f, 0.5f};
      if (fmodf(t, 4) < 1) { m[0] = 1.0f; m[2] = 0.2f; }                       // đánh lái gắt 1 s
      if (mf.update(m, 10, true, 0.002f)) hit = true;
    }
    printf("  Đánh lái gắt (motor 100%% 1 s, nghiêng 10°): %s\n", hit ? "BÁO NHẦM" : "không báo nhầm — ĐÚNG"); }

  printf("\n3) Xoáy yaw: ");
  { YawSpin ys; int on = 0, off = 0; bool prev = false;
    for (float t = 0; t < 4; t += 0.002f) {
      float r = t < 1 ? 200 : t < 2 ? 1800 * (2 - t) + 300 : 100;
      bool a = ys.update(r, 1200);
      if (a && !prev) on++; if (!a && prev) off++; prev = a;
    }
    printf("bật %d lần, tắt %d lần (bật khi > 1200 dps, tắt khi < 600 dps)\n", on, off); }

  printf("\n4) Pin: cell 4,05 -> 3,30 V trong 7 phút (bay treo), nhiễu sụt áp ±40 mV, ngưỡng nguy hiểm 3,40 V:\n");
  { BattMonitor bm; const float T = 420, crit = 3.40f; float firstCrit = -1;
    for (float t = 0; t < T; t += 0.02f) {
      float trueV = 4.05f - 0.75f * (t / T) - 0.1f * powf(t / T, 4);
      float v = trueV + 0.04f * randn() * 0.3f;
      if (bm.update(v, crit, true, 0.02f) && firstCrit < 0) firstCrit = t;
      if (fmodf(t, 60) < 0.02f && t > 30) {
        float trueRemain = 0; for (float u = t; u < T; u += 0.1f) { float tv = 4.05f - 0.75f * (u / T) - 0.1f * powf(u / T, 4); if (tv < crit) { trueRemain = u - t; break; } }
        printf("  t=%3.0f s: cell %.2f V, dốc %+.1f mV/s, ước lượng còn %3.0f s (thật %3.0f s, đã trừ 22 s dự phòng)\n", t, trueV, bm.slope * 1000, bm.remainS, trueRemain);
      }
    }
    printf("  Báo pin nguy hiểm (dưới 3,40 V liên tục 3 s) ở t = %.0f s\n", firstCrit); }

  printf("\n5) Hàng rào ảo (bán kính 100 m, cao 50 m): ");
  { Fence f; FenceConfig c; c.radius = 100; c.alt = 50;
    bool v = f.update(c, 80, true, 30); printf("80 m/30 m -> %s; ", v ? "VI PHẠM" : "ok");
    v = f.update(c, 120, true, 30); printf("120 m/30 m -> %s (%s); ", v ? "VI PHẠM" : "ok", f.why == 1 ? "bán kính" : "-");
    v = f.update(c, 50, true, 60); printf("50 m/60 m -> %s (%s); ", v ? "VI PHẠM" : "ok", f.why == 2 ? "độ cao" : "-");
    v = f.update(c, 300, false, 30); printf("không GPS, 30 m -> %s\n", v ? "VI PHẠM" : "ok (chỉ xét độ cao)");
  }
}
