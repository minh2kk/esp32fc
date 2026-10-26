// Mô phỏng optical flow MTF-01P:
//  A) Tự hiệu chuẩn: cảm biến lắp với hướng/gương/hệ số/độ trễ "bí ẩn" -> thuật toán phải tìm lại đúng.
//  B) Giữ vị trí trong nhà KHÔNG GPS bằng flow + ToF: gió nhẹ, xoay mũi, đánh lái; so sánh có / không bù xoay gyro.
//   g++ -O2 -std=c++17 -I../src sim_flow.cpp -o sim_flow && ./sim_flow
// Mô hình cảm biến vật lý: flow thô = S·(ω_tia_nhìn − ω_thân) + nhiễu, S = ma trận lắp không biết trước,
// ω_tia_nhìn = (vy/d, −vx/d) (khung thân, camera nhìn xuống, d = khoảng cách theo trục camera).
#include "rangeflow.h"
#include "navctl.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <deque>
#include <array>
using namespace RF;

static unsigned rs = 3;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }
static float randn() { float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct Mount { float S[4]; float delay; const char* name; };

// ---------------- A) hiệu chuẩn ----------------
void calTest(const Mount& mt) {
  rs = 11;
  const float dt = 0.002f;
  GyroHist gh; FlowCal cal;
  struct Pending { float t, fx, fy; };
  std::deque<Pending> q;                       // flow chờ tới lúc "đến" FC (trễ)
  float tAccP = 0, tAccQ = 0; int nAcc = 0;
  float x = 0, y = 0, vxT = 0, vyT = 0;        // máy hơi trôi ngang khi lắc tay
  for (int i = 0; i < (int)(15 / dt); i++) {
    float t = i * dt;
    float p = 1.6f * sinf(6.28f * 1.3f * t) + 0.6f * sinf(6.28f * 2.9f * t + 1);
    float qq = 1.4f * sinf(6.28f * 1.7f * t + 0.5f) + 0.7f * sinf(6.28f * 0.8f * t);
    gh.push(p + 0.01f * randn(), qq + 0.01f * randn());
    vxT = 0.05f * sinf(t * 2.1f); vyT = 0.05f * cosf(t * 1.7f);   // tay rung nhẹ
    x += vxT * dt; y += vyT * dt;
    // cảm biến tích phân 10 ms, xuất 100 Hz
    float d = 0.6f;
    float lp = vyT / d - p, lq = -vxT / d - qq;                    // ω_tia − ω_thân
    tAccP += lp; tAccQ += lq; nAcc++;
    if (nAcc == 5) {
      float a = tAccP / 5, b = tAccQ / 5;
      float fx = mt.S[0] * a + mt.S[1] * b + 0.03f * randn(), fy = mt.S[2] * a + mt.S[3] * b + 0.03f * randn();
      q.push_back({t + mt.delay, fx, fy});
      tAccP = tAccQ = 0; nAcc = 0;
    }
    while (!q.empty() && q.front().t <= t) {
      float pL[FlowCal::NL], qL[FlowCal::NL];
      for (int L = 0; L < FlowCal::NL; L++) gh.avg(L, 5, pL[L], qL[L]);
      cal.add(q.front().fx, q.front().fy, pL, qL);
      q.pop_front();
    }
  }
  FlowMap M; float lag, r2, rms; const char* why;
  bool ok = cal.solve(M, lag, r2, rms, why);
  // kiểm tra: M·S phải = −I (vì flowRate = ω_thân khi chỉ xoay)
  float P[4] = { M.m[0] * mt.S[0] + M.m[1] * mt.S[2], M.m[0] * mt.S[1] + M.m[1] * mt.S[3],
                 M.m[2] * mt.S[0] + M.m[3] * mt.S[2], M.m[2] * mt.S[1] + M.m[3] * mt.S[3] };
  float err = fabsf(P[0] + 1) + fabsf(P[1]) + fabsf(P[2]) + fabsf(P[3] + 1);
  printf("  %-34s | %s | trễ thật %2.0f ms -> tìm %2.0f ms | r² %.3f | sai ma trận %.3f | hướng: %s\n",
         mt.name, ok ? "OK " : "LỖI", mt.delay * 1000, lag * 1000, r2, err, flowMountText(M));
}

// ---------------- B) giữ vị trí bằng flow ----------------
struct HoldRes { float rms, maxDev, drift; };
HoldRes holdTest(bool rotComp, float lagErr, bool gpsOnlyNoFlow = false) {
  rs = 21;
  const float dt = 0.002f, G = 9.80665f, D2R = 0.0174533f;
  Mount mt{{0, -1, 1, 0}, 0.012f, ""};            // lắp xoay 90° (đã biết từ hiệu chuẩn)
  FlowMap M; { float det = mt.S[0] * mt.S[3] - mt.S[1] * mt.S[2];   // M = −S⁻¹ (đúng như hiệu chuẩn tìm ra, xem phần A)
    M.m[0] = -mt.S[3] / det; M.m[1] = mt.S[1] / det; M.m[2] = mt.S[2] / det; M.m[3] = -mt.S[0] / det; }
  Nav::Estimator est; Nav::Controller ctl; Nav::CtrlConfig cc; Nav::EstConfig ec;
  GyroHist gh;
  float px = 0, py = 0, vx = 0, vy = 0, roll = 0, pitch = 0, h = 1.2f, hdg = 37;
  float accP = 0, accQ = 0; int nAcc = 0; std::deque<std::array<float, 3>> fq;
  double eSq = 0; int n = 0; float maxDev = 0, rollPrev = 0, pitchPrev = 0;
  bool engaged = false;
  for (int i = 0; i < (int)(70 / dt); i++) {
    float t = i * dt;
    float wind[2] = { t > 20 && t < 35 ? 1.5f : 0.0f, t > 20 && t < 35 ? 0.8f : 0.0f };
    if (t > 45 && t < 55) hdg += 30 * dt;          // xoay mũi 30°/s trong 10 s
    // vật lý (khung đất N/E)
    float hr = hdg * D2R, ch = cosf(hr), sh = sinf(hr);
    float aF = -G * tanf(pitch * D2R), aR = G * tanf(roll * D2R) / cosf(pitch * D2R);
    float aN = aF * ch - aR * sh + 0.35f * (wind[0] - vx), aE = aF * sh + aR * ch + 0.35f * (wind[1] - vy);
    vx += aN * dt; vy += aE * dt; px += vx * dt; py += vy * dt;
    // tốc độ quay thân (deg/s -> rad/s)
    float p = (roll - rollPrev) / dt * D2R, q = (pitch - pitchPrev) / dt * D2R; rollPrev = roll; pitchPrev = pitch;
    gh.push(p, q);
    // accel đo (đất) + nhiễu, bias
    est.predict(aN + 0.15f + 0.4f * randn(), aE - 0.1f + 0.4f * randn(), dt);
    // cảm biến flow: vận tốc khung thân
    float vbx = vx * ch + vy * sh, vby = -vx * sh + vy * ch;
    float d = h / (cosf(roll * D2R) * cosf(pitch * D2R));
    accP += vby / d - p; accQ += -vbx / d - q; nAcc++;
    if (nAcc == 5) {
      float a = accP / 5, b = accQ / 5;
      float fx = mt.S[0] * a + mt.S[1] * b + 0.02f * randn(), fy = mt.S[2] * a + mt.S[3] * b + 0.02f * randn();
      fq.push_back({t + mt.delay, fx, fy}); accP = accQ = 0; nAcc = 0;
    }
    while (!fq.empty() && fq.front()[0] <= t) {
      float fx = fq.front()[1], fy = fq.front()[2]; fq.pop_front();
      int lagS = (int)((mt.delay + lagErr) / 0.002f + 0.5f);
      float pa, qa; gh.avg(lagS, 5, pa, qa);
      if (!rotComp) pa = qa = 0;
      float dm = (h + 0.02f * randn()) / (cosf(roll * D2R) * cosf(pitch * D2R));
      float bx, by; flowBodyVel(M, fx, fy, pa, qa, dm, bx, by);
      float vn = bx * ch - by * sh, ve = bx * sh + by * ch;
      if (!gpsOnlyNoFlow) est.correctVel(ec, vn, ve, 0.01f, 4.0f, mt.delay);
    }
    // điều khiển
    if (t > 2 && !engaged && est.valid) { engaged = true; ctl.engage(cc, est.pos, est.vel); }
    float rc = 0, pc = 0;
    float sf = (t > 60 && t < 62) ? 0.6f : 0;       // đánh lái tiến 2 s rồi thả
    if (engaged) ctl.update(cc, est.pos, est.vel, sf, 0, hdg, dt, rc, pc);
    roll += (rc - roll) * dt / 0.1f; pitch += (pc - pitch) * dt / 0.1f;
    if (t > 5 && t < 60) { float e = hypotf(px - ctl.tgt[0] + (est.pos[0] - px) * 0, py - ctl.tgt[1]); (void)e;
      float dx = px - 0, dy = py - 0; eSq += dx * dx + dy * dy; n++; maxDev = fmaxf(maxDev, hypotf(dx, dy)); }
  }
  return { sqrtf((float)(eSq / n)), maxDev, hypotf(px, py) };
}

int main() {
  printf("A) Tự hiệu chuẩn flow (lắc tay 15 s, máy trôi nhẹ ±5 cm/s):\n");
  Mount ms[] = {
    {{-1, 0, 0, -1}, 0.000f, "chuẩn, không trễ"},
    {{0, -1, 1, 0}, 0.014f, "xoay 90°, trễ 14 ms"},
    {{1, 0, 0, -1}, 0.022f, "lật gương trục Y, trễ 22 ms"},
    {{0, 37, 37, 0}, 0.010f, "MSP đơn vị lạ (x37), đảo trục"},
    {{0.7f, -0.7f, 0.7f, 0.7f}, 0.030f, "lệch 45°, trễ 30 ms"},
  };
  for (auto& m : ms) calTest(m);
  printf("\nB) Giữ vị trí trong nhà bằng flow + ToF (cao 1,2 m, mũi 37°, gió 1,7 m/s trong 15 s, xoay mũi, đánh lái):\n");
  HoldRes a = holdTest(true, 0), b = holdTest(false, 0), c = holdTest(true, 0.02f);
  printf("  Bù xoay gyro, đúng độ trễ   : lệch RMS %.2f m, xa nhất %.2f m, cuối %.2f m\n", a.rms, a.maxDev, a.drift);
  printf("  Bù xoay, sai độ trễ 20 ms   : lệch RMS %.2f m, xa nhất %.2f m, cuối %.2f m\n", c.rms, c.maxDev, c.drift);
  printf("  KHÔNG bù xoay gyro          : lệch RMS %.2f m, xa nhất %.2f m, cuối %.2f m\n", b.rms, b.maxDev, b.drift);
}
