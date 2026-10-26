// Mô phỏng AutoTune: máy treo ở ANGLE, kích thích từng trục 4 s -> nhận dạng (A, τ, d) -> thiết kế PID
// -> so sánh đáp ứng bậc tốc độ quay giữa PID mặc định và PID tự chỉnh trên nhiều kiểu máy khác nhau.
//   g++ -O2 -std=c++17 -I../src sim_autotune.cpp -o sim_autotune && ./sim_autotune
// Mô hình trục: u -> trễ ESC/motor (thuần trễ dEsc + PT1 τ) -> gia tốc góc A·m − c·ω + nhiễu khí động
//               -> gyro (+ nhiễu trắng, rung cánh 260 Hz) -> lọc PT2 120 Hz -> PID 3,2 kHz; vòng góc 500 Hz.
#include "pid.h"
#include "autotune.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <deque>

using namespace Pid;

static unsigned rs = 7;
static float rnd() { rs = rs * 1103515245u + 12345u; return ((rs >> 8) & 0xFFFF) / 65536.0f; }
static float randn() { float u = rnd() + 1e-6f, v = rnd(); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

struct Craft { const char* name; float A, tau, dEsc, c, vib, turb; bool yaw; };

struct Axis {                      // vật lý 1 trục + gyro + lọc
  Craft k; float w = 0, th = 0, m = 0, turbS = 0;
  std::deque<float> pipe; LowPass lp;
  void init(const Craft& c, float fs) { k = c; lp.config(1, 120, fs); pipe.assign((size_t)(c.dEsc * fs) + 1, 0.0f); w = th = m = turbS = 0; }
  float step(float u, float t, float dt) {     // trả về gyro đã lọc
    pipe.push_back(u); float ud = pipe.front(); pipe.pop_front();
    m += (ud - m) * dt / (k.tau + dt);
    turbS += (-turbS * 8 + k.turb * randn() / sqrtf(dt)) * dt;
    float a = k.A * m - k.c * w + turbS;
    w += a * dt; th += w * dt;
    float g = w + 1.5f * randn() + k.vib * sinf(6.2831853f * 260 * t);
    return lp.apply(g, dt);
  }
};

// ---- Pha 1: bay treo + kích thích + ghi, trả về mô hình nhận dạng ----
static float maxAng = 0;
ATune::Plant tuneAxis(const Craft& c, const AxisGains& g0) {
  const float fs = 3200, dt = 1 / fs;
  RateConfig rc; rc.ax[0] = g0; rc.ax[1] = g0; rc.ax[2] = g0; rc.fs = fs;
  AngleConfig ac; RateController pid; AngleController ang;
  Axis ax; ax.init(c, fs);
  ATune::Exciter ex; ex.start(c.yaw ? 30 : 60, c.yaw ? 0.3f : 0.2f);
  std::vector<float> u(ATune::MAXN), w(ATune::MAXN), work(2 * ATune::MAXN);
  int n = 0, cnt = 0; float uAcc = 0, wAcc = 0; float rOut[2] = {0, 0}; float gF = 0;
  int warm = 0; maxAng = 0;
  for (int k = 0; n < ATune::MAXN; k++) {
    float t = k * dt;
    float sp[3] = {0, 0, 0}, r[3] = {gF, gF, gF}, out[3];
    if (!c.yaw && k % 6 == 0) {
      float stick[2] = {0, 0}, att[2] = {ax.th, 0}, sr[2] = {0, 0};
      ang.update(ac, stick, att, sr, false, false, 6 * dt, rOut);
    }
    sp[0] = c.yaw ? 0 : rOut[0];
    pid.update(rc, sp, r, 0.45f, false, false, dt, out);
    float e = t > 1.0f ? ex.step(gF, fs) : 0;
    float uu = out[0] + e;
    gF = ax.step(uu, t, dt);
    if (t > 1.0f && ++warm > 1600) {
      uAcc += uu; wAcc += gF;
      if (++cnt == 2) { u[n] = uAcc / 2; w[n] = wAcc / 2; n++; uAcc = wAcc = 0; cnt = 0; }
      maxAng = fmaxf(maxAng, fabsf(ax.th));
    }
  }
  ATune::Plant p; const char* why;
  bool ok = ATune::identify(u.data(), w.data(), n, 1.0f / ATune::REC_HZ, work.data(), p, why);
  if (!ok && getenv("DBG")) printf("   nhận dạng lỗi: %s (r² %.2f)\n", why, p.r2);
  if (getenv("DBG")) printf("   uRms %.3f wRms %.1f amp %.3f A %.0f tau %.3f d %.4f c %.2f b %.1f\n", p.uRms, p.wRms, ex.amp, p.A, p.tau, p.d, p.c, p.b);
  return p;
}

// ---- Pha 2: đáp ứng bậc tốc độ quay ----
struct Step { float over, rise, settle, noise; bool stable; };
Step stepTest(const Craft& c, const AxisGains& g) {
  const float fs = 3200, dt = 1 / fs;
  RateConfig rc; rc.ax[0] = g; rc.ax[1] = g; rc.ax[2] = g; rc.fs = fs;
  RateController pid; Axis ax; ax.init(c, fs);
  float tgt = fminf(c.yaw ? 200.0f : 400.0f, c.A * 0.012f), peak = -1e9f, rise = -1, settle = 0, gF = 0;
  double nAcc = 0; int nN = 0; float mean = 0;
  for (int k = 0; k < (int)(1.6f * fs); k++) {
    float t = k * dt;
    float sp[3] = {t > 0.1f ? tgt : 0, 0, 0}, r[3] = {gF, 0, 0}, out[3];
    pid.update(rc, sp, r, 0.45f, false, false, dt, out);
    gF = ax.step(out[0], t, dt);
    float y = ax.w;
    if (t > 0.1f) {
      peak = fmaxf(peak, y);
      if (rise < 0 && y >= 0.9f * tgt) rise = t - 0.1f;
      if (fabsf(y - tgt) > 0.05f * tgt) settle = t - 0.1f;
    }
    if (t > 1.0f) { mean += (out[0] - mean) * 0.01f; nAcc += (out[0] - mean) * (out[0] - mean); nN++; }
  }
  Step s; s.over = (peak - tgt) / tgt * 100; s.rise = rise * 1000; s.settle = settle * 1000;
  s.noise = sqrtf((float)(nAcc / nN)); s.stable = settle < 0.5f && std::isfinite(peak);
  return s;
}

int main() {
  Craft crafts[] = {
    {"5\" nhẹ, motor nhanh",       60000, 0.014f, 0.0008f, 1.0f, 20, 200, false},
    {"5\" chuẩn (giống sim_pid)",  30000, 0.020f, 0.0008f, 2.0f, 20, 200, false},
    {"7\" nặng, motor chậm",       14000, 0.035f, 0.0010f, 2.0f, 15, 300, false},
    {"cánh to 10\", rất chậm",      8000, 0.060f, 0.0012f, 3.0f, 10, 300, false},
    {"máy mạnh, rung lớn",         80000, 0.012f, 0.0006f, 1.0f, 60, 400, false},
    {"trục YAW (lực cản cánh)",     4000, 0.030f, 0.0008f, 4.0f, 10, 100, true},
  };
  AxisGains def{42, 70, 28, 20, 60}, defYaw{45, 80, 0, 0, 50};
  printf("AutoTune — nhận dạng (thật -> tìm được) và đáp ứng bậc %s:\n", "min(400 deg/s, A·0,012) — không bão hòa");
  printf("%-26s | %-28s | %-30s | %-34s | %-34s\n", "Máy", "A (deg/s²/u) τ, d", "PID tự chỉnh P/I/D/Dmin/F", "MẶC ĐỊNH: vọt% lên ms ổn ms nhiễu", "TỰ CHỈNH: vọt% lên ms ổn ms nhiễu");
  for (auto& c : crafts) {
    AxisGains g0 = c.yaw ? defYaw : def;
    ATune::Plant p = tuneAxis(c, g0);
    ATune::DesignIn di; di.p = p; di.yaw = c.yaw; di.iRatio = g0.i / g0.p; di.dminRatio = c.yaw ? 1 : g0.dmin / g0.d; di.tpa = 1; if (getenv("MS")) di.msMax = atof(getenv("MS")); if (getenv("MT")) di.mtMax = atof(getenv("MT")); if (getenv("FFG")) di.ffGain = atof(getenv("FFG"));
    ATune::Gains G; bool ok = ATune::design(di, G);
    AxisGains gt{G.P, G.I, G.D, G.Dmin, G.F};
    Step a = stepTest(c, g0), b = ok ? stepTest(c, gt) : Step{0, 0, 0, 0, false};
    printf("%-26s | %5.0f->%5.0f %2.0f->%2.0fms %.1f->%.1fms | %5.1f/%5.1f/%4.1f/%4.1f/%5.1f | %6.1f %6.1f %7.1f %6.4f %s | %6.1f %6.1f %7.1f %6.4f %s\n",
           c.name, c.A, p.A, c.tau * 1000, p.tau * 1000, (c.dEsc + 0.0018f) * 1000, p.d * 1000,
           G.P, G.I, G.D, G.Dmin, G.F,
           a.over, a.rise, a.settle, a.noise, a.stable ? "OK" : "chậm",
           b.over, b.rise, b.settle, b.noise, b.stable ? "OK" : "chậm");
    printf("%-26s   r² %.3f, cắt %.1f Hz, dự trữ pha %.0f°, Ms %.2f (D_min %.2f); lúc kích thích: lắc tối đa %.1f°, biên độ %.2f\n", "", p.r2, G.wcHz, G.pmDeg, G.ms, G.msDmin, maxAng, p.uRms);
  }
  // ---- Độ bền: gió giật mạnh / rung lớn. Yêu cầu: hoặc ra PID tốt (vọt < 25%), hoặc TỪ CHỐI (không bao giờ ra PID xấu) ----
  printf("\nĐộ bền (6 kiểu máy mỗi điều kiện): đạt = PID mới ổn định, vọt < 25%%; từ chối = báo lỗi, giữ PID cũ\n");
  struct Cond { const char* name; float turb, vib; } conds[] = {{"gió giật ×3", 3, 1}, {"gió giật ×6 (rất mạnh)", 6, 1}, {"rung ×3", 1, 3}, {"rung ×5", 1, 5}};
  for (auto& cd : conds) {
    int good = 0, refused = 0, bad = 0; float worst = 0;
    for (auto& c : crafts) {
      Craft cw = c; cw.turb *= cd.turb; cw.vib *= cd.vib;
      AxisGains g0 = c.yaw ? defYaw : def;
      ATune::Plant p = tuneAxis(cw, g0);
      ATune::DesignIn di; di.p = p; di.yaw = c.yaw; di.iRatio = g0.i / g0.p; di.dminRatio = c.yaw ? 1 : g0.dmin / g0.d;
      ATune::Gains G;
      if (!p.ok || !ATune::design(di, G)) { refused++; continue; }
      Step b = stepTest(c, AxisGains{G.P, G.I, G.D, G.Dmin, G.F});
      bool ok = std::isfinite(b.over) && b.over < 25 && b.rise > 0;
      if (ok) good++; else bad++;
      worst = fmaxf(worst, b.over);
    }
    printf("  %-24s: đạt %d, từ chối %d, PID XẤU %d | vọt lố lớn nhất %.1f%%\n", cd.name, good, refused, bad, worst);
  }
}
