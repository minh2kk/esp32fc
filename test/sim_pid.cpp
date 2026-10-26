// Mô phỏng 1 trục quad để kiểm tra PID + bộ lọc trên PC:
//   g++ -O2 -std=c++17 -I../src sim_pid.cpp -o sim && ./sim
// Mô hình: u (đơn vị ga) -> trễ động cơ PT1 -> gia tốc góc = A*u -> tốc độ -> gyro (+nhiễu, rung)
#include "pid.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>

using namespace Pid;

struct Result { float overshoot, rise, settle, rmsErr, maxOut, noiseOut; bool stable; };

static float randn() { float u = (rand() + 1.0f) / (RAND_MAX + 2.0f), v = (rand() + 1.0f) / (RAND_MAX + 2.0f); return sqrtf(-2 * logf(u)) * cosf(6.2831853f * v); }

Result runRate(float A, float motorTau, float vib, float stepDps, bool angleMode, float angStep) {
  const float fs = 3200, dt = 1 / fs;
  RateConfig rc;
  rc.ax[0] = {42, 70, 28, 20, 60}; rc.ax[1] = rc.ax[0]; rc.ax[2] = {45, 80, 0, 0, 50};
  rc.fs = fs;
  AngleConfig ac;
  RateController rate; AngleController ang;
  LowPass gyroLp; gyroLp.config(1, 120, fs);
  Pt1 motor;
  float w = 0, th = 0, uPrev = 0;
  float target = angleMode ? angStep : stepDps;
  float peak = 0, rise = -1, settle = 0, errSq = 0; int n = 0; float maxOut = 0;
  std::vector<float> outs;
  float T = 1.5f;
  for (int k = 0; k < (int)(T * fs); k++) {
    float t = k * dt;
    float gyro = w + 2.0f * randn() + vib * sinf(6.2831853f * 260 * t);  // nhiễu + rung cánh 260 Hz
    float gF = gyroLp.apply(gyro, dt);
    float sp[3] = {0, 0, 0}, r[3] = {gF, 0, 0}, out[3];
    bool on = t > 0.1f;
    if (angleMode) {
      // vòng ngoài chạy 500 Hz
      static float rOut[2] = {0, 0};
      if (k % 6 == 0) {
        float stick[2] = {on ? angStep / ac.maxAngle : 0, 0}, att[2] = {th, 0}, sr[2] = {0, 0};
        ang.update(ac, stick, att, sr, false, false, 6 * dt, rOut);
      }
      sp[0] = rOut[0];
    } else sp[0] = on ? stepDps : 0;
    rate.update(rc, sp, r, 0.45f, false, false, dt, out);
    float u = motor.apply(out[0], 1 / (6.2831853f * motorTau), dt);
    uPrev = u;
    w += A * u * dt;
    w -= 2.0f * w * dt;           // cản khí động nhẹ
    th += w * dt;
    float y = angleMode ? th : w;
    if (on) {
      peak = fmaxf(peak, y);
      if (rise < 0 && y >= 0.9f * target) rise = t - 0.1f;
      if (fabsf(y - target) > 0.05f * fabsf(target)) settle = t - 0.1f;
      errSq += (y - target) * (y - target); n++;
    }
    maxOut = fmaxf(maxOut, fabsf(out[0]));
    if (t > 1.0f) outs.push_back(out[0]);
  }
  float mean = 0; for (float o : outs) mean += o; mean /= outs.size();
  float var = 0; for (float o : outs) var += (o - mean) * (o - mean); var /= outs.size();
  Result r;
  r.overshoot = (peak - target) / target * 100;
  r.rise = rise * 1000; r.settle = settle * 1000;
  r.rmsErr = sqrtf(errSq / n); r.maxOut = maxOut; r.noiseOut = sqrtf(var);
  r.stable = r.settle < 1300 && std::isfinite(r.rmsErr);
  return r;
}

int main() {
  printf("Kiem tra rate step 0 -> 400 deg/s (dong co tau 20 ms, rung 260 Hz bien do 20 deg/s)\n");
  printf("%-10s %9s %9s %9s %9s %10s %s\n", "A deg/s2", "vot(%)", "len(ms)", "on(ms)", "maxOut", "nhieuOut", "on dinh");
  for (float A : {15000.f, 30000.f, 50000.f, 80000.f}) {
    Result r = runRate(A, 0.020f, 20, 400, false, 0);
    printf("%-10.0f %9.1f %9.1f %9.1f %9.3f %10.4f %s\n", A, r.overshoot, r.rise, r.settle, r.maxOut, r.noiseOut, r.stable ? "OK" : "KHONG");
  }
  printf("\nKiem tra angle step 0 -> 30 deg\n");
  for (float A : {15000.f, 30000.f, 50000.f, 80000.f}) {
    Result r = runRate(A, 0.020f, 20, 0, true, 30);
    printf("%-10.0f %9.1f %9.1f %9.1f %9.3f %10.4f %s\n", A, r.overshoot, r.rise, r.settle, r.maxOut, r.noiseOut, r.stable ? "OK" : "KHONG");
  }
  return 0;
}
