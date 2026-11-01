#pragma once
// Cảm biến khoảng cách (ToF) + optical flow: ước lượng độ cao so với mặt đất, vận tốc ngang từ flow,
// tự hiệu chuẩn hướng/dấu/hệ số/độ trễ của flow bằng gyro. Thuần C++: test/sim_rf.cpp, test/sim_flow.cpp
#include <math.h>
#include "fastmath.h"
#include <stdint.h>
#include <string.h>

namespace RF {


// ------------------------------------------------------------------
//  Độ cao so với mặt đất (AGL): accel (tích phân 2 lần, 500 Hz) + ToF (100 Hz, sai số ~2 cm)
//  * Tin ToF nhiều (w ~ 3 rad/s) vì ToF chính xác hơn baro hàng chục lần -> giữ độ cao cứng, không nhấp nhô.
//  * Mẫu lệch bất thường đơn lẻ (bụi, cỏ, tia phản xạ) bị bỏ.
//  * Lệch kéo dài cùng một mức (bay qua bàn, bậc thềm, mép tường) = BẬC ĐỊA HÌNH: dời ước lượng theo bậc và
//    báo cho bộ giữ độ cao dời mục tiêu cùng lượng -> máy giữ nguyên độ cao thật, không nhảy lên/xuống.
// ------------------------------------------------------------------
struct RfConfig {
  float w = 3.0f;          // độ tin ToF (rad/s)
  float stepGate = 0.25f;  // sai lệch tối thiểu coi là bất thường (m)
  int stepN = 6;           // số mẫu liên tiếp để xác nhận bậc địa hình (~60 ms ở 100 Hz)
  float timeout = 0.3f;    // không có mẫu tốt quá lâu -> không hợp lệ (s)
  float gap = 1.5f;        // mất mẫu ngắn hơn: bộ giữ độ cao vẫn dùng laser (tích phân accel lấp chỗ trống), không đổi sang baro
  float snapAge = 0.15f;   // mẫu đầu sau khoảng mất dài hơn: lấy lại theo laser, không xét bậc địa hình
};

struct RfEst {
  float alt = 0, vz = 0, bias = 0, acc = 0;
  float innovSd = 0.03f;
  bool init = false;
  float age = 1e9f;        // thời gian từ mẫu tốt gần nhất (s)
  float step = 0;          // tổng bậc địa hình chưa được bộ giữ độ cao lấy (m)
  uint32_t steps = 0, spikes = 0, snaps = 0;

  bool healthy(const RfConfig& c) const { return init && age < c.timeout; }
  bool bridging(const RfConfig& c) const { return init && age < c.gap; }   // còn lấp được khoảng mất mẫu

  void predict(float accUp, float dt) {
    age += dt;
    if (!init) return;
    acc = accUp - bias;
    alt += vz * dt + 0.5f * acc * dt * dt;
    vz += acc * dt;
    vz = clampf(vz, -20, 20);
  }
  // meas: AGL đo được (m, đã quy về phương thẳng đứng). vzHint/biasHint: từ bộ ước lượng baro khi khởi tạo lại.
  // steady: máy đang gần phẳng — chỉ khi đó mới nhận bậc địa hình (lúc nghiêng, lệch đo do tia xiên / trễ đo không
  // được thành "bậc" và cộng dồn vào mục tiêu độ cao).
  void update(const RfConfig& c, float meas, float dtm, float vzHint, float biasHint, bool steady = true) {
    if (!init || age > c.gap) {
      alt = meas; vz = vzHint; bias = biasHint; init = true; age = 0; pend_ = 0; innovSd = 0.03f;
      return;
    }
    float e = meas - alt;
    if (age > c.snapAge) {                  // vừa lấp một khoảng mất mẫu bằng accel: sửa sai số tích phân về laser
      alt = meas; vz += clampf(0.5f * e / age, -0.5f, 0.5f);
      pend_ = 0; age = 0; snaps++;
      return;
    }
    float gate = fmaxf(c.stepGate, 5.0f * innovSd);
    if (fabsf(e) > gate) {
      if (!steady) { pend_ = 0; return; }   // đang nghiêng: bỏ mẫu, không tích lũy bậc
      // cùng phía, cùng mức với các mẫu bất thường trước -> tích lũy để xác nhận bậc
      if (pend_ > 0 && e * pendE_ > 0 && fabsf(e - pendE_) < 0.15f + 0.1f * fabsf(pendE_)) {
        pendE_ += (e - pendE_) / (pend_ + 1); pend_++;
      } else { pend_ = 1; pendE_ = e; }
      if (pend_ >= c.stepN) {
        alt += pendE_; step += pendE_; steps++;
        pend_ = 0; age = 0;
      }
      return;                               // chưa xác nhận: coi là nhiễu, bỏ mẫu
    }
    if (pend_ > 0) { spikes++; pend_ = 0; }
    innovSd += (fabsf(e) * 1.2533f - innovSd) * clampf(dtm / 2.0f, 0.0f, 1.0f);
    innovSd = clampf(innovSd, 0.01f, 0.3f);
    float w = c.w, T = clampf(dtm, 0.002f, 0.1f);
    float k1 = clampf(3.0f * w * T, 0.0f, 0.6f), k2 = 3.0f * w * w * T, k3 = w * w * w * T;
    alt += k1 * e; vz += k2 * e; bias -= k3 * e;
    bias = clampf(bias, -2.0f, 2.0f);
    age = 0;
  }
  float takeStep() { float s = step; step = 0; return s; }

 private:
  int pend_ = 0; float pendE_ = 0;
};

// ------------------------------------------------------------------
//  Optical flow -> vận tốc thân máy
//  Quy ước: p, q = tốc độ quay roll/pitch (rad/s, roll + = nghiêng phải, pitch + = ngóc mũi).
//  Sau hiệu chuẩn, flowRate = M · flowThô sao cho khi CHỈ XOAY TẠI CHỖ thì flowRate = (p, q).
//  Hình học (camera nhìn xuống, khoảng cách theo trục camera d):
//     flowRate = (p, q) − (vy/d, −vx/d)   =>   vx = d·(flowQ − q),  vy = d·(p − flowP)
//  (vx tiến, vy sang phải, m/s, khung thân máy)
// ------------------------------------------------------------------
struct FlowMap { float m[4] = {0, 0, 0, 0}; };     // [0] p<-x, [1] p<-y, [2] q<-x, [3] q<-y

inline void flowRates(const FlowMap& M, float fx, float fy, float& fp, float& fq) {
  fp = M.m[0] * fx + M.m[1] * fy;
  fq = M.m[2] * fx + M.m[3] * fy;
}
inline void flowBodyVel(const FlowMap& M, float fx, float fy, float p, float q, float d, float& vx, float& vy) {
  float fp, fq; flowRates(M, fx, fy, fp, fq);
  vx = d * (fq - q);
  vy = d * (p - fp);
}

// ------------------------------------------------------------------
//  Tự hiệu chuẩn flow: cầm máy cách mặt sàn có hoa văn 0,3–1 m, lắc roll và pitch tại chỗ ~15 s.
//  Khi chỉ xoay, flow phải bằng tốc độ quay gyro -> bình phương tối thiểu tìm ma trận 2x2 M (gồm cả hướng lắp
//  0/90/180/270°, lật gương, hệ số) và độ trễ flow so với gyro (thử 0–50 ms, chọn sai số nhỏ nhất).
// ------------------------------------------------------------------
struct FlowCal {
  static constexpr int NL = 26;                 // độ trễ 0, 2, ..., 50 ms
  static constexpr float LAG_STEP = 0.002f;
  double sff[3] = {0, 0, 0};                    // Σ fx², fx·fy, fy²
  double swf[NL][4];                            // Σ p·fx, p·fy, q·fx, q·fy
  double sww[NL][2];                            // Σ p², q²
  uint32_t n = 0;
  float excite = 0;                             // độ lắc tích lũy (rad²/s²·mẫu) để hiện tiến độ

  FlowCal() { reset(); }
  void reset() { memset(sff, 0, sizeof(sff)); memset(swf, 0, sizeof(swf)); memset(sww, 0, sizeof(sww)); n = 0; excite = 0; }
  // pL, qL: tốc độ quay gyro trung bình trong cửa sổ của mẫu flow, trễ L*2 ms (L = 0..NL-1)
  void add(float fx, float fy, const float* pL, const float* qL) {
    sff[0] += fx * fx; sff[1] += fx * fy; sff[2] += fy * fy;
    for (int L = 0; L < NL; L++) {
      swf[L][0] += pL[L] * fx; swf[L][1] += pL[L] * fy; swf[L][2] += qL[L] * fx; swf[L][3] += qL[L] * fy;
      sww[L][0] += pL[L] * pL[L]; sww[L][1] += qL[L] * qL[L];
    }
    excite += pL[0] * pL[0] + qL[0] * qL[0];
    n++;
  }
  // Kết quả: M, độ trễ (s), độ khớp r² (0..1), độ lắc RMS (rad/s). Trả về false nếu dữ liệu không đủ/không tin được.
  bool solve(FlowMap& M, float& lagS, float& r2, float& rmsRate, const char*& why) const {
    rmsRate = n ? sqrtf(excite / n) : 0;
    if (n < 300) { why = "chưa đủ mẫu (cần >= 3 s dữ liệu flow tốt)"; return false; }
    if (rmsRate < 0.5f) { why = "lắc quá nhẹ (cần lắc roll và pitch ±20–30°)"; return false; }
    double det = sff[0] * sff[2] - sff[1] * sff[1];
    if (det <= 1e-12 * (sff[0] + sff[2]) * (sff[0] + sff[2]) + 1e-30) { why = "flow chỉ đổi theo một trục (lắc cả roll lẫn pitch)"; return false; }
    double i00 = sff[2] / det, i01 = -sff[1] / det, i11 = sff[0] / det;
    int best = -1; double bestRes = 1e300, bestTot = 1; double bm[4] = {0, 0, 0, 0};
    for (int L = 0; L < NL; L++) {
      double m0 = swf[L][0] * i00 + swf[L][1] * i01, m1 = swf[L][0] * i01 + swf[L][1] * i11;
      double m2 = swf[L][2] * i00 + swf[L][3] * i01, m3 = swf[L][2] * i01 + swf[L][3] * i11;
      double tot = sww[L][0] + sww[L][1];
      double res = tot - (m0 * swf[L][0] + m1 * swf[L][1] + m2 * swf[L][2] + m3 * swf[L][3]);
      if (res < bestRes) { bestRes = res; best = L; bestTot = tot; bm[0] = m0; bm[1] = m1; bm[2] = m2; bm[3] = m3; }
    }
    r2 = (float)(1.0 - bestRes / (bestTot > 0 ? bestTot : 1));
    lagS = best * LAG_STEP;
    for (int i = 0; i < 4; i++) M.m[i] = (float)bm[i];
    if (r2 < 0.6f) { why = "flow không khớp gyro (sàn trơn/thiếu sáng, hoặc máy bị dịch ngang khi lắc)"; return false; }
    float d = fabsf(M.m[0] * M.m[3] - M.m[1] * M.m[2]);
    if (d < 1e-8f) { why = "ma trận suy biến"; return false; }
    why = "";
    return true;
  }
};

// Lịch sử tốc độ quay roll/pitch mỗi 2 ms (vòng attitude 500 Hz) để lấy đúng đoạn gyro ứng với một mẫu flow
struct GyroHist {
  static constexpr int N = 64;                  // 128 ms
  float p[N] = {}, q[N] = {}; int w = 0;
  void push(float pp, float qq) { p[w & (N - 1)] = pp; q[w & (N - 1)] = qq; w++; }
  // trung bình 'win' mẫu, kết thúc cách hiện tại 'lag' mẫu
  void avg(int lag, int win, float& pa, float& qa) const {
    float sp = 0, sq = 0; if (win < 1) win = 1;
    for (int i = 0; i < win; i++) { int k = (w - 1 - lag - i) & (N - 1); sp += p[k]; sq += q[k]; }
    pa = sp / win; qa = sq / win;
  }
};

// Mô tả hướng lắp suy ra từ M (để hiện cho người dùng)
inline const char* flowMountText(const FlowMap& M) {
  float a = fabsf(M.m[0]) + fabsf(M.m[3]), b = fabsf(M.m[1]) + fabsf(M.m[2]);
  bool swap = b > a;
  float sp = swap ? M.m[1] : M.m[0], sq = swap ? M.m[2] : M.m[3];
  if (!swap) return sp > 0 ? (sq > 0 ? "X→roll, Y→pitch" : "X→roll, Y→-pitch") : (sq > 0 ? "X→-roll, Y→pitch" : "X→-roll, Y→-pitch");
  return sp > 0 ? (sq > 0 ? "Y→roll, X→pitch" : "Y→roll, X→-pitch") : (sq > 0 ? "Y→-roll, X→pitch" : "Y→-roll, X→-pitch");
}

}  // namespace RF
