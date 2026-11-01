#pragma once
// Mixer quad X: ưu tiên roll/pitch, yaw dùng phần dư, tính trong miền LỰC ĐẨY.
// Thuần C++ để chạy thử trên PC: test/sim_mixer.cpp
//
// Trước đây (đến 15/10/2026): co đều cả 3 trục khi vượt biên, và tính biên trong miền ga trước khi tuyến tính hóa
// lực đẩy. Hai hệ quả:
//   1. Lệnh yaw (thường lớn: máy lệch yaw 12–20 % trong blackbox 14/10) giành chỗ của roll/pitch -> máy nghiêng lệch
//      đúng lúc đánh lái mạnh / tăng ga hết.
//   2. Sau khi đổi sang lực đẩy, motor phía thấp có thể bị kẹp ở idle mà không ai biết -> mô-men thật lệch lệnh,
//      I vẫn tích (không được đánh dấu bão hòa).
// Bây giờ:
//   * Roll/pitch trước: tổng chênh lệch vượt dải [idle, max] thì co roll/pitch cùng tỉ lệ (giữ hướng nghiêng).
//   * Yaw: hệ số ky lớn nhất ∈ [0,1] mà dải motor vẫn vừa (ga tổng được dịch kiểu airmode). Tính đúng bằng ràng buộc
//     từng cặp motor (12 cặp, chỉ chia khi ràng buộc thật sự chặn).
//   * Bảo đảm yaw tối thiểu yawMin (MIX_YAW_MIN): khi roll/pitch chiếm hết, roll/pitch nhường lại để yaw còn yawMin
//     lệnh — không để máy xoay tự do khi lật / vọt ga liên tục.
//   * Mọi thứ trong miền lực đẩy T(x) = (1−e)x + e x²: biên tính đúng, không có kẹp ẩn. e = 0 -> giống miền ga.
//   * Trả về cờ bão hòa TỪNG TRỤC (bit 0 roll, 1 pitch, 2 yaw) cho anti-windup.
#include <stdint.h>
#include "fastmath.h"
#include "altctl.h"

namespace Mix {

struct Out {
  float mot[4];     // ga từng motor [idle, tmax]
  float k[3];       // tỉ lệ thực hiện được của lệnh từng trục (1 = đủ)
  uint8_t sat;      // bit trục bị cắt
};

// M: ma trận mixer (cột yaw đã nhân dấu MOT_YAW_REV), u: lệnh PID 3 trục (đơn vị ga, đã nhân bù pin)
// tb: ga tổng mong muốn (đã nhân bù pin), e: độ cong lực đẩy (0 = tuyến tính), sh: độ dốc lực đẩy tại ga treo
FC_INLINE void quad(const float M[4][3], const float u[3], float tb, float idle, float tmax, float e, float sh,
                    float yawMin, Out& o) {
  const float Lo = Alt::thrustOf(idle, e), Hi = Alt::thrustOf(tmax, e), avail = Hi - Lo;
  float a[4], b[4], amn = 1e9f, amx = -1e9f, bmn = 1e9f, bmx = -1e9f;
  for (int i = 0; i < 4; i++) {
    a[i] = sh * (u[0] * M[i][0] + u[1] * M[i][1]);
    b[i] = sh * u[2] * M[i][2];
    amn = FM::fmn(amn, a[i]); amx = FM::fmx(amx, a[i]);
    bmn = FM::fmn(bmn, b[i]); bmx = FM::fmx(bmx, b[i]);
  }
  float s = 1.0f;
  const float ra = amx - amn;
  if (ra > avail) s = avail / ra;
  // yaw: ràng buộc từng cặp (i, j): s·(a_i − a_j) + ky·(b_i − b_j) ≤ avail
  float ky = 1.0f;
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++) {
      const float db = b[i] - b[j];
      if (db > 1e-7f) { const float v = s * (a[i] - a[j]) + ky * db; if (v > avail) ky = (avail - s * (a[i] - a[j])) / db; }
    }
  if (ky < 0) ky = 0;
  if (ky < yawMin) {                       // nhường bớt roll/pitch cho yaw tối thiểu
    const float rb = bmx - bmn;
    ky = yawMin; if (ky * rb > avail) ky = avail / rb;
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) {
        const float da = a[i] - a[j];
        if (da > 1e-7f) { const float v = s * da + ky * (b[i] - b[j]); if (v > avail) s = (avail - ky * (b[i] - b[j])) / da; }
      }
    if (s < 0) s = 0;
  }
  o.k[0] = o.k[1] = s; o.k[2] = ky;
  o.sat = (s < 0.9999f ? 3 : 0) | (ky < 0.9999f ? 4 : 0);
  float m[4], mn = 1e9f, mx = -1e9f;
  for (int i = 0; i < 4; i++) { m[i] = s * a[i] + ky * b[i]; mn = FM::fmn(mn, m[i]); mx = FM::fmx(mx, m[i]); }
  // airmode: dịch ga tổng để cả 4 motor nằm trong dải (ưu tiên giữ tư thế hơn giữ đúng ga)
  const float T = FM::clamp(Alt::thrustOf(tb, e), Lo - mn, Hi - mx);
  const float inv2e = e >= 1e-3f ? 0.5f / e : 0.0f;
  for (int i = 0; i < 4; i++) o.mot[i] = FM::clamp(Alt::throttleOfInv(T + m[i], e, inv2e), idle, tmax);
}

}  // namespace Mix
