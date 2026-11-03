#pragma once
// Mission (waypoint), bay vòng (orbit), giữ hướng bay (cruise), bám theo người (follow-me), headless.
// Thuần C++ (test/sim_mission.cpp). Toạ độ khung đất N/E (m) so với gốc điều hướng; độ cao (m) so với home.
#include <math.h>
#include "fastmath.h"
#include <stdint.h>

namespace Mis {

inline float wrap180(float a) {                 // không vòng lặp (xem flight_int.h); NaN / vô cực -> 0
  if (!(a > -1e7f && a < 1e7f)) return 0.0f;
  a -= 360.0f * floorf(a * (1.0f / 360.0f));
  if (a >= 360.0f) a = 0.0f;
  return a > 180.0f ? a - 360.0f : a;
}

constexpr int MAXWP = 32;
struct Wp { double lat = 0, lon = 0; float alt = 10, holdS = 0; uint8_t act = 0; };   // act: 0 bay qua, 1 hạ cánh tại đây
struct Plan { Wp wp[MAXWP]; uint8_t n = 0; uint16_t ver = 0; };

// Lệnh ra chung cho mọi chế độ dẫn đường tự động
struct Cmd {
  float tgt[2] = {0, 0}, tgtVel[2] = {0, 0};   // mục tiêu ngang + vận tốc của mục tiêu
  float speed = 5;                              // tốc độ tối đa (m/s)
  bool altValid = false; float alt = 0;         // độ cao mục tiêu (m so với home) — nếu không, giữ AltHold theo cần
  bool land = false;                            // hạ cánh tại chỗ
  bool yawValid = false; float yaw = 0;         // hướng mũi mong muốn (độ, bắc thật)
  bool done = false;                            // kết thúc mission
};

// ------------------------------------------------------------------
class Runner {
 public:
  uint8_t idx = 0; uint8_t state = 0;           // 0 bay tới, 1 chờ tại điểm, 2 hạ cánh, 3 xong
  float holdT = 0;
  void start(uint8_t first = 0) { idx = first; state = 0; holdT = 0; }
  // wpNE: toạ độ N/E của waypoint idx (do nơi gọi đổi từ lat/lon), pos/alt: vị trí hiện tại
  Cmd update(const Plan& p, const float wpNE[2], const float pos[2], float alt, float radius, float speed, float dt) {
    Cmd c; c.speed = speed;
    if (idx >= p.n) { state = 3; c.done = true; c.tgt[0] = pos[0]; c.tgt[1] = pos[1]; return c; }
    const Wp& w = p.wp[idx];
    c.tgt[0] = wpNE[0]; c.tgt[1] = wpNE[1];
    float dn = wpNE[0] - pos[0], de = wpNE[1] - pos[1], d = sqrtf(dn * dn + de * de);
    c.altValid = true; c.alt = w.alt;
    if (d > 3.0f) { c.yawValid = true; c.yaw = atan2f(de, dn) * 57.29578f; }
    if (state == 0) {
      // leo/hạ trước nếu chênh độ cao lớn (an toàn vật cản), rồi mới bay ngang
      if (fabsf(w.alt - alt) > 4.0f && d > radius) { c.tgt[0] = pos[0]; c.tgt[1] = pos[1]; }
      if (d < radius && fabsf(w.alt - alt) < 1.0f) { state = w.act == 1 ? 2 : 1; holdT = 0; }
    }
    if (state == 1) {
      holdT += dt;
      if (holdT >= w.holdS) { idx++; state = idx >= p.n ? 3 : 0; }
    }
    if (state == 2) { c.land = true; c.altValid = false; }
    c.done = state == 3;
    return c;
  }
};

// ------------------------------------------------------------------
// Orbit: tâm cố định, góc tăng đều; cần roll đổi tốc độ (±), cần pitch đổi bán kính
class Orbit {
 public:
  float c[2] = {0, 0}, r = 5, th = 0, v = 2;
  void start(const float pos[2], float headingDeg, float radius, float speed) {
    float h = headingDeg * 0.01745329f;
    c[0] = pos[0] + radius * cosf(h); c[1] = pos[1] + radius * sinf(h);  // tâm ở trước mũi
    r = radius; v = speed;
    th = atan2f(pos[1] - c[1], pos[0] - c[0]);
  }
  Cmd update(float stickRoll, float stickPitch, float maxSpeed, float dt) {
    Cmd o;
    v = clampf(v + stickRoll * 2.0f * dt, -maxSpeed, maxSpeed);            // cần roll: nhanh/chậm/đổi chiều
    r = clampf(r - stickPitch * 2.0f * dt, 2.0f, 100.0f);                   // cần pitch tiến: thu nhỏ vòng
    th += v / r * dt;
    float ct = cosf(th), st = sinf(th);
    o.tgt[0] = c[0] + r * ct; o.tgt[1] = c[1] + r * st;
    o.tgtVel[0] = -v * st; o.tgtVel[1] = v * ct;                            // tiếp tuyến
    o.speed = fabsf(v) + 2;
    o.yawValid = true; o.yaw = atan2f(c[1] - o.tgt[1], c[0] - o.tgt[0]) * 57.29578f;   // mũi hướng vào tâm
    return o;
  }
};

// ------------------------------------------------------------------
// Cruise: giữ hướng mũi + tốc độ. Cần pitch đặt tốc độ (thả cần vẫn giữ), cần roll trượt ngang, cần yaw quay hướng.
class Cruise {
 public:
  float tgt[2] = {0, 0}, v = 0;
  void start(const float pos[2]) { tgt[0] = pos[0]; tgt[1] = pos[1]; v = 0; }
  Cmd update(const float pos[2], float headingDeg, float stickFwd, float stickRight, float maxSpeed, float dt) {
    Cmd o;
    if (fabsf(stickFwd) > 0.1f) v = clampf(stickFwd * maxSpeed, -maxSpeed * 0.5f, maxSpeed);
    float h = headingDeg * 0.01745329f, ch = cosf(h), sh = sinf(h);
    float side = fabsf(stickRight) > 0.1f ? stickRight * 0.5f * maxSpeed : 0;
    float vn = v * ch - side * sh, ve = v * sh + side * ch;
    tgt[0] += vn * dt; tgt[1] += ve * dt;
    // mục tiêu không chạy xa quá 5 m so với máy (gió ngược mạnh)
    float dn = tgt[0] - pos[0], de = tgt[1] - pos[1], d = sqrtf(dn * dn + de * de);
    if (d > 5) { tgt[0] = pos[0] + dn / d * 5; tgt[1] = pos[1] + de / d * 5; }
    o.tgt[0] = tgt[0]; o.tgt[1] = tgt[1]; o.tgtVel[0] = vn; o.tgtVel[1] = ve; o.speed = maxSpeed + 1;
    return o;
  }
};

// ------------------------------------------------------------------
// Follow-me: đứng sau người theo hướng di chuyển (đứng yên thì giữ phía hiện tại), mũi hướng vào người
class Follow {
 public:
  float side[2] = {1, 0};
  Cmd update(const float pos[2], const float person[2], const float personVel[2], float dist, float alt, float maxSpeed) {
    Cmd o;
    float vs = sqrtf(personVel[0] * personVel[0] + personVel[1] * personVel[1]);
    if (vs > 0.7f) { side[0] = -personVel[0] / vs; side[1] = -personVel[1] / vs; }          // đứng phía sau
    else {
      float dn = pos[0] - person[0], de = pos[1] - person[1], d = sqrtf(dn * dn + de * de);
      if (d > 1) { side[0] = dn / d; side[1] = de / d; }
    }
    o.tgt[0] = person[0] + side[0] * dist; o.tgt[1] = person[1] + side[1] * dist;
    o.tgtVel[0] = personVel[0]; o.tgtVel[1] = personVel[1];
    o.speed = maxSpeed; o.altValid = true; o.alt = alt;
    o.yawValid = true; o.yaw = atan2f(person[1] - pos[1], person[0] - pos[0]) * 57.29578f;
    return o;
  }
};

// Headless: cần điều khiển theo hướng lúc ARM, không theo mũi. fwd/right theo khung lúc ARM -> khung thân hiện tại.
inline void headless(float& fwd, float& right, float yawDeg, float armYawDeg) {
  float d = wrap180(yawDeg - armYawDeg) * 0.01745329f, c = cosf(d), s = sinf(d);
  float f = fwd * c + right * s, r = -fwd * s + right * c;
  fwd = f; right = r;
}

}  // namespace Mis
