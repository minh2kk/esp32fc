#pragma once
// Tự cất cánh / tự hạ cánh (công tắc AUTO). Thuần C++: test/sim_takeoff.cpp
//
//  Gạt AUTO lên khi đã ARM, máy còn trên đất:
//    SPOOL  tăng ga êm từ không tải tới gần ga treo, rồi tăng chậm cho tới khi máy NHẤC LÊN thật
//           (laser thấy cao thêm, hoặc vận tốc / gia tốc đứng dương). Không nhấc được -> hủy, DISARM.
//    CLIMB  bộ giữ độ cao nhận quyền ngay lúc nhấc (ga lúc đó = ga khởi đầu, không giật); mục tiêu leo theo
//           biên dạng gia tốc – vận tốc – giảm tốc (TKOF_SPD) và dừng đúng TKOF_ALT so với mặt đất, không vọt.
//    HOLD   treo tại chỗ (PosHold nếu có GPS hoặc flow). Cần ga phải về giữa thì mới nhận lệnh leo/hạ.
//  Gạt AUTO xuống khi đang bay:
//    LAND   hạ LAND_SPD, dưới LAND_SLOW_ALT chậm dần về LAND_SLOW, dưới LAND_FIN_ALT (chỉ khi có laser) còn
//           LAND_FIN_SPD -> chạm đất nhẹ. Đẩy cần ga lên trên 70% hoặc gạt AUTO lên lại = hủy hạ, treo.
//    TOUCH  phát hiện chạm đất (đang ra lệnh hạ mà không còn hạ; có laser thì phải sát đất) -> giảm ga về
//           không tải trong 0,4 s -> yêu cầu DISARM. Không nảy, không lật.
#include <math.h>
#include "fastmath.h"
#include <stdint.h>

namespace AutoFly {


enum State : uint8_t { AF_IDLE = 0, AF_SPOOL = 1, AF_CLIMB = 2, AF_HOLD = 3, AF_LAND = 4, AF_TOUCH = 5 };

struct Config {
  float toAlt = 1.0f;        // độ cao cất cánh so với mặt đất (m)
  float toSpd = 0.6f;        // tốc độ leo tối đa (m/s)
  float toAcc = 0.8f;        // gia tốc / giảm tốc của biên dạng leo (m/s²)
  float spoolT = 1.0f;       // thời gian tăng ga từ không tải tới 85% ga treo (s)
  float liftMax = 1.5f;      // ga tối đa khi chờ nhấc = liftMax × ga treo
  float liftTimeout = 4.0f;  // quá thời gian không nhấc lên được -> hủy (s)
  float landSpd = 0.8f, landSlow = 0.3f, slowAlt = 1.5f;
  float finSpd = 0.2f, finAlt = 0.35f;
  float tmax = 0.9f;
};

struct In {
  float alt, vz, acc;        // độ cao bộ giữ đang dùng (laser sát đất / baro), vận tốc, gia tốc đứng (m/s²)
  float agl;                 // độ cao so với đất theo laser (m), < 0 = không có
  float hover, idle;         // ga treo, ga không tải
  float thrStick;            // cần ga 0..1
  float holdThr;             // ga bộ giữ độ cao vừa ra (vòng trước)
  float tiltDeg;
  float dt;
};

struct Out {
  bool active = false;       // đang điều khiển
  bool direct = false;       // true: dùng thr trực tiếp (SPOOL/TOUCH), false: dùng bộ giữ độ cao
  float thr = 0;             // ga trực tiếp
  bool engageHold = false;   // vừa nhấc lên: bật bộ giữ độ cao với ga = thr
  bool pilotAlt = false;     // HOLD đã bắt cần: bộ giữ dùng cần ga như AltHold thường (điểm giữa 0,5)
  float climb = 0;           // lệnh tốc độ leo (m/s) khi !pilotAlt
  float targetCap = 1e9f;    // mục tiêu độ cao không vượt quá (m, cùng hệ alt)
  bool resetI = false;       // còn trên đất: xóa I của PID tư thế
  bool disarm = false;       // yêu cầu DISARM (chạm đất xong / hủy cất cánh)
  const char* msg = nullptr; // thông báo sự kiện (một lần)
  uint8_t msgSev = 0;
};

class Pilot {
 public:
  uint8_t state = AF_IDLE;
  float tgt = 0;             // độ cao mục tiêu cất cánh (hệ alt)
  float gnd = 0;             // độ cao mặt đất lúc bắt đầu (hệ alt)
  float t = 0, thr = 0;
  bool captured = false;     // cần ga đã về giữa sau khi cất cánh
  float liftT = 0, touchT = 0, accF = 0, climbCmd = 0;
  bool usedRf = false, descSeen = false;
  float landT = 0;

  bool active() const { return state != AF_IDLE; }
  void stop() { state = AF_IDLE; }
  // Dời hệ độ cao (đổi nguồn laser/baro, bậc địa hình)
  void shift(float d) { tgt += d; gnd += d; }

  void startTakeoff(const In& in, const Config& c) {
    state = AF_SPOOL; t = 0; thr = in.idle; liftT = 0; accF = 0; captured = false;
    gnd = in.alt; tgt = in.alt + c.toAlt; usedRf = in.agl >= 0;
  }
  void startHold() { state = AF_HOLD; captured = false; }
  void abortSpool() { state = AF_TOUCH; touchT = 0; }          // còn trên đất: giảm ga về không tải rồi DISARM
  void startLand() { state = AF_LAND; touchT = 0; landT = 0; descSeen = false; }

  Out update(const In& in, const Config& c) {
    Out o; o.active = state != AF_IDLE;
    t += in.dt;
    switch (state) {
      case AF_IDLE: break;

      case AF_SPOOL: {
        o.direct = true; o.resetI = true;
        float h = fmaxf(in.hover, 0.1f), a = 0.85f * h;
        float r1 = (a - in.idle) / fmaxf(c.spoolT, 0.2f);          // nhanh tới 85% ga treo
        float r2 = 0.3f * h;                                       // rồi chậm: +30% ga treo mỗi giây
        thr += (thr < a ? r1 : r2) * in.dt;
        thr = fminf(thr, fminf(c.liftMax * h, c.tmax));
        accF += (in.acc - accF) * clampf(in.dt / 0.05f, 0, 1);
        // nhấc lên: laser thấy cao thêm 4 cm và đang lên; không có laser thì baro/accel phải rõ ràng.
        // Chỉ xét khi ga đã >= 65% ga treo (ga thấp hơn không thể nhấc nổi máy -> bỏ nhiễu ước lượng lúc đứng yên)
        bool rfLift = in.agl >= 0 && in.alt > gnd + 0.04f && in.vz > 0.08f;
        bool lift = thr >= 0.65f * h && (rfLift || (in.agl < 0 && (in.vz > 0.3f || in.alt > gnd + 0.3f)) || (accF > 0.8f && thr > 0.9f * h));
        liftT = lift ? liftT + in.dt : 0;
        if (in.tiltDeg > 30.0f) { state = AF_TOUCH; touchT = 0; o.msg = "AUTO: máy nghiêng > 30° khi cất cánh — hủy"; o.msgSev = 2; break; }
        if (liftT > 0.04f) {
          state = AF_CLIMB; o.direct = false; o.engageHold = true; o.thr = thr; climbCmd = 0;
          o.msg = "AUTO: đã nhấc khỏi mặt đất — leo"; o.msgSev = 0;
          break;
        }
        if (t > c.spoolT + c.liftTimeout) {
          state = AF_TOUCH; touchT = 0;
          o.msg = "AUTO: không nhấc lên được (ga treo ALT_HOVER quá thấp? pin yếu?) — hủy cất cánh"; o.msgSev = 2;
        }
        o.thr = thr;
        break;
      }

      case AF_CLIMB: {
        // biên dạng: v = min(vmax, sqrt(2·a·quãng còn lại)); tăng tốc giới hạn bởi climbAcc của bộ giữ
        float rem = tgt - in.alt;
        float v = fminf(c.toSpd, sqrtf(2.0f * c.toAcc * fmaxf(rem, 0.0f)));
        climbCmd = fminf(v, climbCmd + c.toAcc * in.dt);
        o.climb = climbCmd; o.targetCap = tgt;
        if (rem < 0.03f || (rem < 0.15f && in.vz < 0.05f)) {
          state = AF_HOLD; captured = false; o.climb = 0;
          o.msg = "AUTO: đã lên độ cao cất cánh — treo. Đưa cần ga về giữa để điều khiển độ cao"; o.msgSev = 0;
        }
        break;
      }

      case AF_HOLD: {
        if (!captured && fabsf(in.thrStick - 0.5f) < 0.08f) { captured = true; o.msg = "AUTO: đã nhận cần ga (giữa = giữ độ cao)"; }
        o.pilotAlt = captured; o.climb = 0;
        break;
      }

      case AF_LAND: {
        if (in.thrStick > 0.7f) {                         // phi công đẩy ga: hủy hạ
          state = AF_HOLD; captured = false;
          o.msg = "AUTO: hủy hạ cánh (cần ga > 70%) — treo. Đưa cần ga về giữa để điều khiển"; o.msgSev = 1;
          break;
        }
        bool rf = in.agl >= 0;
        float h = rf ? in.agl : in.alt - gnd;               // không có laser: theo baro so với điểm ARM
        float sp;
        if (rf && h < c.finAlt) sp = c.finSpd;
        else if (h < c.slowAlt) sp = c.landSlow + (c.landSpd - c.landSlow) * clampf((h - (rf ? c.finAlt : 0.0f)) / fmaxf(c.slowAlt, 0.1f), 0, 1);
        else sp = c.landSpd;
        if (!rf && h < c.slowAlt + 1.0f) sp = fminf(sp, c.landSlow);   // baro trôi: hạ chậm sớm hơn
        o.climb = -sp;
        landT += in.dt;
        if (in.vz < -0.5f * sp) descSeen = true;
        // chạm đất: đang ra lệnh hạ mà không còn hạ được, ga bộ giữ đã giảm dưới ga treo
        bool stopped = in.vz > -0.06f && in.holdThr < in.hover * 0.95f;
        bool near = !rf || h < c.finAlt * 0.6f + 0.05f;
        touchT = (stopped && near && descSeen && landT > 1.0f) ? touchT + in.dt : 0;
        if (touchT > (rf ? 0.3f : 0.7f)) {
          state = AF_TOUCH; touchT = 0; thr = in.holdThr;
          o.msg = "AUTO: chạm đất — tắt động cơ"; o.msgSev = 0;
        }
        break;
      }

      case AF_TOUCH: {
        o.direct = true; o.resetI = true;
        touchT += in.dt;
        if (in.vz < -0.35f && thr > in.idle + 0.02f) {        // đang rơi = chưa chạm đất thật -> hạ tiếp bằng bộ giữ
          state = AF_LAND; landT = 0; descSeen = false; touchT = 0; o.direct = false; o.engageHold = true; o.thr = thr; o.resetI = false;
          o.msg = "AUTO: chưa chạm đất thật (đang rơi) — tiếp tục hạ"; o.msgSev = 1;
          break;
        }
        thr = fmaxf(in.idle, thr - (fmaxf(in.hover, 0.1f) / 0.4f) * in.dt);   // về không tải trong 0,4 s
        o.thr = thr;
        if (thr <= in.idle + 1e-4f && touchT > 0.2f) { o.disarm = true; state = AF_IDLE; }
        break;
      }
    }
    o.active = state != AF_IDLE || o.disarm;
    return o;
  }
};

}  // namespace AutoFly
