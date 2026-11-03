// Nội bộ của lõi bay (Flight::) — chỉ các file flight*.cpp, rate_loop.cpp, att_loop.cpp,
// calibration.cpp, autotune_ctl.cpp include file này.
//
//   flight.cpp        dữ liệu dùng chung giữa 2 core + begin()/service()/modeName()
//   rate_loop.cpp     CORE 1: ngắt DRDY, vòng rate 3,2 kHz (IRAM), task FFT notch động
//   att_loop.cpp      CORE 0: AHRS Mahony, vòng attitude 500 Hz (RC, chế độ bay, an toàn, điều hướng)
//   calibration.cpp   hiệu chuẩn gyro/accel/la bàn/compassmot, baro, ESC cal, thử motor, flow cal
//   autotune_ctl.cpp  AutoTune: điều phối theo công tắc, task nhận dạng/thiết kế, báo cáo
//
// Mọi biến ở đây được định nghĩa đúng 1 lần trong flight.cpp. Biến chỉ một module dùng
// thì để static trong module đó (không khai báo ở đây).
#pragma once
#include "flight.h"
#include "config.h"
#include "params.h"
#include "sensors.h"
#include "motors.h"
#include "filters.h"
#include "pid.h"
#include "altctl.h"
#include "mixer.h"
#include "navctl.h"
#include "dynnotch.h"
#include "blackbox.h"
#include "rangeflow.h"
#include "autofly.h"
#include "autotune.h"
#include "safety.h"
#include "missionstore.h"
#include "magcal.h"
#include <esp_heap_caps.h>
#include <esp_cpu.h>
#include <esp_timer.h>
#include <esp_task_wdt.h>
#include "fastmath.h"

namespace Flight {

// Tần số làm mượt setpoint RC: RC_SMOOTH_HZ > 0 thì dùng nguyên, = 0 thì tự động theo số gói RC/giây (att_loop đo)
FC_INLINE float rcSmoothNow() { float p = PRM(RC_SMOOTH_HZ); return p > 0 ? p : (gFc.rcSmoothHz > 0 ? gFc.rcSmoothHz : 40.0f); }

// ------------------------------------------------------------------
//  Trao đổi giữa 2 core (bảo vệ bằng spinlock, sao chép < 1 µs)
// ------------------------------------------------------------------
struct ImuShare {            // core 1 -> core 0 (cộng dồn giữa 2 lần đọc)
  Vec3 gSum, aSum;           // gyro (deg/s, FLU, đã bù bias, chưa lọc) và accel (g, đã hiệu chuẩn)
  float dtSum = 0; uint32_t n = 0;
};
struct Ctrl {                // core 0 -> core 1
  bool armed = false, fsLanding = false, pidOn = false, resetI = true;
  float rateSp[3] = {0, 0, 0};
  float throttle = 0;
  float comp = 1;            // bù điện áp pin
  float hover = 0.4f;        // ga treo (tuyến tính hóa lực đẩy cho PID)
  bool raw = false;          // compassmot: motor = ga cần trực tiếp, không PID
  uint32_t ms = 0;
};
extern ImuShare share;
extern Ctrl ctrl;
extern portMUX_TYPE shareMux, ctrlMux;

extern TaskHandle_t rateTask;
extern bool imuReady;
extern volatile uint32_t isrCount;
extern uint32_t odrHz;

// AHRS (core 0; hiệu chuẩn mức ngang đặt lại quaternion)
extern float q0, q1, q2, q3;

// Gyro bias / hiệu chuẩn (core 1 ghi, API hiệu chuẩn ở core 0 yêu cầu)
extern Vec3 gyroBias;
extern volatile float gyroCalTemp;     // nhiệt IMU lúc hiệu chuẩn gyro (cho bù trôi nhiệt)
extern volatile bool tcSaveReq;        // vòng bay yêu cầu lưu tham số (task hệ thống ghi flash)
extern volatile bool stillGnd;         // vòng attitude: chưa ARM, nằm yên (cho học bù nhiệt)
extern volatile bool gyroCalOk;
extern volatile bool reqGyroCal, reqLevelCal;
extern Vec3 accum; extern uint32_t accumN; extern float accumVar;
extern Vec3 accumPrev;

// ESC calibration
extern volatile bool escCalActive;
extern volatile float escCalValue;

// La bàn đã căn trục/hiệu chuẩn (FLU), cập nhật từ task hệ thống (core 0)
extern Vec3 magBody;
// Độ cao: yêu cầu từ processBaro/baroZero tới vòng attitude
extern volatile bool baroRezeroReq, altResetReq;
// Optical flow cal: 1 bắt đầu, 2 kết thúc, 3 hủy (từ web, xử lý trong vòng attitude)
extern volatile uint8_t flowCalCmd;

// AutoTune: ghi kích thích ở core 1, điều phối/nhận dạng ở core 0
extern float *atU, *atW;               // PSRAM
extern volatile int8_t atAxisReq;      // core 0 -> core 1: trục đang kích thích (-1 = không)
extern volatile uint32_t atRecN;       // số mẫu đã ghi
extern volatile bool atRecDone;
extern volatile float atAmpNow, atTpaAvg;
extern TaskHandle_t atTask;

// ------------------------------------------------------------------
//  Hàm tiện ích (inline)
// ------------------------------------------------------------------
// Xoay quanh Z theo bước 90°, sau đó lật 180° quanh trục X nếu flip
FC_INLINE Vec3 align(Vec3 v, int rot, bool flip) {
  Vec3 r = v;
  switch (rot & 3) {
    case 1: r.x = -v.y; r.y =  v.x; break;
    case 2: r.x = -v.x; r.y = -v.y; break;
    case 3: r.x =  v.y; r.y = -v.x; break;
    default: break;
  }
  if (flip) { r.y = -r.y; r.z = -r.z; }
  return r;
}
// Quy góc về [0, 360) / [-180, 180] KHÔNG dùng vòng lặp: trước đây `while (a >= 360) a -= 360` với a vô cực hoặc rất lớn
// (lỗi số học ở đâu đó) chạy mãi / hàng triệu vòng -> treo vòng attitude. NaN / vô cực -> 0.
static inline float wrap360(float a) {
  if (!(a > -1e7f && a < 1e7f)) return 0.0f;
  a -= 360.0f * floorf(a * (1.0f / 360.0f));
  return a >= 360.0f ? 0.0f : a;
}
static inline float wrap180(float a) { a = wrap360(a); return a > 180.0f ? a - 360.0f : a; }

// ------------------------------------------------------------------
//  Hàm giữa các module
// ------------------------------------------------------------------
void imuIsr();                                     // rate_loop.cpp (IRAM)
void rateLoop(void*);                              // rate_loop.cpp — task core 1
void dynLoop(void*);                               // rate_loop.cpp — task core 1, ưu tiên thấp
void attitudeLoop(void*);                          // att_loop.cpp  — task core 0
void calStep(const Vec3& gyroRaw, const Vec3& accRaw);   // calibration.cpp — gọi từ vòng rate khi đang hiệu chuẩn
void atLoop(void*);
// ---- Chịu lỗi khi một core treo ----
extern volatile bool core0Owns;                      // core 0 đã tiếp quản động cơ (vòng rate core 1 treo)
void mixCtrl(const Ctrl& c, const float out[3], Mix::Out& mo, float motorOut[4], float& comp);   // rate_loop.cpp
void loadRateConfig(Pid::RateConfig& c);             // rate_loop.cpp
// Bộ giám sát phần cứng (Task WDT) khi đang ARM: 2 "người dùng" — 0 = vòng rate (hoặc core 0 đang thay nó),
// 1 = vòng attitude (hoặc core 1 đang thay nó). Một người dùng không được nuôi 1,5 s (tức là core treo VÀ phần dự
// phòng cũng không chạy = cả 2 core hỏng) -> khởi động lại chip: motor dừng hẳn thay vì quay không kiểm soát.
void wdtFeed(int who);
void wdtArm(bool armed);                                // autotune_ctl.cpp — task core 0, ưu tiên thấp
// AutoTune điều phối (gọi từ vòng attitude 500 Hz)
void atuneStep(bool sw, const char* why);          // why = nullptr: đủ điều kiện đo
void atuneOnDisarm(bool sw);                       // DISARM: lưu (nếu xong + công tắc bật) hoặc hủy
bool atuneBusy();                                  // đang chạy (trạng thái 1..4) — cho activeMask

} // namespace Flight
