// SITL: chạy CHÍNH code bay (src/rate_loop.cpp, att_loop.cpp, flight.cpp, calibration.cpp, autotune_ctl.cpp,
// params.cpp) trên PC, với mô hình quad 6 bậc tự do, gió, cảm biến có nhiễu (IMU, baro, la bàn, GPS), tay điều khiển ảo.
// Task FreeRTOS chạy lần lượt theo đồng hồ ảo (xác định, lặp lại được): mỗi mẫu IMU 3,2 kHz -> ngắt DRDY -> vòng rate;
// vòng attitude mỗi 2 ms; FFT notch động, AutoTune như trên mạch.
//
//   g++ -O2 -std=c++17 -pthread -Itest/sitl/shim -Isrc test/sitl/sitl.cpp src/flight.cpp src/rate_loop.cpp \
//       src/att_loop.cpp src/calibration.cpp src/autotune_ctl.cpp src/params.cpp -o sitl
//   ./sitl <kịch bản>      (không có tham số: liệt kê kịch bản)   — chạy tất cả: test/sitl/run.sh
#include <Arduino.h>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <functional>
#include <array>
#include <unistd.h>
#include "state.h"
#include "params.h"
#include "sensors.h"
#include "motors.h"
#include "blackbox.h"
#include "missionstore.h"
#include "flight.h"
#include "cpuprof.h"

// ============================ trạng thái dùng chung (như main.cpp) ============================
ImuData gImu; AttData gAtt; BaroData gBaro; MagData gMag; GpsData gGps; RangeFlowData gRf; RcData gRc; BattData gBatt;
FcData gFc; CalData gCal; MotorTest gMotorTest;
portMUX_TYPE gRcMux = 0, gGpsMux = 0, gRfMux = 0;

static uint64_t simUs = 0;
uint64_t sitlNowUs() { return simUs; }
static bool quiet = false;
static std::vector<std::string> msgs;
void msgPush(uint8_t sev, const char* fmt, ...) {
  char b[200]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  msgs.push_back(b);
  if (!quiet) printf("  %7.2f s [%c] %s\n", simUs * 1e-6, sev == 0 ? 'I' : sev == 1 ? 'W' : 'E', b);
}

// ============================ bộ lập lịch task (đồng hồ ảo) ============================
struct Task {
  std::string name; TaskFunction_t fn; void* arg; int prio;
  std::condition_variable cv; bool run = false;
  enum { READY, WAIT_TIME, WAIT_NOTIFY } st = READY;
  uint64_t wake = 0; uint32_t notify = 0; bool started = false;
};
static std::vector<Task*> tasks;
static std::mutex mx;
static std::condition_variable cvMain;
static Task* cur = nullptr;
static thread_local Task* self = nullptr;

static void yieldToSim() {                               // gọi trong task: trả quyền, chờ tới lượt
  std::unique_lock<std::mutex> lk(mx);
  self->run = false; cur = nullptr; cvMain.notify_all();
  self->cv.wait(lk, [] { return self->run; });
}
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char* name, uint32_t, void* arg, UBaseType_t prio, TaskHandle_t* h, int) {
  Task* t = new Task; t->name = name; t->fn = fn; t->arg = arg; t->prio = prio;
  tasks.push_back(t);
  std::sort(tasks.begin(), tasks.end(), [](Task* a, Task* b) { return a->prio > b->prio; });
  if (h) *h = t;
  std::thread([t] {
    self = t;
    { std::unique_lock<std::mutex> lk(mx); t->cv.wait(lk, [t] { return t->run; }); }
    t->fn(t->arg);
  }).detach();
  return pdPASS;
}
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t timeout) {
  if (self->notify == 0) {
    self->st = Task::WAIT_NOTIFY; self->wake = timeout == portMAX_DELAY ? UINT64_MAX : simUs + (uint64_t)timeout * 1000;
    yieldToSim();
  }
  uint32_t v = self->notify; if (clear) self->notify = 0; else if (v) self->notify--;
  return v;
}
void vTaskNotifyGiveFromISR(TaskHandle_t h, BaseType_t* woken) { if (h) ((Task*)h)->notify++; if (woken) *woken = pdTRUE; }
BaseType_t xTaskNotifyGive(TaskHandle_t h) { if (h) ((Task*)h)->notify++; return pdPASS; }
void vTaskDelay(TickType_t t) { self->st = Task::WAIT_TIME; self->wake = simUs + (uint64_t)(t ? t : 1) * 1000; yieldToSim(); }
void vTaskDelayUntil(TickType_t* last, TickType_t inc) {
  *last += inc; uint64_t w = (uint64_t)*last * 1000;
  if (w <= simUs) { *last = (TickType_t)(simUs / 1000); w = simUs + 1; }    // trễ hạn: chạy ngay ở bước sau
  self->st = Task::WAIT_TIME; self->wake = w; yieldToSim();
}
static void (*imuIsrFn)() = nullptr;
void attachInterrupt(int, void (*isr)(), int) { imuIsrFn = isr; }

static std::string sitlFrozen;                           // tên task "treo" (kịch bản core treo): không bao giờ chạy lại
static bool ready(Task* t) {
  if (!sitlFrozen.empty() && t->name == sitlFrozen) return false;
  if (t->st == Task::READY) return true;
  if (t->st == Task::WAIT_NOTIFY) return t->notify > 0 || simUs >= t->wake;
  return simUs >= t->wake;
}
static void runReady() {                                 // chạy mọi task sẵn sàng (ưu tiên cao trước) tới khi tất cả chờ
  for (int guard = 0; guard < 1000; guard++) {
    Task* t = nullptr;
    for (Task* x : tasks) if (ready(x)) { t = x; break; }
    if (!t) return;
    std::unique_lock<std::mutex> lk(mx);
    t->st = Task::READY; t->run = true; cur = t; t->cv.notify_all();
    cvMain.wait(lk, [] { return cur == nullptr; });
  }
  fprintf(stderr, "SITL: task không chịu chờ\n"); _exit(3);
}

// ============================ phần cứng giả ============================
static int16_t imuA[3], imuG[3], imuT = 0;
namespace Icm45686 {
  volatile uint32_t drdyCount = 0; uint32_t spiHz = 20000000; int8_t lpfBoot[2] = {0, 0}, lpfNow[2] = {1, 2};
  bool begin(uint32_t, uint8_t g, uint8_t a) { lpfNow[0] = g; lpfNow[1] = a; return true; }
  bool read(int16_t a[3], int16_t g[3], int16_t& t) { memcpy(a, imuA, 6); memcpy(g, imuG, 6); t = imuT; return true; }
  uint8_t whoAmI() { return 0xE9; }
}
static float motCmd[4] = {0, 0, 0, 0}; static bool motSpin = false;
namespace Motors {
  void begin(uint8_t) {}
  void write(const float out[4], bool spinning, bool) { for (int i = 0; i < 4; i++) motCmd[i] = spinning ? out[i] : 0; motSpin = spinning; }
  bool mapValid() { return true; } bool fastLedc() { return true; } void writeRaw(float) {}
  uint8_t proto() { return DSHOT300; } const char* protoName() { return "DShot300"; }
}
namespace Blackbox {
  bool wantLog() { return false; } uint8_t divider() { return 2; } void sessionStart(uint32_t, uint8_t) {} void sessionEnd() {}
  void log(const int32_t*) {} bool busy() { return false; } void abortSave() {}
  void qStart(uint32_t, uint8_t) {} void qFrame(const int32_t*) {} void qEnd() {}
}
namespace MissionStore {
  uint8_t count() { return 0; } uint16_t version() { return 0; } void get(Mis::Plan& p) { p = Mis::Plan(); }
  bool getFollow(double&, double&, float&, float&, uint32_t&) { return false; }
}
namespace CpuProf {
  volatile float atUs[AT_N]; static double atTot[AT_N]; static double atLoops = 0;
  void atPublish(const uint32_t* c, uint32_t n) { for (int k = 0; k < AT_N; k++) atTot[k] += c[k]; atLoops += n; }
}

// ============================ mô hình quad ============================
static uint32_t rng = 12345;
static float nrm() { float s = 0; for (int i = 0; i < 6; i++) { rng = rng * 1664525u + 1013904223u; s += (rng >> 8) / 16777216.0f; } return s - 3.0f; }  // ~N(0, 0.7)
struct Quad {
  // hằng số: ~550 g, khung 5" (tay đòn 0,12 m), lực đẩy tối đa 5 N/motor, lực đẩy cong (expo 0,5), motor trễ 30 ms
  double m = 0.55, L = 0.12 * 0.7071, Ixx = 0.0030, Iyy = 0.0030, Izz = 0.0050, kq = 0.016, Tmax = 5.0, expo = 0.5, tauM = 0.03, drag = 0.25;
  double p[3] = {0, 0, 0}, v[3] = {0, 0, 0};                   // NED (m, m/s)
  double q[4] = {1, 0, 0, 0};                                   // thân FRD -> NED
  double w[3] = {0, 0, 0};                                      // rad/s thân FRD
  double mot[4] = {0, 0, 0, 0};
  double aNed[3] = {0, 0, 0};
  bool ground = true;
  void R(double r[3][3]) const {
    double a = q[0], b = q[1], c = q[2], d = q[3];
    r[0][0] = a*a + b*b - c*c - d*d; r[0][1] = 2*(b*c - a*d); r[0][2] = 2*(b*d + a*c);
    r[1][0] = 2*(b*c + a*d); r[1][1] = a*a - b*b + c*c - d*d; r[1][2] = 2*(c*d - a*b);
    r[2][0] = 2*(b*d - a*c); r[2][1] = 2*(c*d + a*b); r[2][2] = a*a - b*b - c*c + d*d;
  }
  void euler(double& roll, double& pitch, double& yaw) const {
    double r[3][3]; R(r); roll = atan2(r[2][1], r[2][2]); pitch = -asin(std::max(-1.0, std::min(1.0, r[2][0]))); yaw = atan2(r[1][0], r[0][0]);
  }
  void step(double dt, const double wind[3]) {
    static const double MX[4][3] = {{+1, +1, +1}, {-1, +1, -1}, {-1, -1, +1}, {+1, -1, -1}};   // roll, pitch, yaw (giống mixer)
    double T[4], Ts = 0, tr = 0, tp = 0, ty = 0;
    for (int i = 0; i < 4; i++) {
      mot[i] += (std::max(0.0, std::min(1.0, (double)motCmd[i])) - mot[i]) * dt / tauM;
      double u = mot[i]; T[i] = Tmax * ((1 - expo) * u + expo * u * u); Ts += T[i];
      tr += L * MX[i][0] * T[i]; tp += L * MX[i][1] * T[i]; ty += kq * MX[i][2] * T[i];
    }
    // lực: lực đẩy theo -z thân, trọng lực, cản gió theo vận tốc tương đối
    double r[3][3]; R(r);
    double F[3];
    for (int k = 0; k < 3; k++) F[k] = -Ts * r[k][2] - drag * (v[k] - wind[k]);
    F[2] += m * 9.80665;
    for (int k = 0; k < 3; k++) aNed[k] = F[k] / m;
    // mô men (FRD: roll quanh x, pitch quanh y = ngóc mũi dương, yaw quanh z = quay phải dương) + cản quay nhỏ
    double M[3] = {tr - 0.002 * w[0], tp - 0.002 * w[1], ty - 0.004 * w[2]};
    double I[3] = {Ixx, Iyy, Izz};
    double gyro[3] = {(I[1] - I[2]) * w[1] * w[2], (I[2] - I[0]) * w[2] * w[0], (I[0] - I[1]) * w[0] * w[1]};
    for (int k = 0; k < 3; k++) w[k] += (M[k] + gyro[k]) / I[k] * dt;
    double p0[2] = {p[0], p[1]};
    for (int k = 0; k < 3; k++) { v[k] += aNed[k] * dt; p[k] += v[k] * dt; }
    // đất: không xuyên xuống, ma sát giữ đứng yên khi lực đẩy < trọng lượng
    if (p[2] >= 0) {
      if (v[2] > 3.0) crashV = std::max(crashV, v[2]);
      p[2] = 0;
      if (v[2] > 0 || Ts < m * 9.80665 * 0.98) {
        v[0] = v[1] = v[2] = 0; ground = true; p[0] = p0[0]; p[1] = p0[1];
        double ro, pi, ya; euler(ro, pi, ya);
        if (fabs(ro) > 1.0 || fabs(pi) > 1.0) tipped = true;
        w[0] *= 0.5; w[1] *= 0.5; w[2] *= 0.8;
        // nằm phẳng lại
        setEuler(ro * 0.98, pi * 0.98, ya);
        for (int k = 0; k < 3; k++) aNed[k] = k == 2 ? 0 : 0;
      }
    } else ground = false;
    // tích phân quaternion
    double a = q[0], b = q[1], c = q[2], d = q[3], h = 0.5 * dt;
    q[0] += h * (-b * w[0] - c * w[1] - d * w[2]); q[1] += h * (a * w[0] + c * w[2] - d * w[1]);
    q[2] += h * (a * w[1] - b * w[2] + d * w[0]); q[3] += h * (a * w[2] + b * w[1] - c * w[0]);
    double n = sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]); for (double& x : q) x /= n;
  }
  void setEuler(double ro, double pi, double ya) {
    double cr = cos(ro / 2), sr = sin(ro / 2), cp = cos(pi / 2), sp = sin(pi / 2), cy = cos(ya / 2), sy = sin(ya / 2);
    q[0] = cr*cp*cy + sr*sp*sy; q[1] = sr*cp*cy - cr*sp*sy; q[2] = cr*sp*cy + sr*cp*sy; q[3] = cr*cp*sy - sr*sp*cy;
  }
  double crashV = 0; bool tipped = false;
};

// ============================ kịch bản ============================
struct Rc { int roll = 1500, pitch = 1500, thr = 1000, yaw = 1500; bool arm = false, alt = false, pos = false, rth = false, aut = false, link = true; };
static double gpsGlitchN = 0, gpsBadSd = 0, gpsBadHacc = 0;   // GPS kém (dưới tán cây): nhiễu thêm (m) + hAcc báo   // m, cộng vào vị trí GPS (kịch bản GPS nhảy)
static double angJit = 0;      // ° RMS phần 3–20 Hz của góc mục tiêu khi giữ vị trí
static double baroErr = 0;      // m, sai số baro
static double accErrZ = 0;      // g, lệch accel trục z (rung làm sai ước lượng độ cao, như blackbox 14/10)
// laser (MT-01P): 50 Hz, trễ 20 ms, nhiễu 1 cm, lắp cao 5 cm; mất mẫu khi nghiêng hơn rfDropDeg (sàn tối / bóng: tia xiên không về)
static bool rfSim = false; static double rfDropDeg = 90, rfStick = 1.3;   // rfStick: thời gian giữ mỗi cú đánh lái (s)
static double battCell = 12.4 / 3;  // V/cell (kịch bản pin cạn)
static double baroDynK = 0;     // m/(m/s)²: baro báo thấp đi khi bay ngang (áp động / luồng gió quanh vỏ)
struct Scn {
  const char* name; const char* desc; double T;
  double wind[3];
  std::function<void(double, Rc&)> script;
  std::function<bool(FILE*)> check;
};

static Quad Q;
// Phi công ảo cất cánh tay ở ANGLE: ga theo sai số độ cao (như người bay), tới khi bật ALTHOLD thì giữ nguyên cần ga
static int pilotThr(double tgt) {
  static double u = 0.40;
  double alt = -Q.p[2], vz = -Q.v[2];
  double cmd = 0.42 + 0.12 * (tgt - alt) - 0.15 * vz;
  u += (std::max(0.30, std::min(0.62, cmd)) - u) * 0.002;          // tay người chậm (~0,15 s)
  return (int)lround(1000 + u * 1000);
}
static double wind[3] = {0, 0, 0};
static double homeN = 0, homeE = 0;
// số liệu thu thập
struct Stat { double s2 = 0, mx = 0; int n = 0; void add(double e) { s2 += e * e; n++; mx = std::max(mx, fabs(e)); } double rms() const { return n ? sqrt(s2 / n) : 0; } };

int main(int argc, char** argv) {
  std::vector<Scn> S;
  auto altOf = [] { return -Q.p[2]; };
  static Stat holdAlt, holdPos, tilt; static double rfRef = 0; static double maxAlt = 0, landedAt = -1, disarmAt = -1, armAt = -1, takeoffAt = -1, firstTouch = -1;
  static double brakeStop = 0; static double brakeStart[2] = {0, 0}; static bool brakeArmed = false;
  // 1) cất cánh tay + AltHold + POSHOLD có gió + gạt cần rồi thả (phanh) + RTH + tự hạ + DISARM
  S.push_back({"poshold_rth", "ARM -> leo bằng AltHold tới ~3 m -> POSHOLD trong gió 3 m/s (giật) -> bay tới 3 s rồi thả cần -> RTH về home, hạ, tự DISARM", 140, {3, 1, 0},
    [&](double t, Rc& rc) {
      static int hold = 0;
      rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold;
      rc.pos = t > 20; rc.pitch = (t > 50 && t < 53) ? 1800 : 1500;   // bay tới (mũi hướng bắc nhẹ)
      rc.rth = t > 70;
    },
    [&](FILE* o) {
      fprintf(o, "  giữ độ cao (12–20 s): RMS %.2f m, lớn nhất %.2f m\n", holdAlt.rms(), holdAlt.mx);
      fprintf(o, "  giữ vị trí trong gió (30–50 s): RMS %.2f m, xa nhất %.2f m; giật góc mục tiêu (3–20 Hz) %.2f°\n", holdPos.rms(), holdPos.mx, angJit);
      fprintf(o, "  phanh sau khi thả cần: dừng sau %.1f m\n", brakeStop);
      fprintf(o, "  RTH: hạ cánh lúc %.1f s, cách home %.2f m, DISARM lúc %.1f s; va chạm %.1f m/s%s\n", landedAt, hypot(Q.p[0] - homeN, Q.p[1] - homeE), disarmAt, Q.crashV, Q.tipped ? ", LẬT" : "");
      return holdAlt.rms() < 0.25 && holdPos.rms() < 1.0 && holdPos.mx < 2.5 && brakeStop < 6 && landedAt > 0 && disarmAt > 0 &&
             hypot(Q.p[0] - homeN, Q.p[1] - homeE) < 2.5 && Q.crashV < 2.5 && !Q.tipped;
    }});
  // 2) mất sóng khi đang treo (FS_ACTION = 0: hạ tại chỗ)
  S.push_back({"failsafe_land", "ARM -> AltHold 3 m -> mất sóng ở 20 s -> phải tự hạ tại chỗ, chạm nhẹ, DISARM", 60, {1, 0, 0},
    [&](double t, Rc& rc) { static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold; rc.link = t < 20; },
    [&](FILE* o) {
      fprintf(o, "  chạm đất lúc %.1f s, DISARM lúc %.1f s (sau %.1f s), va chạm %.1f m/s%s\n", firstTouch, disarmAt, disarmAt - firstTouch, Q.crashV, Q.tipped ? ", LẬT" : "");
      return firstTouch > 20 && disarmAt > firstTouch && disarmAt - firstTouch < 3.0 && Q.crashV < 2.0 && !Q.tipped;
    }});
  // 3) ANGLE thuần: lắc mạnh roll/pitch, kiểm tra không dao động, bám góc
  S.push_back({"angle_steps", "ARM -> AltHold 3 m -> gạt roll / pitch hết cỡ theo bậc 1 s -> đo vọt lố và dao động", 40, {0, 0, 0},
    [&](double t, Rc& rc) {
      static int hold = 0;
      rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold;
      if (t > 14 && t < 30) { int k = (int)((t - 14) / 1.0); int s = (k % 4 == 0) ? 1900 : (k % 4 == 2) ? 1100 : 1500; if ((k / 4) % 2) rc.roll = s; else rc.pitch = s; }
    },
    [&](FILE* o) {
      fprintf(o, "  góc nghiêng lớn nhất %.1f°; độ cao thấp nhất khi lắc %.2f m; va chạm %.1f m/s%s\n", tilt.mx, holdAlt.mx, Q.crashV, Q.tipped ? ", LẬT" : "");
      return tilt.mx > 20 && tilt.mx < 60 && Q.crashV < 0.5 && !Q.tipped && holdAlt.mx > 1.0;
    }});

  // 4) công tắc AUTO: tự cất cánh tới AUTO_ALT, treo, gạt xuống = tự hạ + DISARM
  S.push_back({"auto_takeoff", "ARM (ga đáy) -> bật AUTO: tự cất, giữ độ cao, gạt AUTO xuống: tự hạ, chạm nhẹ, DISARM", 70, {1.5, 0, 0},
    [&](double t, Rc& rc) { rc.arm = t > 4; rc.thr = 1000; rc.aut = t > 6 && t < 35; rc.pos = true; },
    [&](FILE* o) {
      fprintf(o, "  cao nhất %.2f m; chạm đất lúc %.1f s, DISARM lúc %.1f s (sau %.1f s), va chạm %.1f m/s%s\n", maxAlt, firstTouch, disarmAt, disarmAt - firstTouch, Q.crashV, Q.tipped ? ", LẬT" : "");
      return maxAlt > 1.0 && firstTouch > 35 && disarmAt > firstTouch && disarmAt - firstTouch < 3.0 && Q.crashV < 1.5 && !Q.tipped;
    }});
  // 5) GPS nhảy 30 m khi đang giữ vị trí: phải loại mẫu nhảy, máy không bay theo
  S.push_back({"gps_glitch", "POSHOLD trong gió 2 m/s -> GPS nhảy 30 m về phía bắc trong 4 s -> máy không được bay theo", 60, {2, 0, 0},
    [&](double t, Rc& rc) { static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold; rc.pos = t > 20;
                            gpsGlitchN = (t > 35 && t < 39) ? 30 : 0; },
    [&](FILE* o) {
      fprintf(o, "  lệch vị trí khi GPS nhảy (35–50 s): xa nhất %.2f m\n", holdPos.mx);
      return holdPos.mx < 3.0 && !Q.tipped;
    }});
  // 6) gió mạnh 8 m/s có giật: giữ vị trí không trôi mất, không chạm góc nghiêng tối đa liên tục
  S.push_back({"wind_strong", "POSHOLD trong gió 8 m/s (giật ±40 %) — phải giữ được trong vài mét", 60, {8, 0, 0},
    [&](double t, Rc& rc) { static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold; rc.pos = t > 20; },
    [&](FILE* o) {
      fprintf(o, "  giữ vị trí (30–50 s): RMS %.2f m, xa nhất %.2f m; góc nghiêng lớn nhất %.1f°; giật góc mục tiêu (3–20 Hz) %.2f°\n", holdPos.rms(), holdPos.mx, tilt.mx, angJit);
      return holdPos.mx < 4.0 && !Q.tipped;
    }});

  // 7) kẹt đất: đã hạ xuống đất ở AltHold (LAND_DISARM = 0), phi công để cần ga giữa, baro trôi làm ước lượng tưởng
  //    đang rơi -> AltHold tăng ga mà máy không nhấc: phải nhận ra "nằm trên đất", bỏ AltHold, không tăng ga mãi
  S.push_back({"stuck_ground", "Hạ xuống đất bằng AltHold (không tự DISARM) -> rung làm accel lệch -0,25 g -> ước lượng tưởng đang rơi, AltHold đòi leo -> phải nhận ra đang nằm đất", 60, {0, 0, 0},
    [&](double t, Rc& rc) { static int hold = 0; rc.arm = true && t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : (t > 20 && t < 32) ? 1150 : hold;
                            accErrZ = t > 36 ? -0.25 : 0; },
    [&](FILE* o) {
      bool det = false; for (auto& m : msgs) if (m.find("NẰM TRÊN ĐẤT") != std::string::npos) det = true;
      // Đạt nếu: nhận ra nằm đất và không bay lên quá 0,6 m, HOẶC ước lượng tự học được bias mới nên máy không hề nhấc
      // (bộ lọc Kalman thường gặp: bias accel học nhanh qua baro, không có ga thừa để phát hiện).
      fprintf(o, "  nhận ra nằm đất: %s; cao nhất sau khi hạ %.2f m%s\n", det ? "có" : "KHÔNG", holdAlt.mx, Q.tipped ? ", LẬT" : "");
      return ((det && holdAlt.mx < 0.6) || holdAlt.mx < 0.1) && !Q.tipped;
    }});

  // 8) laser sát đất: AltHold 1 m bằng laser, đánh lái tới/lui/trái/phải liên tục. Sàn tối: nghiêng > 12° là mất laser,
  //    baro bị luồng gió làm báo thấp khi bay ngang. Độ cao thật không được nâng dần (bug: mỗi lần mất laser, phần
  //    baro đẩy lên được giữ lại khi laser có lại).
  S.push_back({"rf_maneuver", "AltHold 1 m bằng laser, đánh lái liên tục 30 s; sàn tối: nghiêng > 12° mất laser, baro sai khi bay ngang -> độ cao không được trôi", 56, {0, 0, 0},
    [&](double t, Rc& rc) {
      static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(1.0)) : hold;
      if (t > 16 && t < 46) { double c = fmod(t - 16, 5.0); int k = (int)((t - 16) / 5.0);
        int s = c < rfStick ? 1800 : c < 2 * rfStick ? 1200 : 1500; if (k % 2) rc.roll = s; else rc.pitch = s; }
    },
    [&](FILE* o) {
      fprintf(o, "  độ cao lúc 15 s %.2f m -> lúc 54 s %.2f m (trôi %+.2f m); lệch lớn nhất khi đánh lái %.2f m; nghiêng lớn nhất %.1f°%s\n",
              rfRef, altOf(), altOf() - rfRef, holdAlt.mx, tilt.mx, Q.tipped ? ", LẬT" : "");
      return fabs(altOf() - rfRef) < 0.15 && holdAlt.mx < 0.45 && !Q.tipped && Q.ground == false;
    }});

  // 9) như 8 nhưng giữ cần 2,2 s (mất laser lâu hơn 1,5 s -> chuyển baro rồi về lại laser): mục tiêu phải trả về đúng
  //    độ cao so với đất trước lúc mất
  S.push_back({"rf_long_gap", "Như rf_maneuver nhưng mỗi cú đánh lái 2,2 s: mất laser > 1,5 s -> baro -> laser có lại: độ cao không được trôi", 56, {0, 0, 0},
    S.back().script, S.back().check});

  // 10) pin cạn khi đang giữ vị trí xa home (chưa gán công tắc RTH): FC phải tự RTH, chỉ leo tới RTH_BATT_ALT
  //     (không leo 20 m khi pin yếu), về hạ gần home, tự DISARM
  static double battLandRef[2] = {0, 0}, battDrift = 0; static bool battLandOn = false;
  S.push_back({"batt_rth", "POSHOLD bay ra ~35 m trong gió 3 m/s -> pin tụt dần xuống dưới 3,3 V/cell -> phải tự RTH (leo tối đa RTH_BATT_ALT), hạ gần home", 170, {3, 1, 0},
    [&](double t, Rc& rc) {
      static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold;
      rc.pos = t > 18; rc.pitch = (t > 22 && t < 30) ? 1850 : 1500;
      battCell = t < 40 ? 3.95 : std::max(3.0, 3.95 - 0.02 * (t - 40));
    },
    [&](FILE* o) {
      bool rthMsg = false; for (auto& m : msgs) if (m.find("RTH: bắt đầu") != std::string::npos) rthMsg = true;
      fprintf(o, "  RTH tự động: %s; cao nhất %.1f m (RTH_ALT 20, RTH_BATT_ALT 10); hạ cách home %.2f m, DISARM lúc %.1f s; va chạm %.1f m/s%s\n",
              rthMsg ? "có" : "KHÔNG", maxAlt, hypot(Q.p[0] - homeN, Q.p[1] - homeE), disarmAt, Q.crashV, Q.tipped ? ", LẬT" : "");
      return rthMsg && maxAlt < 11.5 && disarmAt > 0 && hypot(Q.p[0] - homeN, Q.p[1] - homeE) < 2.5 && Q.crashV < 2.0 && !Q.tipped;
    }});
  // 11) pin nguy hiểm, BATT_FS_ACT = 2 (hạ tại chỗ), KHÔNG bật POSHOLD, gió 4 m/s: có GPS thì phải giữ vị trí khi hạ
  S.push_back({"batt_land", "AltHold 3 m (không POSHOLD) trong gió 4 m/s -> pin nguy hiểm, hạ tại chỗ -> phải giữ vị trí GPS trong lúc hạ, không trôi theo gió", 70, {4, 0, 0},
    [&](double t, Rc& rc) {
      static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold;
      battCell = t < 20 ? 3.95 : 3.2;
    },
    [&](FILE* o) {
      fprintf(o, "  trôi từ lúc bắt đầu hạ khẩn tới khi chạm đất: %.2f m (gồm quãng phanh: máy đang bị gió đẩy ~5 m/s); DISARM lúc %.1f s; va chạm %.1f m/s%s\n", battDrift, disarmAt, Q.crashV, Q.tipped ? ", LẬT" : "");
      return battLandOn && battDrift < 3.5 && disarmAt > 0 && Q.crashV < 2.0 && !Q.tipped;
    }});

  // 12) core 0 treo giữa trời (vòng attitude: AHRS, độ cao, GPS, chế độ bay đều dừng): core 1 phải tự cân bằng theo
  //     ước lượng dự phòng, hạ êm và chỉ tắt motor sau khi chạm đất (trước đây: tắt motor sau 6 s dù đang ở trên cao)
  static bool wasAirHang = true; static double hangAt = 25, hangTilt = 0, hangPos[2] = {0, 0}, hangTdV = 0, prevVz = 0;
  S.push_back({"core0_hang", "POSHOLD 3 m, gió 2 m/s -> vòng attitude (core 0) treo hẳn lúc 25 s -> core 1 tự cân bằng, hạ, tắt motor khi chạm đất", 60, {2, 0, 0},
    [&](double t, Rc& rc) { static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold; rc.pos = t > 18;
                            if (t >= hangAt) sitlFrozen = "attitude"; },
    [&](FILE* o) {
      bool msg = false, land = false; for (auto& m : msgs) { if (m.find("core 1 tự cân bằng") != std::string::npos) msg = true; if (m.find("chạm đất — tắt động cơ") != std::string::npos) land = true; }
      fprintf(o, "  báo core 0 treo: %s; nghiêng lớn nhất khi hạ %.1f°; chạm đất lúc %.1f s (%.1f s sau khi treo) với %.2f m/s; trôi %.1f m; motor tắt sau chạm đất: %s%s\n",
              msg ? "có" : "KHÔNG", hangTilt, firstTouch, firstTouch - hangAt, hangTdV, hypot(Q.p[0] - hangPos[0], Q.p[1] - hangPos[1]), land && !motSpin ? "có" : "KHÔNG", Q.tipped ? ", LẬT" : "");
      return msg && land && !motSpin && hangTilt < 25 && hangTdV < 1.5 && !Q.tipped && firstTouch > hangAt;
    }});
  // 13) core 1 (vòng rate) treo giữa trời: core 0 phải tiếp quản động cơ (tự đọc IMU, ổn định 500 Hz) và hạ cánh, giữ vị trí GPS
  S.push_back({"core1_hang", "POSHOLD 3 m, gió 2 m/s -> vòng rate (core 1) treo hẳn lúc 25 s -> core 0 tiếp quản, hạ cánh khẩn cấp giữ vị trí, DISARM", 60, {2, 0, 0},
    [&](double t, Rc& rc) { static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold; rc.pos = t > 18;
                            if (t >= hangAt) sitlFrozen = "rate"; },
    [&](FILE* o) {
      bool msg = false; for (auto& m : msgs) if (m.find("core 0 tiếp quản") != std::string::npos) msg = true;
      fprintf(o, "  core 0 tiếp quản: %s; nghiêng lớn nhất khi hạ %.1f°; chạm đất lúc %.1f s với %.2f m/s, DISARM lúc %.1f s; trôi %.1f m%s\n",
              msg ? "có" : "KHÔNG", hangTilt, firstTouch, hangTdV, disarmAt, hypot(Q.p[0] - hangPos[0], Q.p[1] - hangPos[1]), Q.tipped ? ", LẬT" : "");
      return msg && disarmAt > hangAt && hangTilt < 25 && hangTdV < 1.5 && !Q.tipped && hypot(Q.p[0] - hangPos[0], Q.p[1] - hangPos[1]) < 3.0;
    }});

  // 14) GPS kém 20 s (dưới tán cây / gần nhà cao: nhiễu + trôi ~2 m, hAcc báo 2,4 m) khi đang POSHOLD trong gió
  S.push_back({"gps_poor", "POSHOLD gió 3 m/s -> 30–50 s GPS kém (nhiễu + trôi ~2 m, hAcc 2,4 m) -> máy không được lắc / chạy theo nhiễu GPS", 60, {3, 0, 0},
    [&](double t, Rc& rc) { static int hold = 0; rc.arm = t > 4; rc.alt = t > 12; rc.thr = t < 5 ? 1000 : t < 12 ? (hold = pilotThr(3.0)) : hold; rc.pos = t > 20;
                            gpsBadSd = (t > 30 && t < 50) ? 2.0 : 0; gpsBadHacc = 2.4; },
    [&](FILE* o) {
      fprintf(o, "  giữ vị trí khi GPS kém (30–50 s): RMS %.2f m, xa nhất %.2f m; giật góc mục tiêu (3–20 Hz) %.2f°\n", holdPos.rms(), holdPos.mx, angJit);
      return holdPos.mx < 4.0 && !Q.tipped;
    }});

  if (argc < 2) { printf("Kịch bản:\n"); for (auto& s : S) printf("  %-16s %s\n", s.name, s.desc); return 0; }
  Scn* sc = nullptr; for (auto& s : S) if (!strcmp(s.name, argv[1])) sc = &s;
  if (!sc) { printf("không có kịch bản %s\n", argv[1]); return 2; }
  quiet = argc > 2 && !strcmp(argv[2], "-q");
  if (getenv("SITL_SEED")) rng = 12345u + 7919u * (uint32_t)atoi(getenv("SITL_SEED"));   // chạy nhiều chuỗi nhiễu để so sánh công bằng
  for (int k = 0; k < 3; k++) wind[k] = sc->wind[k];

  // ---- khởi động như main.cpp ----
  paramsBegin();
  // dải chế độ: ARM ch5, ANGLE luôn bật ch6, ALTHOLD ch7, POSHOLD ch8, RTH ch9
  const int MR[6][4] = {{BOX_ARM, 5, 1700, 2100}, {BOX_ANGLE, 6, 900, 2100}, {BOX_ALTHOLD, 7, 1700, 2100}, {BOX_POSHOLD, 8, 1700, 2100}, {BOX_RTH, 9, 1700, 2100}, {BOX_AUTO, 10, 1700, 2100}};
  for (int i = 0; i < 8; i++) P[PRM_MR1_MODE + i * 4] = i < 6 ? MR[i][0] : 0;
  for (int i = 0; i < 6; i++) { P[PRM_MR1_CH + i * 4] = MR[i][1]; P[PRM_MR1_LO + i * 4] = MR[i][2]; P[PRM_MR1_HI + i * 4] = MR[i][3]; }
  P[PRM_MAG_DECL] = 0;
  if (!strcmp(sc->name, "stuck_ground")) P[PRM_LAND_DISARM] = 0;
  if (!strcmp(sc->name, "batt_land")) P[PRM_BATT_FS_ACT] = 2;
  // SITL_P="TÊN=giá trị,TÊN=giá trị": đổi tham số để so sánh (vd SITL_P="GYRO_LPF_DYN=250,DTERM_LPF_DYN=140")
  if (const char* sp = getenv("SITL_P")) {
    std::string all(sp); size_t i = 0;
    while (i < all.size()) { size_t j = all.find(',', i); if (j == std::string::npos) j = all.size();
      std::string kv = all.substr(i, j - i); size_t e = kv.find('=');
      if (e != std::string::npos) { int k = paramFind(kv.substr(0, e).c_str()); if (k >= 0) P[k] = atof(kv.c_str() + e + 1); else printf("SITL_P: không có tham số %s\n", kv.substr(0, e).c_str()); }
      i = j + 1; }
  }
  if (!strncmp(sc->name, "rf_", 3)) { rfSim = true; rfDropDeg = 12; baroDynK = 0.06; if (!strcmp(sc->name, "rf_long_gap")) { rfStick = 2.2; } if (getenv("SITL_RFDROP")) rfDropDeg = atof(getenv("SITL_RFDROP")); }
  gBaro.ok = true; gMag.ok = true; gGps.ok = true;
  gBatt.voltage = 12.4f; gBatt.cells = 3; gBatt.cellV = 4.13f; gBatt.pct = 90;
  Flight::beginMotors();
  Flight::begin();
  Q.setEuler(0, 0, 0.3);                                       // mũi lệch bắc 17°

  const double odr = 3200, dt = 1.0 / odr;
  const double lat0 = 52.52, lon0 = 13.405;
  uint64_t step = 0; double tBaro = 0, tMag = 0, tGps = 0, tRf = 0; uint32_t gseq = 0;
  bool wasArmed = false, wasAir = false;
  double wsGust = 0;
  for (;;) {
    double t = step * dt;
    if (t > sc->T) break;
    simUs = (uint64_t)llround(t * 1e6);
    // ---- tay điều khiển ----
    Rc rc; sc->script(t, rc);
    gRc.link = rc.link; gRc.lastMs = millis(); gRc.lq = rc.link ? 100 : 0;
    for (int i = 0; i < 16; i++) gRc.ch[i] = 1500;
    gRc.ch[0] = rc.roll; gRc.ch[1] = rc.pitch; gRc.ch[2] = rc.thr; gRc.ch[3] = rc.yaw;
    gRc.ch[4] = rc.arm ? 1900 : 1000; gRc.ch[5] = 1500; gRc.ch[6] = rc.alt ? 1900 : 1000; gRc.ch[7] = rc.pos ? 1900 : 1000; gRc.ch[8] = rc.rth ? 1900 : 1000; gRc.ch[9] = rc.aut ? 1900 : 1000;
    // ---- vật lý (gió có giật chậm) ----
    wsGust += (nrm() * 1.2 - wsGust) * dt / 2.0;
    double wv[3] = {wind[0] * (1 + 0.4 * wsGust), wind[1] * (1 + 0.4 * wsGust), 0};
    Q.step(dt, wv);
    // ---- IMU (FLU, đơn vị thô) ----
    {
      double r[3][3]; Q.R(r);
      double f[3]; for (int k = 0; k < 3; k++) f[k] = r[0][k] * Q.aNed[0] + r[1][k] * Q.aNed[1] + r[2][k] * (Q.aNed[2] - 9.80665);   // lực riêng, thân FRD
      double fl[3] = {f[0], -f[1], -f[2]}, wl[3] = {Q.w[0], -Q.w[1], -Q.w[2]};
      double vib = Q.ground && !motSpin ? 0 : 0.15;
      for (int k = 0; k < 3; k++) {
        imuA[k] = (int16_t)constrain(lround((fl[k] / 9.80665 + 0.015 * nrm() + vib * nrm() + (k == 2 ? accErrZ : 0)) * Icm45686::ACC_LSB_PER_G), -32768L, 32767L);
        imuG[k] = (int16_t)constrain(lround((wl[k] * RAD_TO_DEG + 0.25 * nrm() + (k == 0 ? 0.4 : k == 1 ? -0.3 : 0.2)) * Icm45686::GYRO_LSB_PER_DPS), -32768L, 32767L);
      }
    }
    if (imuIsrFn) imuIsrFn();
    // ---- cảm biến chậm (vai trò task hệ thống) ----
    if (t >= tBaro) {
      tBaro += 0.02;
      double h = -Q.p[2] + 0.04 * nrm() + baroErr - baroDynK * (pow(Q.v[0] - wv[0], 2) + pow(Q.v[1] - wv[1], 2));
      double pr = 101325.0 * pow(1 - 2.25577e-5 * (h + 40), 5.25588);
      Flight::processBaro((float)pr, 25.0f);
    }
    if (rfSim && t >= tRf) {
      tRf += 0.02;
      static std::vector<std::array<double, 3>> RH; double ro0, pi0, ya0; Q.euler(ro0, pi0, ya0);
      RH.push_back({t, -Q.p[2] + 0.05, cos(ro0) * cos(pi0)});
      size_t j = 0; while (j + 1 < RH.size() && RH[j + 1][0] <= t - 0.02) j++;
      double h = RH[j][1], cz = RH[j][2];
      bool ok = cz > cos(rfDropDeg * M_PI / 180) && cz > 0.2;
      gRf.distSeq++; gRf.distUs = (uint32_t)simUs; gRf.distM = (float)(h / std::max(cz, 0.2) + 0.01 * nrm()); gRf.distOk = ok;
      gRf.link = gRf.present = true;
      if (RH.size() > 40) RH.erase(RH.begin(), RH.begin() + 20);
    }
    if (t >= tMag) {
      tMag += 0.01;
      double r[3][3]; Q.R(r); const double B[3] = {0.20, 0.0, 0.42};
      double b[3]; for (int k = 0; k < 3; k++) b[k] = r[0][k] * B[0] + r[1][k] * B[1] + r[2][k] * B[2];
      Flight::processMag((float)(b[0] + 0.003 * nrm()), (float)(-b[1] + 0.003 * nrm()), (float)(-b[2] + 0.003 * nrm()));
    }
    if (t >= tGps) {
      tGps += 0.1;
      // trễ 100 ms: tìm mẫu cũ
      double tt = t - 0.1, n = Q.p[0], e = Q.p[1], d = Q.p[2];
      static std::vector<std::array<double, 7>> H; H.push_back({t, Q.p[0], Q.p[1], Q.p[2], Q.v[0], Q.v[1], Q.v[2]});
      size_t j = 0; while (j + 1 < H.size() && H[j + 1][0] <= tt) j++;
      auto& h = H[j]; n = h[1]; e = h[2]; d = h[3];
      static double drN = 0, drE = 0; drN += 0.02 * nrm() - drN * 0.01; drE += 0.02 * nrm() - drE * 0.01;   // GPS trôi chậm
      static double bwN = 0, bwE = 0;                                   // GPS kém: thêm trôi tương quan + nhiễu
      if (gpsBadSd > 0) { bwN += gpsBadSd * 0.3 * nrm() - bwN * 0.1; bwE += gpsBadSd * 0.3 * nrm() - bwE * 0.1; } else bwN = bwE = 0;
      double xN = 0, xE = 0; if (gpsBadSd > 0) { xN = bwN + gpsBadSd * 0.6 * nrm(); xE = bwE + gpsBadSd * 0.6 * nrm(); }   // không dùng số ngẫu nhiên khi tắt: giữ nguyên chuỗi nhiễu các kịch bản khác
      gGps.lat = lat0 + (n + drN + gpsGlitchN + xN + 0.15 * nrm()) / 111320.0; gGps.lon = lon0 + (e + drE + xE + 0.15 * nrm()) / (111320.0 * cos(lat0 * M_PI / 180));
      gGps.alt = (float)(40 - d + 0.3 * nrm()); gGps.velN = (float)(h[4] + 0.05 * nrm()); gGps.velE = (float)(h[5] + 0.05 * nrm()); gGps.velD = (float)(h[6] + 0.08 * nrm());
      gGps.fix = true; gGps.fixType = 3; gGps.sats = 15; gGps.hAcc = gpsBadSd > 0 ? (float)gpsBadHacc : 0.9f; gGps.vAcc = 1.4f; gGps.sAcc = 0.25f; gGps.hdop = 0.9f;
      gGps.velValid = true; gGps.pvtMs = millis(); gGps.seq = ++gseq; gGps.ok = true;
      gGps.speed = (float)hypot(h[4], h[5]);
      if (H.size() > 50) H.erase(H.begin(), H.begin() + 25);
    }
    gBatt.cellV = (float)battCell; gBatt.voltage = (float)(battCell * 3); gBatt.crit = battCell < 3.3; gBatt.warn = battCell < 3.5;
    runReady();
    // ---- đo ----
    double ro, pi, ya; Q.euler(ro, pi, ya);
    tilt.mx = std::max(tilt.mx, std::max(fabs(ro), fabs(pi)) * RAD_TO_DEG);
    if (gFc.armed && !wasArmed) { armAt = t; homeN = Q.p[0]; homeE = Q.p[1]; }
    if (!gFc.armed && wasArmed) disarmAt = t;
    wasArmed = gFc.armed;
    bool air = !Q.ground;
    if (air && !wasAir && takeoffAt < 0) takeoffAt = t;
    if (!air && wasAir && t > 15) { landedAt = t; if (firstTouch < 0) firstTouch = t; }
    wasAir = air;
    maxAlt = std::max(maxAlt, altOf());
    if (!sitlFrozen.empty() && Q.ground && !wasAirHang && hangTdV == 0 && t > hangAt) hangTdV = prevVz;
    wasAirHang = Q.ground; prevVz = Q.v[2];
    if (!sitlFrozen.empty() && !Q.ground) { static bool p0 = false; if (!p0) { p0 = true; hangPos[0] = Q.p[0]; hangPos[1] = Q.p[1]; } double r_, p_, y_; Q.euler(r_, p_, y_); hangTilt = std::max(hangTilt, std::max(fabs(r_), fabs(p_)) * RAD_TO_DEG); }
    if (gFc.safetyAct == 2 && !battLandOn && !Q.ground) { battLandOn = true; battLandRef[0] = Q.p[0]; battLandRef[1] = Q.p[1]; }
    if (battLandOn && !Q.ground) battDrift = std::max(battDrift, hypot(Q.p[0] - battLandRef[0], Q.p[1] - battLandRef[1]));
    if (!strcmp(sc->name, "angle_steps")) { if (t > 14 && t < 30) holdAlt.mx = holdAlt.n++ ? std::min(holdAlt.mx, altOf()) : altOf(); }
    else if (!strncmp(sc->name, "rf_", 3)) { if (fabs(t - 15) < dt / 2) rfRef = altOf(); if (t > 15 && t < 54) holdAlt.mx = std::max(holdAlt.mx, fabs(altOf() - rfRef)); }
    else if (!strcmp(sc->name, "stuck_ground")) { if (t > 34) holdAlt.mx = std::max(holdAlt.mx, altOf()); }
    else if (t > 12 && t < 20) { static double ref = -1; if (ref < 0) ref = altOf(); holdAlt.add(altOf() - ref); }
    if (t > 30 && t < 50) { static double rn = 1e9, re; if (rn > 1e8) { rn = Q.p[0]; re = Q.p[1]; } holdPos.add(hypot(Q.p[0] - rn, Q.p[1] - re)); }
    if (fabs(t - 53) < dt / 2) { brakeStart[0] = Q.p[0]; brakeStart[1] = Q.p[1]; brakeArmed = true; }
    if (brakeArmed && t > 53 && t < 65) brakeStop = std::max(brakeStop, hypot(Q.p[0] - brakeStart[0], Q.p[1] - brakeStart[1]));
    static double trA = getenv("SITL_TRACE") ? atof(getenv("SITL_TRACE")) : -1, trB = getenv("SITL_TRACE2") ? atof(getenv("SITL_TRACE2")) : -1;
    bool tr = trA >= 0 && t >= trA && t <= trB && step % (uint64_t)(odr / 10) == 0;
    { // độ "giật" của góc mục tiêu khi giữ vị trí: phần 3–20 Hz của angTgt (°), cửa sổ 30–50 s
      static double l3[2] = {0, 0}, l20[2] = {0, 0}; static double js = 0; static long jn = 0;
      if (t > 25) for (int k = 0; k < 2; k++) { double x = gFc.angTgt[k]; l3[k] += (x - l3[k]) * (1 - exp(-2 * M_PI * 3 * dt)); l20[k] += (x - l20[k]) * (1 - exp(-2 * M_PI * 20 * dt));
        if (t > 30 && t < 50) { double e = l20[k] - l3[k]; js += e * e; jn++; } }
      static bool jd = false; if (t >= 50 && !jd) { jd = true; angJit = jn ? sqrt(js / jn) : 0; }
    }
    if (tr) printf("  T %6.2f cao %5.2f vz %5.2f | est alt %5.2f vz %5.2f | roll %5.1f pitch %5.1f | mot %.2f %.2f %.2f %.2f | thr %.2f air %d landed %d gnd %d %s\n", t, -Q.p[2], -Q.v[2],
                   gFc.altEst, gFc.vz, ro * RAD_TO_DEG, pi * RAD_TO_DEG, Q.mot[0], Q.mot[1], Q.mot[2], Q.mot[3], gFc.throttle, gFc.airborne, gFc.landed, Q.ground, Flight::modeName(gFc.mode)); if (tr) printf("      vzSp %.2f altTgt %.2f ctrlAlt %.2f hov %.2f\n", gFc.vzSp, gFc.altTarget, gFc.altCtrl, gFc.hoverEst);
    if (!quiet && step % (uint64_t)(odr * 5) == 0)
      printf("  %6.1f s | cao %5.2f m | N %6.2f E %6.2f | roll %5.1f pitch %5.1f yaw %5.1f | motor %.2f %.2f %.2f %.2f | %s%s\n", t, altOf(), Q.p[0], Q.p[1],
             ro * RAD_TO_DEG, pi * RAD_TO_DEG, ya * RAD_TO_DEG, Q.mot[0], Q.mot[1], Q.mot[2], Q.mot[3], gFc.armed ? "ARM " : "", Flight::modeName(gFc.mode));
    step++;
  }
  if (getenv("SITL_PROF")) {                 // tỉ lệ thời gian các chặng vòng attitude (đo bằng chu kỳ CPU máy tính)
    static const char* N[] = {"IMU+AHRS", "Độ cao", "Ước lượng vị trí", "RC+chế độ+ARM", "An toàn+RTH", "Điều hướng", "Ga+chạm đất+gửi"};
    double tot = 0; for (double x : CpuProf::atTot) tot += x;
    printf("Tỉ lệ thời gian vòng attitude:"); for (int k = 0; k < CpuProf::AT_N; k++) printf("  %s %.1f%%", N[k], CpuProf::atTot[k] / tot * 100); printf("\n");
  }
  printf("=== %s: %s\n", sc->name, sc->desc);
  if (getenv("SITL_P")) printf("  (SITL_P=%s; lúc kết thúc lọc gyro %.0f Hz, D-term %.0f Hz)\n", getenv("SITL_P"), gFc.gyroLpfHz, gFc.dtermLpfHz);
  bool ok = sc->check(stdout);
  printf("%s\n", ok ? "ĐẠT" : "KHÔNG ĐẠT");
  fflush(stdout);
  _exit(ok ? 0 : 1);
}
