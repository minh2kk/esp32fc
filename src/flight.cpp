// Lõi điều khiển bay — chia 2 core
//
//  CORE 1  "rate"      3,2 kHz (hoặc 1,6 kHz), chạy theo ngắt DRDY của ICM45686
//          đọc IMU -> căn trục -> bù bias -> notch + lọc thông thấp gyro
//          -> rate PID (P, I, D/D_min, FF, I-relax, anti-gravity, TPA, anti-windup)
//          -> mixer quad X (airmode) -> ESC
//          Không có WiFi/ngắt hệ thống nào chạy trên core này.
//
//  CORE 0  "attitude"  500 Hz, ưu tiên cao hơn mọi task khác của firmware
//          AHRS Mahony (gyro trung bình + accel + la bàn) -> độ cao baro/accel
//          -> RC, chế độ bay, arming, failsafe -> angle/horizon PID -> setpoint rate
//          CORE 0 còn chạy (ưu tiên thấp hơn): CRSF, GPS, I2C, pin, WiFi/Web
//
//  Trao đổi dữ liệu giữa 2 core qua 2 cấu trúc được bảo vệ bằng spinlock (sao chép < 1 µs).
//  Core 1 có watchdog: nếu core 0 không cập nhật setpoint > 100 ms khi đang bay thì tự giữ ga hạ cánh.
//
// Quy ước:
//  * Khung thân nội bộ cho AHRS: FLU (X trước, Y trái, Z lên)
//  * Góc/tốc độ cho PID theo quy ước hàng không:
//      roll + = nghiêng phải, pitch + = ngóc mũi, yaw + = mũi quay phải
//  * Mixer quad X:  M1 FL CCW   M2 FR CW
//                   M4 RL CW    M3 RR CCW
//
// Mã nguồn chia theo module (xem flight_int.h): rate_loop.cpp, att_loop.cpp,
// calibration.cpp, autotune_ctl.cpp. File này giữ dữ liệu dùng chung + khởi động.
#include "flight_int.h"

namespace Flight {

// ------------------------------------------------------------------
//  Dữ liệu dùng chung (khai báo extern trong flight_int.h)
// ------------------------------------------------------------------
ImuShare share;
Ctrl ctrl;
portMUX_TYPE shareMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE ctrlMux  = portMUX_INITIALIZER_UNLOCKED;

TaskHandle_t rateTask = nullptr;
static TaskHandle_t attTask = nullptr, dynTask = nullptr;
bool imuReady = false;
volatile bool core0Owns = false;
volatile uint32_t isrCount = 0;
uint32_t odrHz = 3200;

float q0 = 1, q1 = 0, q2 = 0, q3 = 0;

Vec3 gyroBias;
volatile float gyroCalTemp = 25;
volatile bool tcSaveReq = false;
volatile bool stillGnd = false;
volatile bool gyroCalOk = false;
volatile bool reqGyroCal = false, reqLevelCal = false;
Vec3 accum; uint32_t accumN = 0; float accumVar = 0;
Vec3 accumPrev;

volatile bool escCalActive = false;
volatile float escCalValue = 0;

Vec3 magBody;
volatile bool baroRezeroReq = false, altResetReq = false;
volatile uint8_t flowCalCmd = 0;

float *atU = nullptr, *atW = nullptr;
volatile int8_t atAxisReq = -1;
volatile uint32_t atRecN = 0;
volatile bool atRecDone = false;
volatile float atAmpNow = 0, atTpaAvg = 1;
TaskHandle_t atTask = nullptr;

// ------------------------------------------------------------------
// ---- Bộ giám sát phần cứng (Task WDT) ----
// Khi DISARM: chỉ cảnh báo, thời gian dài (ghi flash / OTA làm khựng cả 2 core vài giây là bình thường).
// Khi ARM: 1,5 s, khởi động lại chip. Người dùng 0 (vòng rate) được nuôi bởi vòng rate HOẶC core 0 khi đang tiếp quản;
// người dùng 1 (vòng attitude) bởi vòng attitude HOẶC core 1 khi đang tự giữ máy — chỉ khởi động lại khi cả 2 hỏng.
static esp_task_wdt_user_handle_t wdtU[2] = {nullptr, nullptr};
void wdtFeed(int who) { if (who >= 0 && who < 2 && wdtU[who]) esp_task_wdt_reset_user(wdtU[who]); }
void wdtArm(bool armed) {
  esp_task_wdt_config_t c = {};
  c.timeout_ms = armed ? 1500 : 30000; c.idle_core_mask = 0; c.trigger_panic = armed;
  if (esp_task_wdt_reconfigure(&c) != ESP_OK) esp_task_wdt_init(&c);
  if (!wdtU[0]) esp_task_wdt_add_user("fc_rate", &wdtU[0]);
  if (!wdtU[1]) esp_task_wdt_add_user("fc_att", &wdtU[1]);
  wdtFeed(0); wdtFeed(1);
}

void begin() {
  odrHz = PRM(IMU_ODR) > 0.5f ? 3200 : 1600;
  imuReady = Icm45686::begin(odrHz, (uint8_t)PRM(GYRO_HW_LPF), (uint8_t)PRM(ACC_HW_LPF));
  gImu.ok = imuReady;
  if (!imuReady) msgPush(2, "ICM45686 không phản hồi (WHO_AM_I=0x%02X)", Icm45686::whoAmI());
  else msgPush(Icm45686::spiHz < 15000000 ? 1 : 0, "ICM45686 OK (%s-endian, %lu Hz, SPI %lu MHz%s)", gImu.littleEndian ? "little" : "big", (unsigned long)odrHz,
               (unsigned long)(Icm45686::spiHz / 1000000), Icm45686::spiHz < 15000000 ? " — 20 MHz không ổn định, kiểm tra dây IMU" : "");
  if (imuReady) {
    static const char* const LPN[8] = {"tắt", "ODR/4", "ODR/8", "ODR/16", "ODR/32", "ODR/64", "ODR/128", "?"};
    auto ln = [](int8_t v) { return v < 0 ? "lỗi đọc" : LPN[v & 7]; };
    bool okG = Icm45686::lpfNow[0] == (int8_t)PRM(GYRO_HW_LPF), okA = Icm45686::lpfNow[1] == (int8_t)PRM(ACC_HW_LPF);
    msgPush(okG && okA ? 0 : 1, "ICM45686 lọc trong chip: gyro %s, accel %s (lúc bật nguồn: %s, %s)%s", ln(Icm45686::lpfNow[0]), ln(Icm45686::lpfNow[1]),
            ln(Icm45686::lpfBoot[0]), ln(Icm45686::lpfBoot[1]), okG && okA ? "" : " — ghi thanh ghi không xác nhận được");
  }

  if (!imuReady) return;

  // Core 1: chỉ vòng rate, ưu tiên cao nhất
  xTaskCreatePinnedToCore(rateLoop, "rate", 8192, nullptr, configMAX_PRIORITIES - 1, &rateTask, CORE_FLIGHT);
  // Core 0: vòng attitude, ưu tiên trên task hệ thống/web
  xTaskCreatePinnedToCore(attitudeLoop, "attitude", 8192, nullptr, configMAX_PRIORITIES - 4, &attTask, CORE_SYSTEM);
  // Core 1: phân tích FFT cho notch động, ưu tiên thấp (chỉ chạy trong thời gian rảnh của vòng rate)
  xTaskCreatePinnedToCore(dynLoop, "dynfft", 4096, nullptr, 1, &dynTask, CORE_FLIGHT);
  // Core 0: nhận dạng + thiết kế AutoTune (chỉ chạy khi được gọi, ưu tiên thấp)
  xTaskCreatePinnedToCore(atLoop, "atune", 6144, nullptr, 1, &atTask, CORE_SYSTEM);
  attachInterrupt(PIN_IMU_INT1, imuIsr, RISING);
  reqGyroCal = true;
}

// Gọi từ core 0: ngắt RMT/LEDC của ESC nằm ở core 0, không chen vào vòng rate (core 1)
void beginMotors() {
  Motors::begin((uint8_t)PRM(ESC_PROTO));
  if (PRM(ESC_PROTO) < 0.5f)
    msgPush(1, "ESC đang dùng PWM 400 Hz (LEDC): lệnh mới phải chờ tới chu kỳ sau, trễ thêm ~1,25 ms. Nên đặt ESC_PROTO = 4 (PWM đồng bộ) hoặc DShot nếu ESC hỗ trợ");
  if ((PRM(ESC_PROTO) < 0.5f || (PRM(ESC_PROTO) > 0.5f && PRM(ESC_PROTO) < 1.5f)) && !Motors::fastLedc())
    msgPush(1, "LEDC: ghi thanh ghi nhanh không qua tự kiểm tra — dùng ledcWrite (chậm hơn ~10 µs mỗi vòng)");
  float z[4] = {0, 0, 0, 0};
  Motors::write(z, false);
}

bool imuOk() { return imuReady; }

// Gọi từ task hệ thống (core 0, ưu tiên thấp): việc chậm như ghi flash không được làm trong vòng bay
void service() {
  if (tcSaveReq && !gFc.armed) { tcSaveReq = false; paramsSave(); }
}
uint32_t drdyCount() { return isrCount; }



const char* modeName(uint8_t m) {
  return m == MODE_ACRO ? "ACRO" : m == MODE_ANGLE ? "ANGLE" : m == MODE_ALTHOLD ? "ALTHOLD" : m == MODE_HORIZON ? "HORIZON" :
         m == MODE_POSHOLD ? "POSHOLD" : m == MODE_RTH ? "RTH" : m == MODE_AUTO ? "AUTO" :
         m == MODE_MISSION ? (gFc.navMode == 2 ? "ORBIT" : gFc.navMode == 3 ? "CRUISE" : gFc.navMode == 4 ? "FOLLOW" : "MISSION") : "?";
}
} // namespace Flight
