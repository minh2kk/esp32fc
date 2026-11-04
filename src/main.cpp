// ESP32-S3 N16R8 Flight Controller
//  core 1 : vòng bay 1,6 kHz (IMU DRDY -> AHRS -> PID -> mixer -> ESC)
//  core 0 : WiFi/Web GCS, CRSF, GPS, I2C (baro + la bàn), pin
#include <Arduino.h>
#include <Wire.h>
#include <stdarg.h>
#include "config.h"
#include "state.h"
#include "params.h"
#include "sensors.h"
#include "crsf.h"
#include "gps.h"
#include "flight.h"
#include "webgcs.h"
#include "blackbox.h"
#include "flightrec.h"
#include "mtf.h"
#include "beeper.h"
#include "led.h"
#include "missionstore.h"
#include "mavlink.h"
#include <esp_log.h>
#include <esp_cpu.h>
#include "cpuprof.h"

// ---------------- Trạng thái dùng chung ----------------
ImuData   gImu;
AttData   gAtt;
BaroData  gBaro;
MagData   gMag;
GpsData   gGps;
RangeFlowData gRf;
RcData    gRc;
BattData  gBatt;
FcData    gFc;
CalData   gCal;
MotorTest gMotorTest;
portMUX_TYPE gRcMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE gGpsMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE gRfMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- Hàng đợi thông báo ----------------
struct Msg { uint8_t sev; char text[127]; };
static QueueHandle_t msgQ = nullptr;

void msgPush(uint8_t severity, const char* fmt, ...) {
  Msg m; m.sev = severity;
  va_list ap; va_start(ap, fmt);
  vsnprintf(m.text, sizeof(m.text), fmt, ap);
  va_end(ap);
  // Chỉ xếp hàng, không in Serial ở đây: hàm có thể được gọi từ core 1 (vòng rate)
  // và Serial USB có thể bị chặn. Task hệ thống sẽ in + gửi lên web.
  if (msgQ) xQueueSend(msgQ, &m, 0);
}

bool msgPop(uint8_t& severity, char* buf, size_t len) {
  Msg m;
  if (!msgQ || xQueueReceive(msgQ, &m, 0) != pdTRUE) return false;
  severity = m.sev;
  strlcpy(buf, m.text, len);
  return true;
}

// ---------------- Task hệ thống (core 0) ----------------
static void systemTask(void*) {
  uint32_t tBaro = 0, tMag = 0, tBatt = 0, tCrsfTlm = 0, tRetry = 0;
  bool lastLink = false;
  // Đo thời gian từng chặng (đếm chu kỳ CPU) cho bảng Hệ thống -> Tải CPU
  uint32_t pc = esp_cpu_get_cycle_count();
  auto mark = [&](uint8_t k) { uint32_t n = esp_cpu_get_cycle_count(); CpuProf::syAdd(k, n - pc); pc = n; };
  for (;;) {
    uint32_t now = millis();
    pc = esp_cpu_get_cycle_count();

    Crsf::poll();
    if (gRc.link != lastLink) { lastLink = gRc.link; msgPush(gRc.link ? 0 : 1, gRc.link ? "RC: đã kết nối" : "RC: mất kết nối"); }
    if (now - tCrsfTlm >= 50) { tCrsfTlm = now; Crsf::sendTelemetry(); }

    mark(CpuProf::SY_CRSF);
    Gps::poll();
    Mtf::poll();
    mark(CpuProf::SY_GPS_MTF);

    if (gBaro.ok && now - tBaro >= Bmp280::pollMs()) {
      tBaro = now;
      float p, t;
      if (Bmp280::read(p, t)) Flight::processBaro(p, t);
    }
    if (gMag.ok && now - tMag >= 10) {
      tMag = now;
      float x, y, z;
      if (Qmc5883p::read(x, y, z)) Flight::processMag(x, y, z);
    }
    if (now - tBatt >= 20) { tBatt = now; Battery::update(); }

    // Thử khởi tạo lại cảm biến I2C bị thiếu (mỗi 5 s, chỉ khi DISARM)
    if (!gFc.armed && now - tRetry > 5000) {
      tRetry = now;
      if (!gBaro.ok && (gBaro.ok = Bmp280::begin())) msgPush(0, "%s OK (0x%02X)", Bmp280::chipName(), Bmp280::addr);
      if (!gMag.ok && (gMag.ok = Qmc5883p::begin())) msgPush(0, "%s OK (0x%02X)", Qmc5883p::chipName(), Qmc5883p::addr);
    }

    mark(CpuProf::SY_I2C);
    FlightRec::service();     // trước Blackbox: DISARM thì bản ghi nhẹ vào flash trước (~30 ms)
    Blackbox::loop();
    mark(CpuProf::SY_BLACKBOX);
    WebGcs::loop();
    mark(CpuProf::SY_WEB);
    Mavlink::loop();
    mark(CpuProf::SY_MAVLINK);
    Flight::service();
    paramsService();
    MissionStore::service();
    { static uint32_t tB = 0; if (now - tB >= 10) { tB = now; Beeper::update(); } }
    Led::service();
    mark(CpuProf::SY_OTHER);
    vTaskDelay(1);
  }
}

// Trên ESP32 mỗi ngắt phần cứng gắn vào core đã khởi tạo thiết bị. setup() chạy trên core 1 (core của vòng rate),
// nên UART (CRSF, GPS, MTF), I2C (baro, la bàn), USB-Serial, RMT/LEDC (ESC) phải được khởi tạo từ một task trên
// core 0 — nếu không ngắt của chúng chen vào vòng PID 3,2 kHz (blackbox 14/10: vòng chỉ ~2,75 kHz, giật 100–570 µs).
// Chỉ IMU (SPI + ngắt DRDY) khởi tạo trên core 1.
static SemaphoreHandle_t initDone = nullptr;

// Log của ESP-IDF (WiFi, driver…) mặc định ghi ra UART0. UART0 ở đây được nối lại sang GPIO40/41 cho MTF-01P
// (Serial0), nên phải chuyển log sang USB-CDC (Serial) — nếu không, thông báo lỗi của hệ thống sẽ bị gửi thẳng vào
// chân RX của cảm biến. Không có máy tính cắm USB thì bỏ qua (không chờ).
static int logToUsb(const char* fmt, va_list ap) {
  char b[192];
  int n = vsnprintf(b, sizeof(b), fmt, ap);
  if (n > 0) { if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1; if (Serial.availableForWrite() >= n) Serial.write((const uint8_t*)b, n); }
  return n;
}

static void initCore0(void*) {
  Serial.begin(115200);
  esp_log_set_vprintf(logToUsb);
  delay(300);
  Serial.printf("\n%s v%s — %s, flash %u MB, PSRAM %u KB\n", FW_NAME, FW_VERSION,
                ESP.getChipModel(), ESP.getFlashChipSize() >> 20, ESP.getPsramSize() >> 10);

  Flight::beginMotors();    // ESC ở trạng thái dừng càng sớm càng tốt
  Beeper::begin();
  Led::begin();             // chỉ nạp màu + bảng mã; SPI3 khởi tạo khi LED_COUNT > 0 (trong task hệ thống, core 0)
  MissionStore::begin();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
  Wire.setTimeOut(5);
  gBaro.ok = Bmp280::begin();
  if (gBaro.ok) msgPush(0, "%s OK (0x%02X)%s", Bmp280::chipName(), Bmp280::addr, Bmp280::chip >= 2 ? " — 50 Hz" : "");
  else msgPush(2, "Baro (BMP280/388/390) không tìm thấy (0x76/0x77)");
  gMag.ok = Qmc5883p::begin();
  if (gMag.ok) msgPush(0, "%s OK (0x%02X)", Qmc5883p::chipName(), Qmc5883p::addr);
  else msgPush(2, "La bàn không tìm thấy (QMC5883P 0x2C / QMC5883L 0x0D) — kiểm tra dây SDA/SCL của module GPS");
  Battery::begin();
  Crsf::begin();
  Gps::begin();
  Mtf::begin();

  WebGcs::begin();
  Mavlink::begin();
  xSemaphoreGive(initDone);
  systemTask(nullptr);      // task này trở thành task hệ thống (core 0)
}

void setup() {
  msgQ = xQueueCreate(24, sizeof(Msg));
  paramsBegin();
  Blackbox::begin();        // cấp phát PSRAM trước WiFi
  FlightRec::begin();       // RTC: FC vừa khởi động lại khi đang bay? -> lưu flash + báo
  Flight::begin();          // IMU (SPI + ngắt DRDY) + task bay — trên core 1
  initDone = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(initCore0, "system", 8192, nullptr, 5, nullptr, CORE_SYSTEM);
  xSemaphoreTake(initDone, pdMS_TO_TICKS(15000));
}

void loop() {
  vTaskDelete(nullptr);   // mọi việc chạy trong task riêng
}
