// Xuất ESC: PWM 400 Hz / OneShot125 qua LEDC, DShot300/600 qua RMT (Arduino core 3.x)
#include "motors.h"
#include "config.h"
#include "params.h"
#include "fastmath.h"
#include <esp32-hal-periman.h>
#include <hal/ledc_ll.h>
#include <soc/ledc_struct.h>

namespace Motors {

static const uint8_t PINS[4] = {PIN_M1, PIN_M2, PIN_M3, PIN_M4};
static uint8_t gProto = DSHOT300;
static bool ready = false;

// ---------- LEDC ----------
static constexpr uint8_t LEDC_BITS = 14;
static uint32_t periodUs = 2500;

static void ledcUs(uint8_t pin, float us) {
  uint32_t duty = (uint32_t)(us / periodUs * ((1 << LEDC_BITS) - 1));
  ledcWrite(pin, duty);
}

// Ghi LEDC nhanh (vòng rate, mỗi mẫu IMU): ledcWrite tra bảng periman + gọi ledc_set_duty/ledc_update_duty của IDF
// (spinlock, trên flash) ×4 motor. Ở đây ghi thẳng thanh ghi duty + duty_start + low_speed_update — đúng các bước
// mà ledc_set_duty/ledc_update_duty làm; cấu hình fade đã được IDF đặt sẵn ở lần ledcWrite đầu tiên và không đổi.
// Lúc khởi động có tự kiểm tra (đọc lại thanh ghi duty); sai thì quay về ledcWrite.
static uint8_t ledcCh[4]; static bool ledcFast = false; static float dutyPerUs = 0;
static FC_HOT void ledcFastWrite(int m, float us) {
  uint32_t duty = (uint32_t)(us * dutyPerUs);
  ledc_channel_t ch = (ledc_channel_t)ledcCh[m];
  ledc_ll_set_duty_int_part(&LEDC, LEDC_LOW_SPEED_MODE, ch, duty);
  ledc_ll_set_duty_start(&LEDC, LEDC_LOW_SPEED_MODE, ch);
  ledc_ll_ls_channel_update(&LEDC, LEDC_LOW_SPEED_MODE, ch);
}
static bool ledcFastInit(float idleUs) {
  for (int m = 0; m < 4; m++) {
    auto* bus = (ledc_channel_handle_t*)perimanGetPinBus(PINS[m], ESP32_BUS_TYPE_LEDC);
    if (!bus || bus->channel >= SOC_LEDC_CHANNEL_NUM) return false;     // chỉ nhóm low-speed (S3 chỉ có nhóm này)
    ledcCh[m] = bus->channel;
  }
  dutyPerUs = ((1 << LEDC_BITS) - 1) / (float)periodUs;
  // tự kiểm tra: ghi một giá trị lạ qua đường nhanh, chờ > 2 chu kỳ, đọc lại thanh ghi duty đang chạy
  float testUs = idleUs - 3.0f;
  for (int m = 0; m < 4; m++) ledcFastWrite(m, testUs);
  delayMicroseconds(periodUs * 3 + 200);
  uint32_t want = (uint32_t)(testUs * dutyPerUs);
  bool ok = true;
  for (int m = 0; m < 4; m++) {
    uint32_t d = 0; ledc_ll_get_duty(&LEDC, LEDC_LOW_SPEED_MODE, (ledc_channel_t)ledcCh[m], &d);
    if (d != want) ok = false;
  }
  for (int m = 0; m < 4; m++) ledcUs(PINS[m], idleUs);                  // trả về giá trị dừng bằng đường chuẩn
  return ok;
}

// ---------- PWM đồng bộ qua RMT ----------
// PWM thường (LEDC 400 Hz) chạy theo đồng hồ riêng: giá trị mới phải chờ tới đầu chu kỳ sau (trung bình 1,25 ms,
// tối đa 2,5 ms) rồi mới bắt đầu xung. Ở chế độ này mỗi xung được phát NGAY khi vòng PID có giá trị mới (tối
// thiểu cách nhau 1/PWM_RATE và luôn dài hơn PWM_MAX + 100 µs để ESC phân biệt được các xung) -> bớt ~1,25 ms trễ
// mà ESC vẫn chỉ thấy PWM chuẩn 1000–2000 µs.
static constexpr uint32_t RMT_PWM_HZ = 1000000;  // tick 1 µs
static rmt_data_t pwmSym[4];
static uint32_t lastPulseUs = 0;
static void pwmSyncEmit(const float us[4]) {         // core 0 (task esc) — rmtWriteAsync tốn hàng chục µs mỗi kênh
  for (int m = 0; m < 4; m++) {
    pwmSym[m].level0 = 1; pwmSym[m].duration0 = (uint16_t)constrain(us[m], 800.0f, 2200.0f);
    pwmSym[m].level1 = 0; pwmSym[m].duration1 = 2;
    rmtWriteAsync(PINS[m], &pwmSym[m], 1);
  }
}
static FC_HOT bool pwmSyncDue() {                    // đã đủ khoảng cách giữa 2 xung chưa
  float rate = FM::clamp(PRM(PWM_RATE), 50.0f, 490.0f);
  uint32_t period = (uint32_t)(1e6f / rate), minGap = (uint32_t)PRM(PWM_MAX) + 100;
  if (period < minGap) period = minGap;
  uint32_t now = (uint32_t)esp_timer_get_time();
  if (now - lastPulseUs < period) return false;
  lastPulseUs = now;
  return true;
}
static void pwmSyncSend(const float us[4]) { if (pwmSyncDue()) pwmSyncEmit(us); }   // dùng khi khởi động / hiệu chuẩn

// ---- Task xuất ESC qua RMT trên core 0 ----
// Driver RMT của IDF đã cài ngắt trên core 0 (beginMotors chạy ở core 0). Vòng rate (core 1) chỉ chép giá trị mới
// vào hộp thư rồi đánh thức task này (~2 µs); việc gọi rmt_transmit ×4 (mutex, encoder, hàng đợi) chạy ở core 0.
// Nếu core 0 treo thì RMT vốn cũng không chạy được -> ESC mất xung -> tự dừng (giống trước).
static TaskHandle_t escTask = nullptr;
static portMUX_TYPE escMux = portMUX_INITIALIZER_UNLOCKED;
static float escUs[4]; static uint16_t escD[4];
static void dshotSend(uint8_t m, uint16_t value);
static void escLoop(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    float us[4]; uint16_t d[4];
    portENTER_CRITICAL(&escMux);
    memcpy(us, escUs, sizeof(us)); memcpy(d, escD, sizeof(d));
    portEXIT_CRITICAL(&escMux);
    if (gProto == PWM_SYNC) pwmSyncEmit(us);
    else for (int m = 0; m < 4; m++) dshotSend(m, d[m]);
  }
}

// ---------- DShot qua RMT ----------
static constexpr uint32_t RMT_HZ = 40000000;  // tick 25 ns
static uint16_t tBit, t1H, t0H;
static rmt_data_t frames[4][16];

static uint16_t dshotPacket(uint16_t value) {
  uint16_t p = (value << 1);  // bit telemetry = 0
  uint16_t crc = (p ^ (p >> 4) ^ (p >> 8)) & 0x0F;
  return (p << 4) | crc;
}

static void dshotSend(uint8_t m, uint16_t value) {
  uint16_t pk = dshotPacket(value);
  for (int i = 0; i < 16; i++) {
    bool one = pk & (0x8000 >> i);
    frames[m][i].level0 = 1;
    frames[m][i].duration0 = one ? t1H : t0H;
    frames[m][i].level1 = 0;
    frames[m][i].duration1 = tBit - frames[m][i].duration0;
  }
  rmtWriteAsync(PINS[m], frames[m], 16);
}

void begin(uint8_t proto) {
  gProto = proto > PWM_SYNC ? PWM400 : proto;
  ledcFast = false;
  if (gProto == PWM_SYNC) {
    for (auto p : PINS) {
      if (!rmtInit(p, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, RMT_PWM_HZ)) Serial.printf("RMT init lỗi trên GPIO %d\n", p);
      rmtSetEOT(p, LOW);
    }
    float z[4] = {PRM(PWM_MIN), PRM(PWM_MIN), PRM(PWM_MIN), PRM(PWM_MIN)};
    pwmSyncSend(z);
  } else if (gProto == PWM400 || gProto == ONESHOT125) {
    uint32_t freq = gProto == PWM400 ? 400 : 2000;
    periodUs = 1000000UL / freq;
    for (auto p : PINS) {
      ledcAttach(p, freq, LEDC_BITS);
      ledcUs(p, gProto == PWM400 ? PRM(PWM_MIN) : 125);
    }
    ledcFast = ledcFastInit(gProto == PWM400 ? PRM(PWM_MIN) : PRM(PWM_MIN) / 8.0f);
    if (!ledcFast) Serial.println("LEDC: ghi nhanh không qua được tự kiểm tra — dùng ledcWrite");
  } else {
    float bitUs = gProto == DSHOT600 ? 1.6667f : 3.3333f;
    tBit = (uint16_t)(bitUs * RMT_HZ / 1e6f + 0.5f);
    t1H = (uint16_t)(tBit * 0.75f);
    t0H = (uint16_t)(tBit * 0.375f);
    for (auto p : PINS) {
      if (!rmtInit(p, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, RMT_HZ)) {
        Serial.printf("RMT init lỗi trên GPIO %d\n", p);
      }
      rmtSetEOT(p, LOW);
    }
  }
  if (gProto == PWM_SYNC || gProto == DSHOT300 || gProto == DSHOT600)
    xTaskCreatePinnedToCore(escLoop, "esc", 3072, nullptr, configMAX_PRIORITIES - 1, &escTask, xPortGetCoreID());
  ready = true;
}
bool fastLedc() { return ledcFast; }

FC_INLINE float pwmUs(float v) {
  float mn = PRM(PWM_MIN), mx = PRM(PWM_MAX);
  if (gProto == ONESHOT125) { mn = mn / 8.0f; mx = mx / 8.0f; }  // 125..250 us
  return mn + constrain(v, 0.0f, 1.0f) * (mx - mn);
}

// MOT_MAPk = cổng ESC (1..4) của vị trí k. Không phải hoán vị hợp lệ -> dùng mặc định 1-2-3-4.
FC_HOT bool mapValid() {
  uint8_t seen = 0;
  for (int k = 0; k < 4; k++) { int p = (int)P[PRM_MOT_MAP1 + k]; if (p < 1 || p > 4) return false; seen |= 1 << (p - 1); }
  return seen == 0x0F;
}

// Gọi từ vòng rate (core 1) mỗi mẫu IMU -> IRAM, không gọi hàm trên flash ở đường chính.
FC_HOT void write(const float in[4], bool spinning, bool mapped) {
  if (!ready) return;
  float out[4] = {in[0], in[1], in[2], in[3]};
  if (mapped && mapValid()) for (int k = 0; k < 4; k++) out[(int)P[PRM_MOT_MAP1 + k] - 1] = in[k];
  if (gProto == PWM400 || gProto == ONESHOT125) {
    for (int m = 0; m < 4; m++) {
      float us = pwmUs(spinning ? FM::clamp(out[m], 0.0f, 1.0f) : 0.0f);
      if (ledcFast) ledcFastWrite(m, us); else ledcUs(PINS[m], us);
    }
    return;
  }
  // RMT: chép vào hộp thư cho task esc (core 0)
  if (gProto == PWM_SYNC && !pwmSyncDue()) return;
  portENTER_CRITICAL(&escMux);
  for (int m = 0; m < 4; m++) {
    float v = spinning ? FM::clamp(out[m], 0.0f, 1.0f) : 0.0f;
    escUs[m] = pwmUs(v);
    escD[m] = spinning ? (uint16_t)(48 + v * 1999.0f) : 0;          // DShot 48..2047, 0 = dừng
  }
  portEXIT_CRITICAL(&escMux);
  if (escTask) xTaskNotifyGive(escTask);
}

void writeRaw(float v) {
  if (!ready || gProto == DSHOT300 || gProto == DSHOT600) return;
  if (gProto == PWM_SYNC) { float us[4] = {pwmUs(v), pwmUs(v), pwmUs(v), pwmUs(v)}; pwmSyncSend(us); return; }
  for (int m = 0; m < 4; m++) ledcUs(PINS[m], pwmUs(v));
}

uint8_t proto() { return gProto; }
const char* protoName() {
  static const char* n[] = {"PWM400", "OneShot125", "DShot300", "DShot600", "PWM sync"};
  return n[gProto];
}

} // namespace Motors
