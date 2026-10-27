// BMP280 + QMC5883P trên bus I2C chung (SDA 8 / SCL 9, 400 kHz) + đo pin
#include "sensors.h"
#include "config.h"
#include "params.h"
#include <Wire.h>

static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

String i2cScan() {
  String s;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      char t[8]; snprintf(t, sizeof(t), "0x%02X ", a); s += t;
    }
  }
  return s.length() ? s : String("(không có)");
}

// =====================================================================
namespace Bmp280 {
// Tên namespace giữ nguyên cho tương thích; hỗ trợ BMP280 và BMP388 / BMP390 (tự nhận, ưu tiên BMP3xx).
uint8_t addr = 0x76;
uint8_t chip = 0;          // 0 không có, 1 BMP280, 2 BMP388, 3 BMP390
static uint16_t T1, P1;
static int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;

const char* chipName() { return chip == 3 ? "BMP390" : chip == 2 ? "BMP388" : chip == 1 ? "BMP280" : "—"; }
uint16_t pollMs() { return chip >= 2 ? 5 : 40; }   // BMP3xx: kiểm tra cờ dữ liệu mới mỗi 5 ms (50 Hz, trễ <= 5 ms)

static bool begin280() {
  uint8_t id = 0;
  for (uint8_t a : {0x76, 0x77}) {
    if (i2cRead(a, 0xD0, &id, 1) && (id == 0x58 || id == 0x60)) { addr = a; break; }
    id = 0;
  }
  if (!id) return false;
  i2cWrite(addr, 0xE0, 0xB6);      // soft reset
  delay(5);
  uint8_t c[24];
  if (!i2cRead(addr, 0x88, c, 24)) return false;
  auto u16 = [&](int i) { return (uint16_t)(c[i] | (c[i + 1] << 8)); };
  T1 = u16(0);  T2 = (int16_t)u16(2);  T3 = (int16_t)u16(4);
  P1 = u16(6);  P2 = (int16_t)u16(8);  P3 = (int16_t)u16(10);
  P4 = (int16_t)u16(12); P5 = (int16_t)u16(14); P6 = (int16_t)u16(16);
  P7 = (int16_t)u16(18); P8 = (int16_t)u16(20); P9 = (int16_t)u16(22);
  // osrs_p x16 (nhiễu thấp) + IIR trong chip theo BARO_IIR (mặc định x4: trễ ~0,15 s thay vì ~0,6 s của x16).
  // Bộ ước lượng độ cao mô phỏng đúng bộ lọc này để bù trễ, accel lo phần nhanh.
  int iir = (int)PRM(BARO_IIR);
  uint8_t code = iir >= 16 ? 4 : iir >= 8 ? 3 : iir >= 4 ? 2 : iir >= 2 ? 1 : 0;
  i2cWrite(addr, 0xF5, (uint8_t)(code << 2));   // t_sb 0.5 ms
  i2cWrite(addr, 0xF4, 0x57);      // osrs_t x2, osrs_p x16, normal mode  (~26 Hz)
  return true;
}

static bool read280(float& pressPa, float& tempC) {
  uint8_t d[6];
  if (!i2cRead(addr, 0xF7, d, 6)) return false;
  int32_t adcP = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
  int32_t adcT = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
  if (adcP == 0x80000 || adcT == 0x80000) return false;

  double v1 = (adcT / 16384.0 - T1 / 1024.0) * T2;
  double v2 = (adcT / 131072.0 - T1 / 8192.0);
  v2 = v2 * v2 * T3;
  double tFine = v1 + v2;
  tempC = (float)(tFine / 5120.0);

  v1 = tFine / 2.0 - 64000.0;
  v2 = v1 * v1 * P6 / 32768.0;
  v2 = v2 + v1 * P5 * 2.0;
  v2 = v2 / 4.0 + P4 * 65536.0;
  v1 = (P3 * v1 * v1 / 524288.0 + P2 * v1) / 524288.0;
  v1 = (1.0 + v1 / 32768.0) * P1;
  if (v1 == 0) return false;
  double p = 1048576.0 - adcP;
  p = (p - v2 / 4096.0) * 6250.0 / v1;
  v1 = P9 * p * p / 2147483648.0;
  v2 = p * P8 / 32768.0;
  p = p + (v1 + v2 + P7) / 16.0;
  pressPa = (float)p;
  return pressPa > 30000 && pressPa < 120000;
}

// ---------------- BMP388 / BMP390 ----------------
// Cấu hình kiểu "drone" của Bosch: áp suất x8, nhiệt x1, ODR 50 Hz (đo ~19 ms), IIR theo BARO_IIR.
// IIR của chip: y = (y·c + x)/(c + 1) -> đúng mô hình bộ ước lượng với hệ số (c + 1) = BARO_IIR.
static double bT1, bT2, bT3, bP1, bP2, bP3, bP4, bP5, bP6, bP7, bP8, bP9, bP10, bP11;

static bool begin3(uint8_t a, uint8_t id) {
  addr = a;
  i2cWrite(addr, 0x7E, 0xB6);                       // soft reset
  delay(10);
  uint8_t st = 0;
  for (int i = 0; i < 20 && !(i2cRead(addr, 0x03, &st, 1) && (st & 0x10)); i++) delay(2);   // cmd_rdy
  uint8_t c[21];
  if (!i2cRead(addr, 0x31, c, 21)) return false;
  auto u16 = [&](int i) { return (uint16_t)(c[i] | (c[i + 1] << 8)); };
  auto s16 = [&](int i) { return (int16_t)(c[i] | (c[i + 1] << 8)); };
  bT1 = u16(0) * 256.0;                 // / 2^-8
  bT2 = u16(2) / 1073741824.0;          // / 2^30
  bT3 = (int8_t)c[4] / 281474976710656.0;          // / 2^48
  bP1 = (s16(5) - 16384.0) / 1048576.0;            // (P1 - 2^14) / 2^20
  bP2 = (s16(7) - 16384.0) / 536870912.0;          // (P2 - 2^14) / 2^29
  bP3 = (int8_t)c[9] / 4294967296.0;               // / 2^32
  bP4 = (int8_t)c[10] / 137438953472.0;            // / 2^37
  bP5 = u16(11) * 8.0;                              // / 2^-3
  bP6 = u16(13) / 64.0;                             // / 2^6
  bP7 = (int8_t)c[15] / 256.0;                      // / 2^8
  bP8 = (int8_t)c[16] / 32768.0;                    // / 2^15
  bP9 = s16(17) / 281474976710656.0;               // / 2^48
  bP10 = (int8_t)c[19] / 281474976710656.0;        // / 2^48
  bP11 = (int8_t)c[20] / 36893488147419103232.0;   // / 2^65
  if (bT1 == 0 || bP5 == 0) return false;          // NVM hỏng
  int iir = (int)PRM(BARO_IIR);
  uint8_t code = iir >= 16 ? 4 : iir >= 8 ? 3 : iir >= 4 ? 2 : iir >= 2 ? 1 : 0;
  i2cWrite(addr, 0x1C, 0x03);           // osr_p x8, osr_t x1
  i2cWrite(addr, 0x1D, 0x02);           // ODR 50 Hz
  i2cWrite(addr, 0x1F, (uint8_t)(code << 1));
  i2cWrite(addr, 0x1B, 0x33);           // bật áp + nhiệt, normal mode
  delay(5);
  uint8_t err = 0;
  if (i2cRead(addr, 0x02, &err, 1) && (err & 0x04)) {   // conf_err: ODR không hợp lệ với OSR -> 25 Hz
    i2cWrite(addr, 0x1B, 0x00); i2cWrite(addr, 0x1D, 0x03); i2cWrite(addr, 0x1B, 0x33);
  }
  chip = id == 0x60 ? 3 : 2;
  return true;
}

static bool read3(float& pressPa, float& tempC) {
  uint8_t d[7];                                     // 0x03 status + 0x04..0x09 dữ liệu, một lần đọc
  if (!i2cRead(addr, 0x03, d, 7)) return false;
  if (!(d[0] & 0x20)) return false;                 // chưa có mẫu áp suất mới
  uint32_t up = (uint32_t)d[1] | ((uint32_t)d[2] << 8) | ((uint32_t)d[3] << 16);
  uint32_t ut = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16);
  double pd1 = ut - bT1, pd2 = pd1 * bT2;
  double t = pd2 + pd1 * pd1 * bT3;
  double t2 = t * t, t3 = t2 * t, p = up, p2 = p * p, p3 = p2 * p;
  double o1 = bP5 + bP6 * t + bP7 * t2 + bP8 * t3;
  double o2 = p * (bP1 + bP2 * t + bP3 * t2 + bP4 * t3);
  double o3 = p2 * (bP9 + bP10 * t) + p3 * bP11;
  tempC = (float)t;
  pressPa = (float)(o1 + o2 + o3);
  return pressPa > 30000 && pressPa < 120000;
}

bool begin() {
  chip = 0;
  for (uint8_t a : {0x77, 0x76}) {                  // BMP3xx trước (chip ID ở thanh ghi 0x00)
    uint8_t id = 0;
    if (i2cRead(a, 0x00, &id, 1) && (id == 0x50 || id == 0x60)) {
      if (begin3(a, id)) return true;
    }
  }
  if (begin280()) { chip = 1; return true; }
  return false;
}

bool read(float& pressPa, float& tempC) {
  if (chip >= 2) return read3(pressPa, tempC);
  if (chip == 1) return read280(pressPa, tempC);
  return false;
}
} // namespace Bmp280

// =====================================================================
// Tự nhận 2 loại la bàn hay gặp trên module GPS-compass:
//   QMC5883P (0x2C, ID 0x80)  — module đời mới
//   QMC5883L (0x0D, ID 0xFF)  — HGLRC M80/M100-5883, Matek M8Q/M10Q-5883 và đa số module cũ
namespace Qmc5883p {
static constexpr uint8_t ADDR_P = 0x2C, ADDR_L = 0x0D;
static uint8_t type = 0;          // 0 chưa có, 1 = P, 2 = L
uint8_t addr = 0;

bool begin() {
  uint8_t id = 0;
  if (i2cRead(ADDR_P, 0x00, &id, 1) && id == 0x80) {
    i2cWrite(ADDR_P, 0x0B, 0x80);      // soft reset
    delay(5);
    i2cWrite(ADDR_P, 0x29, 0x06);      // định nghĩa dấu trục X/Y/Z (theo datasheet)
    i2cWrite(ADDR_P, 0x0B, 0x08);      // set/reset on, dải ±8 G
    i2cWrite(ADDR_P, 0x0A, 0xCB);      // continuous, ODR 100 Hz, OSR1=8, OSR2=8
    delay(10);
    type = 1; addr = ADDR_P; return true;
  }
  id = 0;
  if (i2cRead(ADDR_L, 0x0D, &id, 1) && id == 0xFF) {
    i2cWrite(ADDR_L, 0x0A, 0x80);      // soft reset
    delay(5);
    i2cWrite(ADDR_L, 0x0B, 0x01);      // chu kỳ set/reset (datasheet khuyên 0x01)
    i2cWrite(ADDR_L, 0x09, 0x19);      // OSR 512 | ±8 G | ODR 100 Hz | continuous
    delay(10);
    type = 2; addr = ADDR_L; return true;
  }
  type = 0; addr = 0; return false;
}

const char* chipName() { return type == 1 ? "QMC5883P" : type == 2 ? "QMC5883L" : "La bàn"; }

bool read(float& x, float& y, float& z) {
  uint8_t st = 0, d[6];
  if (type == 1) {
    if (!i2cRead(ADDR_P, 0x09, &st, 1) || !(st & 0x01)) return false;   // chưa có mẫu mới
    if (!i2cRead(ADDR_P, 0x01, d, 6)) return false;
    constexpr float K = 1.0f / 3750.0f;                                  // ±8 G
    x = (int16_t)(d[0] | (d[1] << 8)) * K; y = (int16_t)(d[2] | (d[3] << 8)) * K; z = (int16_t)(d[4] | (d[5] << 8)) * K;
    return true;
  }
  if (type == 2) {
    if (!i2cRead(ADDR_L, 0x06, &st, 1) || !(st & 0x01)) return false;   // DRDY
    if (!i2cRead(ADDR_L, 0x00, d, 6)) return false;                      // đọc dữ liệu xóa DRDY
    if (st & 0x02) return false;                                         // tràn dải: bỏ mẫu
    constexpr float K = 1.0f / 3000.0f;                                  // ±8 G
    x = (int16_t)(d[0] | (d[1] << 8)) * K; y = (int16_t)(d[2] | (d[3] << 8)) * K; z = (int16_t)(d[4] | (d[5] << 8)) * K;
    return true;
  }
  return false;
}
} // namespace Qmc5883p

// =====================================================================
namespace Battery {
static float filt = 0;

void begin() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
  pinMode(PIN_VBAT, INPUT);
}

void update() {
  float v = analogReadMilliVolts(PIN_VBAT) / 1000.0f * PRM(BATT_SCALE);
  filt = (filt <= 0.1f) ? v : filt + 0.1f * (v - filt);
  gBatt.voltage = filt;

  uint8_t cells = (uint8_t)PRM(BATT_CELLS);
  if (cells == 0) {
    static uint8_t autoCells = 0;
    if (filt < 2.5f) autoCells = 0;                       // chỉ cấp nguồn USB
    else if (autoCells == 0 && millis() > 3000) autoCells = (uint8_t)ceilf(filt / 4.35f);
    cells = autoCells;
  }
  gBatt.cells = cells;
  gBatt.cellV = cells ? filt / cells : 0;
  gBatt.pct = cells ? constrain((gBatt.cellV - 3.3f) / (4.2f - 3.3f) * 100.0f, 0.0f, 100.0f) : 0;
  gBatt.warn = cells && gBatt.cellV < PRM(BATT_WARN);
  gBatt.crit = cells && gBatt.cellV < PRM(BATT_CRIT);
}
} // namespace Battery
