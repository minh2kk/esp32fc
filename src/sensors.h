#pragma once
#include <Arduino.h>
#include "state.h"

// ---------- ICM45686 (SPI) ----------
namespace Icm45686 {
  // 1600 hoặc 3200; gLpf/aLpf: lọc chống chồng phổ trong chip (0 tắt, 1..3 = ODR/4, /8, /16); true nếu WHO_AM_I đúng
  bool begin(uint32_t odrHz, uint8_t gLpf = 1, uint8_t aLpf = 2);
  bool read(int16_t acc[3], int16_t gyr[3], int16_t& temp);
  uint8_t whoAmI();
  constexpr float ACC_LSB_PER_G   = 1024.0f;   // ±32 g (rung mạnh từng làm ±16 g bão hòa — blackbox 14/10/2026)
  constexpr float GYRO_LSB_PER_DPS = 16.4f;    // ±2000 dps
  extern volatile uint32_t drdyCount;
  extern volatile uint32_t spiTimeouts;        // số lần giao dịch SPI quá thời gian (bus kẹt) — bỏ mẫu thay vì treo
  extern uint32_t spiHz;                       // xung nhịp SPI đang dùng (20 MHz, hoặc 10 MHz nếu kiểm tra lỗi)
  extern int8_t lpfBoot[2], lpfNow[2];          // lọc trong chip gyro/accel: giá trị lúc bật nguồn và sau khi đặt (-1 = đọc lỗi)
}

// ---------- Baro (I2C): BMP280 / BMP388 / BMP390, tự nhận ----------
namespace Bmp280 {
  bool begin();
  bool read(float& pressPa, float& tempC);   // false nếu chưa có mẫu mới
  extern uint8_t addr;
  extern uint8_t chip;                       // 0 không có, 1 BMP280, 2 BMP388, 3 BMP390
  const char* chipName();
  uint16_t pollMs();                         // chu kỳ kiểm tra mẫu mới
}

// ---------- La bàn I2C: QMC5883P (0x2C) hoặc QMC5883L (0x0D), tự nhận ----------
namespace Qmc5883p {
  bool begin();
  const char* chipName();
  extern uint8_t addr;
  bool read(float& x, float& y, float& z);   // Gauss, trục cảm biến
}

// ---------- Pin ----------
namespace Battery {
  void begin();
  void update();      // gọi ~50 Hz
}

// Quét I2C, trả về chuỗi địa chỉ tìm thấy (để hiển thị trên web)
String i2cScan();
