#pragma once
#include <Arduino.h>

namespace Crsf {
  void begin();
  void poll();              // đọc UART, cập nhật gRc
  void sendTelemetry();     // gọi ~ mỗi 20–50 ms, luân phiên các gói
  inline uint16_t toUs(uint16_t raw) { return (uint16_t)((raw - 992) * 5 / 8 + 1500); }
}
