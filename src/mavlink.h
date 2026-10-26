#pragma once
#include <Arduino.h>
namespace Mavlink {
  void begin();                                 // sau khi WiFi đã chạy
  void loop();                                  // gọi từ task hệ thống (~1 kHz)
  void statusText(uint8_t sev, const char* m);  // chuyển thông báo FC sang STATUSTEXT
  bool connected();
  uint32_t txCount();
  uint32_t rxCount();
}
