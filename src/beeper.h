#pragma once
#include <Arduino.h>
// Còi báo (còi chủ động 5 V qua transistor NPN, chân BEEP_PIN, mức cao = kêu). Chạy trong task hệ thống (core 0).
namespace Beeper {
  enum Event : uint8_t { EV_ARM = 1, EV_DISARM, EV_GPS_FIX, EV_CRASH, EV_CONFIRM, EV_ERROR };
  void begin();
  void event(Event e);     // gọi được từ mọi task
  void update();           // ~100 Hz: mẫu kêu theo trạng thái (pin, mất sóng, tìm máy)
}
