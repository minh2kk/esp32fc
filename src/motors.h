#pragma once
#include <Arduino.h>

namespace Motors {
  enum Proto : uint8_t { PWM400 = 0, ONESHOT125 = 1, DSHOT300 = 2, DSHOT600 = 3, PWM_SYNC = 4 };
  void begin(uint8_t proto);
  // out: 0..1 cho mỗi động cơ; armed=false => xuất "stop" (PWM_MIN / DShot 0)
  // mapped = true: out[] theo VỊ TRÍ (M1 trước-trái...) -> đổi sang cổng ESC theo MOT_MAP1..4; false: out[] theo cổng
  void write(const float out[4], bool spinning, bool mapped = true);
  bool mapValid();
  bool fastLedc();                 // true: LEDC đang ghi thẳng thanh ghi (đã qua tự kiểm tra lúc khởi động)
  // ESC calibration (chỉ PWM/OneShot): xuất trực tiếp giá trị 0..1 (kể cả 1.0 = PWM_MAX)
  void writeRaw(float v);
  uint8_t proto();
  const char* protoName();
}
