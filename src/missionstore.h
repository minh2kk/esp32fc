#pragma once
// Kho mission (NVS) + vị trí người cho follow-me. An toàn đa luồng (spinlock, chép nguyên khối ~1 KB, vài µs).
#include <Arduino.h>
#include "mission.h"

namespace MissionStore {
  void begin();                                        // nạp mission đã lưu từ NVS
  bool set(const Mis::Plan& p, bool save, String& err); // đặt mission mới (tăng ver); save = ghi NVS
  void get(Mis::Plan& out);
  void service();                                      // lưu NVS đã hoãn (khi nạp mission lúc đang bay)
  uint16_t version();
  uint8_t count();
  // Follow-me: vị trí + vận tốc người (từ MAVLink FOLLOW_TARGET hoặc web)
  void setFollow(double lat, double lon, float vn, float ve);
  bool getFollow(double& lat, double& lon, float& vn, float& ve, uint32_t& ageMs);
}
