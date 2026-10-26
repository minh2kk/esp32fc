#pragma once
namespace WebGcs {
  void begin();
  void loop();     // gọi trong task hệ thống: gửi telemetry, thông báo, dọn client
}
