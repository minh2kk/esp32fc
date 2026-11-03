#pragma once
// Dải LED WS2812B: màu từng pixel do người dùng đặt (lưu NVS), hiệu ứng, màu theo trạng thái bay, cảnh báo đè.
// Phát qua SPI3 + DMA (4 kênh RMT TX của ESP32-S3 đã dành cho ESC DShot / PWM đồng bộ):
//   * mỗi bit WS2812 = 3 bit SPI ở 2,5 MHz (0 -> 100, 1 -> 110), bảng mã sẵn 256 x 3 byte;
//   * chạy trong task hệ thống (core 0) 50 Hz, chỉ tính lại / gửi khi khung đổi (tĩnh: làm tươi 2 Hz);
//   * DMA tự phát, CPU không chờ — ~5–20 µs mỗi khung với 64 LED; LED_COUNT = 0 thì không làm gì.
#include <Arduino.h>

namespace Led {
  constexpr int MAXN = 64;
  void begin();                                   // gọi từ core 0 (ngắt SPI gắn vào core 0)
  void service();                                 // task hệ thống, gọi thường xuyên (tự giới hạn 50 Hz)
  // Màu tự đặt: RGB liên tiếp, n pixel. Áp dụng ngay; lưu flash khi DISARM (hoãn 1 s sau lần đổi cuối).
  void setPixels(const uint8_t* rgb, int n);
  int  getPixels(uint8_t* rgb);                   // trả về MAXN, chép MAXN*3 byte
  bool active();
}
