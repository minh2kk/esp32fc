#pragma once
#include <Arduino.h>
#include "state.h"

// Kết quả AutoTune cho web
struct AtuneReport {
  uint8_t state = 0, axis = 0, prog = 0; float amp = 0;
  bool have = false, applied = false, saved = false;
  struct Ax { bool ok = false, limited = false; float A = 0, tauMs = 0, dMs = 0, r2 = 0, wcHz = 0, pm = 0; float oldG[5] = {}, newG[5] = {}; } ax[3];
};

namespace Flight {
  void begin();                    // khởi tạo IMU + tạo task bay trên core 1 (gọi từ core 1)
  void beginMotors();              // khởi tạo ESC (gọi từ core 0 để ngắt RMT/LEDC không nằm trên core 1)
  bool imuOk();
  void service();                  // gọi định kỳ từ task hệ thống: lưu tham số tự học (bù nhiệt, compassmot)
  bool compassMotStart(String& err);
  void compassMotCancel();
  uint32_t drdyCount();

  // Hiệu chuẩn (gọi từ web, thực thi trong task bay)
  bool requestGyroCal();
  bool requestLevelCal();
  bool acc6Start();
  bool acc6Capture(uint8_t pos);   // 0:+Z 1:-Z 2:+X 3:-X 4:+Y 5:-Y
  void calCancel();
  bool magCalStart();
  bool magCalFinish(String& result);

  // Xử lý mẫu la bàn (gọi từ task hệ thống)
  void processMag(float x, float y, float z);
  void processBaro(float pressPa, float tempC);
  void baroZero();

  // Động cơ
  bool motorTest(int motor, float value, String& err, bool port = false);   // motor 0 = tất cả, value 0..0.4; port = theo cổng ESC
  void motorStop();
  bool escCalBegin(String& err);
  void escCalSet(float v);
  void escCalEnd();

  const char* modeName(uint8_t m);

  // Hiệu chuẩn optical flow (kết quả báo qua thông báo + tham số FLOW_*)
  bool flowCalStart(String& err);
  void flowCalFinish();
  void flowCalCancel();

  // AutoTune: kết quả lần gần nhất; lưu (áp dụng) khi đã DISARM
  const AtuneReport& atuneReport();
  bool atuneSave(String& err);

  // Phổ gyro (dB) của bộ phân tích notch động: n <= 64 bin, fs = tần số mẫu phân tích
  bool dynSpectrum(int axis, float* out, int n, float& fs);
}
