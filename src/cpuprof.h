#pragma once
// Đo tải CPU: (1) % thời gian từng task FreeRTOS trên mỗi core (số đếm runtime của FreeRTOS),
// (2) thời gian từng chặng của vòng attitude (core 0) và task hệ thống (đếm chu kỳ CPU, gần như không tốn gì).
// Chặng vòng rate (core 1) đã có sẵn trong telemetry (gFc.loopStage).
#include <Arduino.h>

namespace CpuProf {

// Chặng vòng attitude 500 Hz
enum : uint8_t { AT_IMU_AHRS, AT_ALT, AT_NAV_EST, AT_RC_ARM, AT_SAFETY, AT_NAV_CTRL, AT_OUT, AT_N };
// Chặng task hệ thống (core 0, ưu tiên thấp)
enum : uint8_t { SY_CRSF, SY_GPS_MTF, SY_I2C, SY_BLACKBOX, SY_WEB, SY_MAVLINK, SY_OTHER, SY_N };

extern volatile float atUs[AT_N];      // µs trung bình mỗi vòng (cập nhật 1 lần/giây)
extern volatile float syUs[SY_N];      // µs mỗi giây (tổng thời gian chặng trong 1 s)
void atPublish(const uint32_t cyc[AT_N], uint32_t loops);    // gọi 1 lần/giây từ vòng attitude
void syAdd(uint8_t k, uint32_t cycles);                      // cộng dồn chu kỳ cho chặng task hệ thống

// Bảng task FreeRTOS. Lấy bảng phải khóa nhân FreeRTOS vài chục µs (ngắt IMU ở core 1 phải chờ), nên chỉ chạy khi
// có trình duyệt mở bảng CPU và máy đang DISARM. Trả về số byte JSON ghi vào out (0 = chưa có).
int json(char* out, size_t n, bool withTasks);

} // namespace CpuProf
