#pragma once
// Blackbox: ghi dữ liệu bay tốc độ cao vào PSRAM (vòng tròn, nén delta + varint),
// tự lưu sang phân vùng flash ~8 MB sau khi DISARM (phần cuối chuyến trước, rút pin giữa chừng vẫn giữ phần đã ghi), tải về qua web (/bb?src=ram|flash).
#include <Arduino.h>

namespace Blackbox {

constexpr int NF = 72;          // số trường mỗi khung

// Chỉ số trường (khớp bảng FIELDS trong blackbox.cpp)
enum : uint8_t {
  F_TIME = 0,
  F_GYRO_RAW = 1,               // 1..3  gyro thô (deg/s x10) roll, pitch, yaw
  F_GYRO = 4,                   // 4..6  gyro đã lọc
  F_SP = 7,                     // 7..9  setpoint rate
  F_P = 10, F_I = 13, F_D = 16, F_F = 19,   // thành phần PID (x10000)
  F_MOT = 22,                   // 22..25 motor (x1000)
  F_THR = 26,
  F_ACC = 27,                   // 27..29 accel (g x1000)
  F_ROLL = 30, F_PITCH = 31, F_YAW = 32,
  F_ALT = 33, F_VZ = 34, F_ALT_TGT = 35,
  F_NOTCH = 36,                 // 36..38 tần số notch động trục roll
  F_VBAT = 39, F_FLAGS = 40, F_POS_N = 41, F_POS_E = 42, F_LOOP_US = 43,
  F_RF_AGL = 44, F_FLOW_VX = 45, F_FLOW_VY = 46, F_ALT_CTRL = 47,   // laser AGL, vận tốc flow (thân), độ cao bộ giữ đang dùng
  F_BARO_ALT = 48, F_BARO_T = 49, F_GPS_ALT = 50, F_RC_THR = 51,     // baro thô, nhiệt baro, độ cao GPS (so điểm ARM), cần ga
  // Chẩn đoán theo chế độ bay (19/10/2026). Trường chậm: nhờ khung 'Q' gần như không tốn byte khi không đổi.
  F_ANG_TGT = 52,               // 52..53 góc mục tiêu vòng góc roll, pitch (deg x100) — ANGLE/AltHold/PosHold
  F_ANG_I = 54,                 // 54..55 I vòng góc (deg/s x10): lệch trọng tâm / cân bằng accel
  F_VZ_SP = 56,                 // vận tốc đứng mong muốn của AltHold (m/s x100)
  F_VEL_N = 57, F_VEL_E = 58,   // vận tốc ước lượng (m/s x100)
  F_TGT_N = 59, F_TGT_E = 60,   // điểm giữ / đích (m x10)
  F_VSP_N = 61, F_VSP_E = 62,   // vận tốc mong muốn của bộ giữ vị trí (m/s x100)
  F_NAV_F = 63,                 // navFlags (bit 32 đang giữ vị trí, 128 đang gạt cần / phanh)
  F_GPS_SATS = 64, F_GPS_HACC = 65,   // số vệ tinh, sai số vị trí GPS (m x10)
  F_YAW_SP = 66,                // hướng mục tiêu khi điều hướng tự quay mũi (deg x10, -1 = không)
  F_MAG = 67,                   // 3 trường: từ trường thân máy FLU đã hiệu chuẩn + bù motor (mG) — chẩn đoán nhiễu la bàn
  F_GPS_VN = 70, F_GPS_VE = 71, // vận tốc GPS gốc (m/s x100) — đo trễ GPS (GPS_DELAY_MS)
};

void begin();

// ---- core 1 (vòng rate) ----
bool wantLog();                 // tham số BB_RATE > 0 và bộ nhớ sẵn sàng
uint8_t divider();
void sessionStart(uint32_t odrHz, uint8_t div);
void log(const int32_t* v);
void sessionEnd();
// Vòng rate chỉ CHÉP khung vào hàng đợi (288 byte, ~1 µs); task "bbenc" ưu tiên thấp trên core 1 nén delta + varint
// và ghi PSRAM trong thời gian rảnh của vòng rate. Hàng đợi đầy (task bị chiếm lâu) thì bỏ khung, không chặn vòng bay.
void qStart(uint32_t odrHz, uint8_t div);
void qFrame(const int32_t* v);
void qEnd();
uint32_t qDropped();

// ---- core 0 ----
void loop();                    // gọi từ task hệ thống: kích hoạt lưu flash sau khi disarm
bool busy();                    // đang lưu flash (chặn arm)
uint8_t savePercent();          // tiến độ lưu 0..100
bool takeSaveDone();            // vừa lưu xong (đọc một lần) — còi báo đã rút pin được
void abortSave();
bool erase(String& err);
bool saveNow(String& err);
#ifdef BB_HOST_TEST
void testDoSave();
void testTail(float s);
void testReboot();
#endif

struct Status { uint8_t state; uint32_t used, cap, saved, savePct, frames; float seconds, savedSec; uint32_t flights, unsaved, partial; };
void status(Status& s);         // state: 0 tắt, 1 sẵn sàng, 2 đang ghi, 3 đang lưu flash

// ---- tải về ----
// src 0 = RAM (phiên đang có), 1 = flash (mọi chuyến đã lưu, cũ -> mới). Trả về tổng số byte (0 = không có).
size_t openDownload(int src);
size_t readDownload(uint8_t* buf, size_t maxLen, size_t index);
bool downloading();             // đang có trình duyệt tải log (web giảm telemetry, không đóng client chậm)
uint8_t downloadPct();

}  // namespace Blackbox
