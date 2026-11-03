#pragma once
// Khung telemetry CRSF gửi về tay điều khiển (qua receiver ELRS). Thuần C++ để kiểm trên PC: test/crsf_tlm_test.cpp
// giải mã lại đúng như EdgeTX (đơn vị, thứ tự byte big-endian, CRC8 DVB-S2).
//
// Lịch gửi: 20 khung/s (mỗi 50 ms một khung), xoay vòng 10 ô theo mức cần cập nhật:
//   tư thế 4/10 (8 Hz — đường chân trời trên tay mượt), vario 2/10 (4 Hz — âm báo lên/xuống nhanh),
//   pin, chế độ bay, GPS, độ cao baro mỗi loại 1/10 (2 Hz). Không có GPS thì ô GPS gửi tư thế.
// Receiver ELRS giữ khung mới nhất của từng loại và gửi theo băng thông telemetry (Telem Ratio): link chậm hơn thì
// mỗi loại cập nhật thưa hơn, không bị dồn hàng đợi.
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace CrsfTlm {

constexpr uint8_t SYNC = 0xC8;
constexpr uint8_t T_GPS = 0x02, T_VARIO = 0x07, T_BATT = 0x08, T_BARO = 0x09, T_ATT = 0x1E, T_MODE = 0x21;

inline uint8_t crc8(const uint8_t* p, size_t n) {
  uint8_t c = 0;
  while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0xD5) : (uint8_t)(c << 1); }
  return c;
}

struct In {
  float vbat = 0, cellV = 0; uint8_t cells = 0; float pct = 0; bool perCell = true;
  float rollDeg = 0, pitchDeg = 0, yawDeg = 0;          // roll + = nghiêng phải, pitch + = ngóc mũi, yaw 0..360
  const char* fm = "";
  bool gpsOk = false; double lat = 0, lon = 0; float speedMs = 0, courseDeg = 0, gpsAltM = 0; uint8_t sats = 0;
  float vzMs = 0, altM = 0;                               // vận tốc đứng (+ lên), độ cao so với điểm ARM
};

enum Kind : uint8_t { K_ATT, K_BATT, K_VARIO, K_MODE, K_GPS, K_BARO };
constexpr uint8_t SCHED[10] = {K_ATT, K_BATT, K_ATT, K_VARIO, K_ATT, K_MODE, K_ATT, K_GPS, K_VARIO, K_BARO};

inline void be16(uint8_t* p, int32_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
inline void be32(uint8_t* p, int32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }
inline int32_t clampi(float v, float lo, float hi) { return (int32_t)lroundf(v < lo ? lo : v > hi ? hi : v); }

inline int frame(uint8_t* f, uint8_t type, const uint8_t* pl, uint8_t n) {
  f[0] = SYNC; f[1] = n + 2; f[2] = type; memcpy(f + 3, pl, n); f[3 + n] = crc8(f + 2, n + 1);
  return n + 4;
}

// Dựng khung cho ô lịch thứ slot. f: >= 64 byte. Trả về số byte (0 = không gửi).
inline int build(uint32_t slot, const In& in, uint8_t* f) {
  uint8_t k = SCHED[slot % 10], pl[32];
  if (k == K_GPS && !in.gpsOk) k = K_ATT;
  switch (k) {
    case K_ATT: {                                          // rad × 10000: pitch, roll, yaw (-π..π)
      float y = in.yawDeg > 180 ? in.yawDeg - 360 : in.yawDeg;
      const float k10 = 0.017453293f * 10000.0f;
      be16(pl, clampi(in.pitchDeg * k10, -32767, 32767)); be16(pl + 2, clampi(in.rollDeg * k10, -32767, 32767));
      be16(pl + 4, clampi(y * k10, -32767, 32767));
      return frame(f, T_ATT, pl, 6);
    }
    case K_BATT: {                                         // điện áp 0,1 V, dòng 0,1 A, đã dùng mAh (24 bit), % còn lại
      bool cell = in.perCell && in.cells > 0;
      be16(pl, clampi((cell ? in.cellV : in.vbat) * 10, 0, 65535));
      be16(pl + 2, 0); pl[4] = pl[5] = pl[6] = 0;         // không có cảm biến dòng
      pl[7] = (uint8_t)clampi(in.pct, 0, 100);
      return frame(f, T_BATT, pl, 8);
    }
    case K_VARIO:                                          // cm/s
      be16(pl, clampi(in.vzMs * 100, -32000, 32000));
      return frame(f, T_VARIO, pl, 2);
    case K_BARO: {                                         // dm + 10000 (bit 15 = 0); > 2276 m: m với bit 15 = 1
      float a = in.altM;
      uint16_t v = a < 2276.0f ? (uint16_t)clampi(a * 10 + 10000, 0, 32767) : (uint16_t)(0x8000 | (uint16_t)clampi(a, 0, 32767));
      be16(pl, v);
      return frame(f, T_BARO, pl, 2);
    }
    case K_MODE: {                                         // chuỗi kết thúc 0
      size_t n = strlen(in.fm); if (n > 15) n = 15;
      memcpy(pl, in.fm, n); pl[n] = 0;
      return frame(f, T_MODE, pl, (uint8_t)(n + 1));
    }
    case K_GPS: {                                          // độ × 1e7, km/h × 10, độ × 100, m + 1000, số vệ tinh
      be32(pl, (int32_t)llround(in.lat * 1e7)); be32(pl + 4, (int32_t)llround(in.lon * 1e7));
      be16(pl + 8, clampi(in.speedMs * 36.0f, 0, 65535));
      float c = fmodf(in.courseDeg, 360.0f); if (c < 0) c += 360.0f;
      be16(pl + 10, clampi(c * 100, 0, 35999));
      be16(pl + 12, clampi(in.gpsAltM + 1000, 0, 65535));
      pl[14] = in.sats;
      return frame(f, T_GPS, pl, 15);
    }
  }
  return 0;
}

}  // namespace CrsfTlm
