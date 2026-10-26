#pragma once
// MAVLink v2 tối giản (không cần thư viện): đóng gói gửi + bộ tách gói nhận (v1 và v2), CRC X.25 với CRC_EXTRA.
// Bố cục payload và CRC_EXTRA lấy từ pymavlink (common.xml); kiểm chứng ở test/mav_check.py (pymavlink giải mã
// gói do mã này tạo, và mã này giải mã gói do pymavlink tạo).
#include <stdint.h>
#include <string.h>

namespace Mav {

enum : uint32_t {
  HEARTBEAT = 0, SYS_STATUS = 1, PARAM_REQUEST_READ = 20, PARAM_REQUEST_LIST = 21, PARAM_VALUE = 22, PARAM_SET = 23,
  GPS_RAW_INT = 24, ATTITUDE = 30, GLOBAL_POSITION_INT = 33, MISSION_ITEM = 39, MISSION_REQUEST = 40,
  MISSION_SET_CURRENT = 41, MISSION_CURRENT = 42, MISSION_REQUEST_LIST = 43, MISSION_COUNT = 44, MISSION_CLEAR_ALL = 45,
  MISSION_ITEM_REACHED = 46, MISSION_ACK = 47, MISSION_REQUEST_INT = 51, RC_CHANNELS = 65, REQUEST_DATA_STREAM = 66,
  MISSION_ITEM_INT = 73, VFR_HUD = 74, COMMAND_INT = 75, COMMAND_LONG = 76, COMMAND_ACK = 77, FOLLOW_TARGET = 144,
  BATTERY_STATUS = 147, AUTOPILOT_VERSION = 148, HOME_POSITION = 242, EXTENDED_SYS_STATE = 245, STATUSTEXT = 253,
};

// {msgid, crc_extra, độ dài payload đầy đủ (kể cả phần mở rộng)}
struct MsgInfo { uint32_t id; uint8_t crc; uint8_t len; };
static const MsgInfo INFO[] = {
  {HEARTBEAT, 50, 9}, {SYS_STATUS, 124, 43}, {PARAM_REQUEST_READ, 214, 20}, {PARAM_REQUEST_LIST, 159, 2},
  {PARAM_VALUE, 220, 25}, {PARAM_SET, 168, 23}, {GPS_RAW_INT, 24, 52}, {ATTITUDE, 39, 28}, {GLOBAL_POSITION_INT, 104, 28},
  {MISSION_ITEM, 254, 38}, {MISSION_REQUEST, 230, 5}, {MISSION_SET_CURRENT, 28, 4}, {MISSION_CURRENT, 28, 6},
  {MISSION_REQUEST_LIST, 132, 3}, {MISSION_COUNT, 221, 5}, {MISSION_CLEAR_ALL, 232, 3}, {MISSION_ITEM_REACHED, 11, 2},
  {MISSION_ACK, 153, 4}, {MISSION_REQUEST_INT, 196, 5}, {RC_CHANNELS, 118, 42}, {REQUEST_DATA_STREAM, 148, 6},
  {MISSION_ITEM_INT, 38, 38}, {VFR_HUD, 20, 20}, {COMMAND_INT, 158, 35}, {COMMAND_LONG, 152, 33}, {COMMAND_ACK, 143, 10},
  {FOLLOW_TARGET, 127, 93}, {BATTERY_STATUS, 154, 54}, {AUTOPILOT_VERSION, 178, 78}, {HOME_POSITION, 104, 60},
  {EXTENDED_SYS_STATE, 130, 2}, {STATUSTEXT, 83, 54},
};
inline const MsgInfo* info(uint32_t id) {
  for (const auto& m : INFO) if (m.id == id) return &m;
  return nullptr;
}

inline void crcAcc(uint16_t& c, uint8_t b) {
  uint8_t t = b ^ (uint8_t)(c & 0xFF);
  t ^= (uint8_t)(t << 4);
  c = (uint16_t)((c >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

// ---- Ghi payload (little-endian, ESP32 và x86 đều LE) ----
struct W {
  uint8_t b[255]; uint8_t n = 0;
  W() { memset(b, 0, sizeof(b)); }
  template <class T> W& at(uint8_t off, T v) { memcpy(b + off, &v, sizeof(T)); if (off + sizeof(T) > n) n = off + sizeof(T); return *this; }
  W& str(uint8_t off, const char* s, uint8_t maxLen) { size_t l = strnlen(s, maxLen); memcpy(b + off, s, l); if (off + maxLen > n) n = off + maxLen; return *this; }
};

// Đóng khung MAVLink v2. Trả về độ dài gói trong out (>= 12 + 255 byte).
inline int frame(uint8_t* out, uint8_t& seq, uint8_t sys, uint8_t comp, uint32_t id, const W& w) {
  const MsgInfo* mi = info(id);
  if (!mi) return 0;
  uint8_t len = mi->len;
  while (len > 1 && w.b[len - 1] == 0) len--;          // v2: bỏ byte 0 ở cuối
  out[0] = 0xFD; out[1] = len; out[2] = 0; out[3] = 0; out[4] = seq++; out[5] = sys; out[6] = comp;
  out[7] = id & 0xFF; out[8] = (id >> 8) & 0xFF; out[9] = (id >> 16) & 0xFF;
  memcpy(out + 10, w.b, len);
  uint16_t c = 0xFFFF;
  for (int i = 1; i < 10 + len; i++) crcAcc(c, out[i]);
  crcAcc(c, mi->crc);
  out[10 + len] = c & 0xFF; out[11 + len] = c >> 8;
  return 12 + len;
}

// ---- Tách gói nhận ----
struct Msg { uint32_t id; uint8_t sys, comp, len; uint8_t p[255]; };   // p đã đệm 0 tới độ dài đầy đủ
template <class T> inline T rd(const Msg& m, uint8_t off) { T v; memcpy(&v, m.p + off, sizeof(T)); return v; }

class Parser {
 public:
  uint32_t crcErr = 0, ok = 0;
  // Trả về true khi đã có một gói hợp lệ trong m
  bool push(uint8_t c, Msg& m) {
    switch (st) {
      case 0:
        if (c == 0xFD || c == 0xFE) { v2 = c == 0xFD; i = 0; st = 1; buf[i++] = c; }
        return false;
      case 1:
        buf[i++] = c;
        hdr = v2 ? 10 : 6;
        if (i == 2) plen = c;
        if (i == hdr) {
          if (v2 && (buf[2] & ~1)) { st = 0; return false; }   // cờ không hỗ trợ (chữ ký)
          need = hdr + plen + 2 + (v2 && (buf[2] & 1) ? 13 : 0);
          st = 2;
        }
        return false;
      case 2:
        buf[i++] = c;
        if (i < need) return false;
        st = 0;
        uint32_t id = v2 ? (buf[7] | (buf[8] << 8) | ((uint32_t)buf[9] << 16)) : buf[5];
        const MsgInfo* mi = info(id);
        if (!mi) return false;
        uint16_t crc = 0xFFFF;
        for (int k = 1; k < hdr + plen; k++) crcAcc(crc, buf[k]);
        crcAcc(crc, mi->crc);
        if ((crc & 0xFF) != buf[hdr + plen] || (crc >> 8) != buf[hdr + plen + 1]) { crcErr++; return false; }
        m.id = id; m.sys = v2 ? buf[5] : buf[3]; m.comp = v2 ? buf[6] : buf[4]; m.len = plen;
        memset(m.p, 0, sizeof(m.p));
        memcpy(m.p, buf + hdr, plen > 255 ? 255 : plen);
        ok++;
        return true;
    }
    return false;
  }
 private:
  uint8_t buf[300]; int i = 0, st = 0, hdr = 10, need = 0; uint8_t plen = 0; bool v2 = true;
};

}  // namespace Mav
