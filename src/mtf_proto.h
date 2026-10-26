#pragma once
// Bộ đọc giao thức cảm biến khoảng cách + optical flow (MicoAir MTF-01 / MTF-01P / MTF-02 và tương thích).
// Hỗ trợ cả 3 giao thức mà module có thể xuất (chọn bằng MicoAssistant, mặc định AUTO):
//   * MicoLink  : 0xEF dev sys msg seq len payload sum8      — msg 0x51 RANGE_SENSOR (20 byte)
//                 distance mm (0 = không có), dis_status 1 = dùng được, flow_vel x/y cm/s ở 1 m (= rad/s × 100)
//   * MSPv2     : '$' 'X' '<'|'>' flag func16 len16 payload crc8(DVB-S2)
//                 0x1F01 RANGEFINDER {u8 quality, i32 mm (<0 = ngoài tầm)}, 0x1F02 OPTIC_FLOW {u8 quality, i32 x, i32 y}
//   * MAVLink 1/2: DISTANCE_SENSOR (132, cm) và OPTICAL_FLOW (100; flow_rate rad/s nếu có, không thì flow_x/y)
// Thuần C++ (không phụ thuộc Arduino) để kiểm tra trên PC bằng gói thật: test/test_mtf.cpp
#include <stdint.h>
#include <string.h>

namespace MtfProto {

enum Proto : uint8_t { P_NONE = 0, P_MICOLINK = 1, P_MSP = 2, P_MAVLINK = 3 };
// Đơn vị flow thô tùy giao thức -> hiệu chuẩn lưu kèm "mã đơn vị" để không dùng nhầm
enum FlowUnit : uint8_t { FU_NONE = 0, FU_MICOLINK = 1, FU_MSP = 2, FU_MAV_RATE = 3, FU_MAV_PIX = 4 };

struct Dist { bool fresh = false; float m = 0; bool ok = false; uint8_t strength = 0, precision = 0, status = 0, quality = 0; };
struct Flow { bool fresh = false; float x = 0, y = 0; bool ok = false; uint8_t quality = 0, status = 0, unit = FU_NONE; };

class Parser {
 public:
  Proto proto = P_NONE;         // giao thức của gói hợp lệ gần nhất
  uint32_t frames = 0, crcErr = 0, other = 0;
  Dist dist; Flow flow;

  // Đưa 1 byte vào; trả về true nếu vừa xong một gói hợp lệ có dữ liệu (dist hoặc flow mới)
  bool feed(uint8_t b) { bool any = false; process(b, any, 0); return any; }

 private:
  enum St : uint8_t { S_IDLE, S_MICO, S_MSP, S_MAV };
  St st_ = S_IDLE;
  uint8_t buf_[300]; int n_ = 0, need_ = 0;

  void start(St s, uint8_t b) { st_ = s; n_ = 0; buf_[n_++] = b; need_ = 0; }
  void reset() { st_ = S_IDLE; n_ = 0; }

  void process(uint8_t b, bool& any, int depth) {
    int r = 0;
    switch (st_) {
      case S_IDLE:
        if (b == 0xEF) start(S_MICO, b);
        else if (b == '$') start(S_MSP, b);
        else if (b == 0xFE || b == 0xFD) start(S_MAV, b);
        return;
      case S_MICO: r = micoByte(b); break;
      case S_MSP:  r = mspByte(b); break;
      case S_MAV:  r = mavByte(b); break;
    }
    if (r == 1) any = true;
    else if (r < 0 && depth < 3) resync(any, depth);   // gói hỏng / đầu gói giả: tìm lại đầu gói trong phần đã nhận
  }
  // Phát lại các byte sau byte đầu của gói hỏng (gói thật có thể bắt đầu ở giữa)
  void resync(bool& any, int depth) {
    uint8_t tmp[sizeof(buf_)]; int m = lastN_ - 1;
    if (m <= 0) return;
    memcpy(tmp, last_ + 1, m);
    for (int i = 0; i < m; i++) process(tmp[i], any, depth + 1);
  }
  uint8_t last_[300]; int lastN_ = 0;
  int fail() { memcpy(last_, buf_, n_); lastN_ = n_; reset(); return -1; }
  static uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
  static int16_t s16(const uint8_t* p) { return (int16_t)u16(p); }
  static uint32_t u32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
  static float f32(const uint8_t* p) { uint32_t v = u32(p); float f; memcpy(&f, &v, 4); return f; }

  // ---------- MicoLink ----------
  int micoByte(uint8_t b) {
    buf_[n_++] = b;
    if (n_ == 6) { if (b > 64) return fail(); need_ = 6 + b + 1; }
    if (n_ < 7 || n_ < need_) return 0;
    uint8_t sum = 0; for (int i = 0; i < need_ - 1; i++) sum += buf_[i];
    if (sum != buf_[need_ - 1]) { crcErr++; return fail(); }
    uint8_t msg = buf_[3], len = buf_[5];
    reset();
    frames++; proto = P_MICOLINK;
    if (msg != 0x51 || len < 18) { other++; return 0; }
    const uint8_t* p = buf_ + 6;
    uint32_t mm = u32(p + 4);
    dist.fresh = true; dist.m = mm * 0.001f; dist.strength = p[8]; dist.precision = p[9]; dist.status = p[10];
    dist.quality = p[8]; dist.ok = mm > 0 && p[10] == 1;
    flow.fresh = true; flow.x = s16(p + 12) * 0.01f; flow.y = s16(p + 14) * 0.01f;   // cm/s @1 m -> rad/s
    flow.quality = p[16]; flow.status = p[17]; flow.ok = p[17] == 1; flow.unit = FU_MICOLINK;
    return 1;
  }

  // ---------- MSPv2 ----------
  static uint8_t crc8dvb(uint8_t crc, uint8_t a) {
    crc ^= a;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    return crc;
  }
  int mspByte(uint8_t b) {
    buf_[n_++] = b;
    if (n_ == 2 && b != 'X') return fail();
    if (n_ == 3 && b != '<' && b != '>' && b != '!') return fail();
    if (n_ == 8) { int len = u16(buf_ + 6); if (len > 200) return fail(); need_ = 8 + len + 1; }
    if (n_ < 9 || n_ < need_) return 0;
    uint8_t crc = 0; for (int i = 3; i < need_ - 1; i++) crc = crc8dvb(crc, buf_[i]);
    if (crc != buf_[need_ - 1]) { crcErr++; return fail(); }
    uint16_t fn = u16(buf_ + 4), len = u16(buf_ + 6);
    reset();
    frames++; proto = P_MSP;
    const uint8_t* p = buf_ + 8;
    if (fn == 0x1F01 && len >= 5) {
      int32_t mm = (int32_t)u32(p + 1);
      dist.fresh = true; dist.quality = p[0]; dist.strength = p[0]; dist.precision = 0; dist.status = mm > 0;
      dist.m = mm > 0 ? mm * 0.001f : 0; dist.ok = mm > 0 && p[0] > 0;
      return 1;
    }
    if (fn == 0x1F02 && len >= 9) {
      flow.fresh = true; flow.quality = p[0]; flow.status = p[0] > 0;
      flow.x = (float)(int32_t)u32(p + 1); flow.y = (float)(int32_t)u32(p + 5);
      flow.ok = p[0] > 0; flow.unit = FU_MSP;
      return 1;
    }
    other++; return 0;
  }

  // ---------- MAVLink 1 / 2 ----------
  static void crcAcc(uint16_t& c, uint8_t d) { uint8_t t = d ^ (uint8_t)(c & 0xFF); t ^= (uint8_t)(t << 4); c = (uint16_t)((c >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4)); }
  int mavByte(uint8_t b) {
    buf_[n_++] = b;
    bool v2 = buf_[0] == 0xFD;
    int hdr = v2 ? 10 : 6;
    if (n_ == 2) need_ = hdr + b + 2;                  // độ dài chưa tính chữ ký
    if (v2 && n_ == 3) { if (b & ~0x01) return fail(); if (b & 0x01) need_ += 13; }   // cờ không tương thích lạ = gói giả
    if (n_ == hdr) {                                   // đã có mã gói: chỉ nhận 2 loại kiểm được CRC, còn lại bỏ ngay
      uint32_t id = v2 ? (buf_[7] | (buf_[8] << 8) | ((uint32_t)buf_[9] << 16)) : buf_[5];
      if (id != 100 && id != 132) { other++; return fail(); }
    }
    if (n_ < hdr || n_ < need_) return 0;
    int len = buf_[1];
    uint32_t msg = v2 ? (buf_[7] | (buf_[8] << 8) | ((uint32_t)buf_[9] << 16)) : buf_[5];
    uint8_t extra; int minLen;
    if (msg == 100) { extra = 175; minLen = 26; }
    else if (msg == 132) { extra = 85; minLen = 14; }
    else return fail();
    uint16_t crc = 0xFFFF;
    for (int i = 1; i < hdr + len; i++) crcAcc(crc, buf_[i]);
    crcAcc(crc, extra);
    if (crc != u16(buf_ + hdr + len)) { crcErr++; return fail(); }
    reset();
    frames++; proto = P_MAVLINK;
    uint8_t p[40]; memset(p, 0, sizeof(p));             // MAVLink 2 cắt các byte 0 ở cuối -> điền lại
    memcpy(p, buf_ + hdr, len < 40 ? len : 40);
    (void)minLen;
    if (msg == 132) {
      uint16_t cm = u16(p + 8), mn = u16(p + 4), mx = u16(p + 6);
      uint8_t orient = p[12], sq = len >= 39 ? p[38] : 0;
      if (orient != 25 && orient != 0) { other++; return 0; }   // chỉ nhận cảm biến hướng xuống (25) / không ghi
      dist.fresh = true; dist.m = cm * 0.01f; dist.strength = sq; dist.quality = sq; dist.precision = p[13]; dist.status = 1;
      dist.ok = cm > 0 && cm >= mn && (mx == 0 || cm <= mx) && !(len >= 39 && sq == 1);
      return 1;
    }
    // OPTICAL_FLOW
    float rx = f32(p + 26), ry = f32(p + 30);
    bool hasRate = len > 26 && (rx != 0 || ry != 0);
    flow.fresh = true; flow.quality = p[25]; flow.status = p[25] > 0; flow.ok = p[25] > 0;
    if (hasRate) { flow.x = rx; flow.y = ry; flow.unit = FU_MAV_RATE; }
    else { flow.x = s16(p + 20); flow.y = s16(p + 22); flow.unit = FU_MAV_PIX; }
    float gd = f32(p + 16);                             // ground_distance (m), < 0 = không có
    if (gd > 0.01f && !dist.fresh) { dist.fresh = true; dist.m = gd; dist.ok = true; dist.status = 1; dist.quality = p[25]; }
    return 1;
  }
};

// Gói HEARTBEAT MicoLink (máy chủ -> module): ở chế độ AUTO, một loạt heartbeat ~50 Hz làm module chuyển sang
// phát MicoLink (đơn vị flow đã biết). Trả về độ dài gói (20 byte).
inline int micoHeartbeat(uint8_t* out, uint8_t seq, uint32_t ms) {
  uint8_t p[13] = {(uint8_t)ms, (uint8_t)(ms >> 8), (uint8_t)(ms >> 16), (uint8_t)(ms >> 24), 30, 0, 1, 0, 1, 0, 0, 0, 0};
  int n = 0;
  out[n++] = 0xEF; out[n++] = 1; out[n++] = 0; out[n++] = 1; out[n++] = seq; out[n++] = 13;
  memcpy(out + n, p, 13); n += 13;
  uint8_t sum = 0; for (int i = 0; i < n; i++) sum += out[i];
  out[n++] = sum;
  return n;
}

}  // namespace MtfProto
