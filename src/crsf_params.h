#pragma once
// CRSF "device parameters": cho phép chỉnh PID / rates từ tay điều khiển (EdgeTX: SYS -> Tools -> ExpressLRS / Device
// hoặc script crossfire). Thuần C++ để kiểm tra trên PC (test/sim_crsf.cpp).
// Khung mở rộng: [0xC8][len][type][dest][origin][payload...][crc8(type..payload)]
//   0x28 PING (từ tay khiển) -> 0x29 DEVICE_INFO
//   0x2C PARAM_READ [số tham số][chunk] -> 0x2B PARAM_ENTRY [số][chunk còn lại][thư mục cha][kiểu][tên\0][giá trị...]
//   0x2D PARAM_WRITE [số][giá trị] -> ghi rồi gửi lại 0x2B
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace CrsfParams {

enum : uint8_t { T_PING = 0x28, T_INFO = 0x29, T_ENTRY = 0x2B, T_READ = 0x2C, T_WRITE = 0x2D };
enum : uint8_t { K_UINT8 = 0, K_FLOAT = 8, K_SELECT = 9, K_FOLDER = 11, K_INFO = 12, K_COMMAND = 13 };

struct Item { const char* name; int16_t prm; uint8_t kind; uint8_t dec; float step; const char* unit; uint8_t parent; };

// Giao diện cần nơi gọi cung cấp
struct Host {
  float (*get)(int prm);
  bool (*set)(int prm, float v);         // false = bị từ chối (vd đang ARM, ngoài dải)
  void (*range)(int prm, float& mn, float& mx, float& def);
  const char* (*command)(int idx, bool run);   // thực thi lệnh (run=true) và trả về dòng thông tin
  const char* (*info)(int idx);                // dòng chỉ đọc
};

inline uint8_t crc8(const uint8_t* p, int n) {
  uint8_t c = 0;
  while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0xD5) : (uint8_t)(c << 1); }
  return c;
}

class Menu {
 public:
  const Item* items; uint8_t n; const char* devName; Host h;
  Menu(const Item* it, uint8_t cnt, const char* name, Host host) : items(it), n(cnt), devName(name), h(host) {}

  // Xử lý một khung mở rộng đến (f trỏ tới byte địa chỉ). out nhận khung trả lời. Trả về độ dài (0 = không trả lời).
  int handle(const uint8_t* f, uint8_t* out, uint8_t self = 0xC8) {
    uint8_t type = f[2], dest = f[3], origin = f[4];
    if (dest != self && dest != 0x00) return 0;
    const uint8_t* pl = f + 5;
    int plen = f[1] - 4;
    if (type == T_PING) return deviceInfo(out, origin, self);
    if (type == T_READ && plen >= 2) return entry(out, origin, self, pl[0]);
    if (type == T_WRITE && plen >= 2) {
      uint8_t idx = pl[0];
      if (idx >= 1 && idx <= n) {
        const Item& it = items[idx - 1];
        if (it.kind == K_FLOAT && plen >= 5) {
          int32_t raw = (int32_t)((uint32_t)pl[1] << 24 | (uint32_t)pl[2] << 16 | (uint32_t)pl[3] << 8 | pl[4]);
          float v = raw / pow10(it.dec);
          h.set(it.prm, v);
        } else if ((it.kind == K_SELECT || it.kind == K_UINT8) && plen >= 2) h.set(it.prm, pl[1]);
        else if (it.kind == K_COMMAND && plen >= 2 && pl[1] == 1) cmdInfo = h.command(idx, true);
      }
      return entry(out, origin, self, idx);
    }
    return 0;
  }

  static float pow10(uint8_t d) { float p = 1; while (d--) p *= 10; return p; }

 private:
  const char* cmdInfo = "";
  static void be32(uint8_t* p, int32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
  static int finish(uint8_t* out, int len) {   // len = số byte từ type tới hết payload
    out[0] = 0xC8; out[1] = (uint8_t)(len + 1);
    out[2 + len] = crc8(out + 2, len);
    return len + 3;
  }
  int deviceInfo(uint8_t* out, uint8_t to, uint8_t self) {
    uint8_t* p = out + 2; *p++ = T_INFO; *p++ = to; *p++ = self;
    size_t l = strlen(devName); memcpy(p, devName, l + 1); p += l + 1;
    memcpy(p, "ESFC", 4); p += 4;                  // serial
    be32(p, 1); p += 4; be32(p, 0x00010000); p += 4;   // phần cứng, phần mềm
    *p++ = n; *p++ = 0;                              // số tham số, phiên bản giao thức
    return finish(out, (int)(p - (out + 2)));
  }
  int entry(uint8_t* out, uint8_t to, uint8_t self, uint8_t idx) {
    uint8_t* p = out + 2; *p++ = T_ENTRY; *p++ = to; *p++ = self;
    *p++ = idx; *p++ = 0;                            // số, chunk còn lại (mọi mục đều vừa 1 khung)
    if (idx == 0) {                                  // thư mục gốc
      *p++ = 0; *p++ = K_FOLDER; size_t l = strlen(devName); memcpy(p, devName, l + 1); p += l + 1;
      for (uint8_t i = 1; i <= n; i++) if (items[i - 1].parent == 0) *p++ = i;
      *p++ = 0xFF;
      return finish(out, (int)(p - (out + 2)));
    }
    if (idx > n) return 0;
    const Item& it = items[idx - 1];
    *p++ = it.parent; *p++ = it.kind;
    size_t l = strlen(it.name); memcpy(p, it.name, l + 1); p += l + 1;
    if (it.kind == K_FLOAT) {
      float mn, mx, def; h.range(it.prm, mn, mx, def); float s = pow10(it.dec);
      be32(p, (int32_t)lroundf(h.get(it.prm) * s)); be32(p + 4, (int32_t)lroundf(mn * s)); be32(p + 8, (int32_t)lroundf(mx * s));
      be32(p + 12, (int32_t)lroundf(def * s)); p += 16;
      *p++ = it.dec; be32(p, (int32_t)lroundf(it.step * s)); p += 4;
      l = strlen(it.unit); memcpy(p, it.unit, l + 1); p += l + 1;
    } else if (it.kind == K_FOLDER) {
      for (uint8_t i = 1; i <= n; i++) if (items[i - 1].parent == idx) *p++ = i;
      *p++ = 0xFF;
    } else if (it.kind == K_COMMAND) {
      *p++ = 0; *p++ = 50;                           // trạng thái READY, timeout 0,5 s
      const char* s = cmdInfo; l = strlen(s); memcpy(p, s, l + 1); p += l + 1;
      cmdInfo = "";
    } else if (it.kind == K_INFO) {
      const char* s = h.info(idx); l = strlen(s); if (l > 20) l = 20; memcpy(p, s, l); p[l] = 0; p += l + 1;
    }
    return finish(out, (int)(p - (out + 2)));
  }
};

}  // namespace CrsfParams
