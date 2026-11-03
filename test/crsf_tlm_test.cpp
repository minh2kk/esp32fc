// Kiểm tra khung telemetry CRSF (src/crsf_tlm.h): giải mã lại theo cách EdgeTX đọc cảm biến CRSF.
//   g++ -std=c++17 -Isrc test/crsf_tlm_test.cpp -o tlmt && ./tlmt
#include "crsf_tlm.h"
#include <cstdio>
#include <cmath>
#include <map>
#include <string>
#include <vector>
using namespace CrsfTlm;
static int bad = 0;
#define CHECK(c, ...) do { bool o_ = (c); printf("%s  ", o_ ? "ĐÚNG" : "SAI "); printf(__VA_ARGS__); printf("\n"); if (!o_) bad++; } while (0)
static int16_t s16(const uint8_t* p) { return (int16_t)(p[0] << 8 | p[1]); }
static uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] << 8 | p[1]); }
static int32_t s32(const uint8_t* p) { return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]); }

// EdgeTX: kiểm khung rồi trả về (loại, payload)
static bool parse(const uint8_t* f, int n, uint8_t& type, const uint8_t*& pl, int& pn) {
  if (n < 4 || f[0] != SYNC || f[1] != n - 2 || n > 64) return false;
  if (crc8(f + 2, f[1] - 1) != f[n - 1]) return false;
  type = f[2]; pl = f + 3; pn = f[1] - 2; return true;
}

int main() {
  In in; in.vbat = 11.76f; in.cellV = 3.92f; in.cells = 3; in.pct = 78; in.perCell = true;
  in.rollDeg = 12.5f; in.pitchDeg = -7.25f; in.yawDeg = 270; in.fm = "POSH 57m@4";
  in.gpsOk = true; in.lat = 52.5200123; in.lon = 13.4049876; in.speedMs = 5.3f; in.courseDeg = 359.99f; in.gpsAltM = 42.4f; in.sats = 14;
  in.vzMs = -0.73f; in.altM = 12.34f;

  std::map<uint8_t, int> cnt; std::map<uint8_t, std::vector<uint8_t>> last;
  for (uint32_t s = 0; s < 200; s++) {                       // 10 s ở 20 khung/s
    uint8_t f[64]; int n = build(s, in, f); uint8_t t; const uint8_t* pl; int pn;
    if (!parse(f, n, t, pl, pn)) { CHECK(false, "khung %u hỏng (CRC / độ dài)", s); continue; }
    cnt[t]++; last[t].assign(pl, pl + pn);
  }
  CHECK(cnt.size() == 6, "đủ 6 loại khung, CRC + độ dài đúng ở mọi khung");
  printf("      tần số cập nhật (khung/s): tư thế %.0f, vario %.0f, pin %.0f, chế độ %.0f, GPS %.0f, baro %.0f\n",
         cnt[T_ATT] / 10.0, cnt[T_VARIO] / 10.0, cnt[T_BATT] / 10.0, cnt[T_MODE] / 10.0, cnt[T_GPS] / 10.0, cnt[T_BARO] / 10.0);
  CHECK(cnt[T_ATT] == 80 && cnt[T_VARIO] == 40 && cnt[T_BATT] == 20, "tư thế 8 Hz, vario 4 Hz, pin 2 Hz");

  { auto& p = last[T_ATT]; double pi = s16(&p[0]) / 10000.0 * 57.29578, ro = s16(&p[2]) / 10000.0 * 57.29578, ya = s16(&p[4]) / 10000.0 * 57.29578;
    CHECK(fabs(pi + 7.25) < 0.01 && fabs(ro - 12.5) < 0.01 && fabs(ya + 90) < 0.01, "tư thế: Ptch %.2f° Roll %.2f° Yaw %.2f° (270° -> -90°)", pi, ro, ya); }
  { auto& p = last[T_BATT]; CHECK(p.size() == 8 && u16(&p[0]) == 39 && p[7] == 78, "pin: RxBt %.1f V (mỗi cell), Bat%% %u", u16(&p[0]) / 10.0, p[7]); }
  { auto& p = last[T_VARIO]; CHECK(s16(&p[0]) == -73, "vario: VSpd %.2f m/s", s16(&p[0]) / 100.0); }
  { auto& p = last[T_BARO]; uint16_t v = u16(&p[0]); double a = (v & 0x8000) ? (v & 0x7FFF) : (v - 10000) / 10.0;
    CHECK(fabs(a - 12.3) < 0.051, "baro: Alt %.1f m", a); }
  { auto& p = last[T_MODE]; CHECK(std::string((const char*)p.data()) == "POSH 57m@4" && p.back() == 0, "chế độ: FM \"%s\"", (const char*)p.data()); }
  { auto& p = last[T_GPS]; double la = s32(&p[0]) / 1e7, lo = s32(&p[4]) / 1e7;
    CHECK(p.size() == 15 && fabs(la - 52.5200123) < 1e-7 && fabs(lo - 13.4049876) < 1e-7 && u16(&p[8]) == 191 && u16(&p[10]) == 35999 && u16(&p[12]) == 1042 && p[14] == 14,
          "GPS: %.7f, %.7f, %.1f km/h, hướng %.2f°, cao %d m, %u vệ tinh", la, lo, u16(&p[8]) / 10.0, u16(&p[10]) / 100.0, u16(&p[12]) - 1000, p[14]); }

  // điện áp cả pin, độ cao > 2276 m, không có GPS
  in.perCell = false; in.altM = 3000; in.gpsOk = false;
  int gps = 0, att = 0; uint8_t f[64];
  for (uint32_t s = 0; s < 10; s++) { int n = build(s, in, f); if (f[2] == T_GPS) gps++; if (f[2] == T_ATT) att++;
    if (f[2] == T_BATT) CHECK(u16(f + 3) == 118, "CRSF_CELL_V = 0: RxBt %.1f V (cả pin)", u16(f + 3) / 10.0);
    if (f[2] == T_BARO) { uint16_t v = u16(f + 3); CHECK((v & 0x8000) && (v & 0x7FFF) == 3000, "độ cao 3000 m: dạng mét (bit 15)"); } (void)n; }
  CHECK(gps == 0 && att == 5, "không có GPS: ô GPS gửi tư thế (tư thế %d/10)", att);
  // chuỗi chế độ dài bị cắt 15 ký tự + 0
  in.fm = "ABCDEFGHIJKLMNOPQRSTUV";
  { int n = build(5, in, f); CHECK(f[2] == T_MODE && f[1] == 18 && f[3 + 15] == 0 && n == 20, "chuỗi FM quá dài: cắt còn 15 ký tự"); }
  // giá trị cực đoan không tràn
  in.vzMs = 900; in.rollDeg = 400; in.pct = 140;
  for (uint32_t s = 0; s < 10; s++) { build(s, in, f);
    if (f[2] == T_VARIO) CHECK(s16(f + 3) == 32000, "vario 900 m/s: kẹp 32000 cm/s");
    if (f[2] == T_BATT) CHECK(f[3 + 7] == 100, "Bat%% 140: kẹp 100"); }
  printf(bad ? "\n%d SAI\n" : "\nTất cả đúng\n", bad); return bad;
}
