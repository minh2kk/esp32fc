// Kiểm tra menu tham số CRSF (src/crsf_params.h): giải mã khung trả lời theo đặc tả CRSF (giống script Lua của ELRS)
//   g++ -std=c++17 -I../src sim_crsf.cpp -o sim_crsf && ./sim_crsf
#include "crsf_params.h"
#include <cstdio>
#include <cmath>
using namespace CrsfParams;
static float V[4] = {42, 70, 0.3f, 6}; static const char* NM[4] = {"P", "I", "EXPO", "ANG"};
static float MN[4] = {0, 0, 0, 0}, MX[4] = {200, 200, 1, 20}, DF[4] = {42, 70, 0.3f, 6};
static bool armed = false;
static const Item IT[] = {
  {"PID", -1, K_FOLDER, 0, 0, "", 0}, {"Roll P", 0, K_FLOAT, 0, 1, "", 1}, {"Roll I", 1, K_FLOAT, 0, 1, "", 1},
  {"Rates", -1, K_FOLDER, 0, 0, "", 0}, {"RP expo", 2, K_FLOAT, 2, 0.05f, "", 4}, {"Angle P", 3, K_FLOAT, 1, 0.5f, "", 1},
  {"Battery", -1, K_INFO, 0, 0, "", 0}, {"Save", -1, K_COMMAND, 0, 0, "", 0}};
static int32_t be32(const uint8_t* p) { return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]); }
static void decode(const uint8_t* f, int n) {
  if (crc8(f + 2, f[1] - 1) != f[n - 1] || f[1] + 2 != n) { printf("  !! CRC/độ dài sai\n"); return; }
  const uint8_t* p = f + 5;
  if (f[2] == T_INFO) { printf("  DEVICE_INFO tên \"%s\"", (const char*)p); p += strlen((const char*)p) + 1; printf(" serial %.4s, số tham số %u, giao thức %u (khung %d byte)\n", p, p[12], p[13], n); return; }
  uint8_t idx = p[0], chunks = p[1], parent = p[2], kind = p[3]; const char* name = (const char*)p + 4; p += 4 + strlen(name) + 1;
  printf("  #%-2u cha %u chunk-còn %u %-8s", idx, parent, chunks, name);
  if (kind == K_FLOAT) { uint8_t d = p[16]; float s = powf(10, d); printf(" FLOAT %.*f [%.*f..%.*f] mặc định %.*f bước %.*f %s", d, be32(p) / s, d, be32(p + 4) / s, d, be32(p + 8) / s, d, be32(p + 12) / s, d, be32(p + 17) / s, (const char*)p + 21); }
  else if (kind == K_FOLDER) { printf(" FOLDER con:"); while (*p != 0xFF) printf(" %u", *p++); }
  else if (kind == K_INFO) printf(" INFO \"%s\"", (const char*)p);
  else if (kind == K_COMMAND) printf(" COMMAND trạng thái %u info \"%s\"", p[0], (const char*)p + 2);
  printf("  (%d byte)\n", n);
}
static int req(Menu& m, uint8_t type, const uint8_t* pl, int n, uint8_t* out) {
  uint8_t f[64] = {0xC8, (uint8_t)(n + 4), type, 0xC8, 0xEA}; memcpy(f + 5, pl, n); f[5 + n] = crc8(f + 2, n + 3);
  return m.handle(f, out);
}
int main() {
  Host h{[](int i) { return V[i]; }, [](int i, float v) { if (armed) return false; V[i] = fminf(fmaxf(v, MN[i]), MX[i]); printf("  -> FC đặt %s = %g\n", NM[i], V[i]); return true; },
         [](int i, float& a, float& b, float& c) { a = MN[i]; b = MX[i]; c = DF[i]; }, [](int, bool) { return "Da luu"; }, [](int) { return "15.6V 3.90/c"; }};
  Menu m(IT, sizeof(IT) / sizeof(IT[0]), "ESP32 FC", h); uint8_t o[80]; int n;
  printf("PING:\n"); n = req(m, T_PING, nullptr, 0, o); decode(o, n);
  printf("Đọc toàn bộ:\n"); for (uint8_t i = 0; i <= 8; i++) { uint8_t pl[2] = {i, 0}; n = req(m, T_READ, pl, 2, o); decode(o, n); }
  printf("Ghi Roll P = 38 (int32 BE, 0 số lẻ):\n"); { uint8_t pl[5] = {2, 0, 0, 0, 38}; n = req(m, T_WRITE, pl, 5, o); decode(o, n); }
  printf("Ghi RP expo = 0.45 (2 số lẻ -> 45):\n"); { uint8_t pl[5] = {5, 0, 0, 0, 45}; n = req(m, T_WRITE, pl, 5, o); decode(o, n); }
  printf("Ghi Roll I = 999 (ngoài dải):\n"); { uint8_t pl[5] = {3, 0, 0, 0x03, 0xE7}; n = req(m, T_WRITE, pl, 5, o); decode(o, n); }
  printf("Bấm Save:\n"); { uint8_t pl[2] = {8, 1}; n = req(m, T_WRITE, pl, 2, o); decode(o, n); }
  printf("Khung gửi cho thiết bị khác (dest 0xEC) -> trả lời %d byte\n", [&] { uint8_t f[8] = {0xC8, 6, T_READ, 0xEC, 0xEA, 1, 0}; f[7] = crc8(f + 2, 5); return m.handle(f, o); }());
}
