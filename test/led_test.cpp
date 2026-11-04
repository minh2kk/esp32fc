// Kiểm tra driver LED (src/led.cpp) trên PC: giải mã luồng bit SPI ngược lại thành màu WS2812B và kiểm tra
// mã hóa 3 bit, thứ tự GRB, gamma + độ sáng, giới hạn dòng, chỉ phát khi khung đổi, tắt LED thừa, màu trạng thái.
//   g++ -O2 -std=c++17 -Itest/led_shim -Itest/sitl/shim -Isrc test/led_test.cpp src/led.cpp src/params.cpp -o ledt && ./ledt
#include <Arduino.h>
#include <driver/spi_master.h>
#include "state.h"
#include "params.h"
#include "led.h"
#include <cstdio>
#include <cmath>
#include <Preferences.h>

FcData gFc; BattData gBatt; CalData gCal; RcData gRc; MotorTest gMotorTest;
#include "blackbox.h"
namespace Blackbox { bool busy() { return false; } }
static uint64_t nowUs = 0; uint64_t sitlNowUs() { return nowUs; }
void msgPush(uint8_t, const char* fmt, ...) { char b[200]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a); printf("    [msg] %s\n", b); }

static int fail = 0;
#define CHECK(c, ...) do { bool ok_ = (c); printf("%s  ", ok_ ? "ĐÚNG" : "SAI "); printf(__VA_ARGS__); printf("\n"); if (!ok_) fail++; } while (0)

// giải mã: mỗi 3 bit SPI = 1 bit WS (100 = 0, 110 = 1); đầu/cuối phải có >= 280 µs mức thấp
static bool decode(const std::vector<uint8_t>& f, std::vector<uint32_t>& grb, double& lowHeadUs, double& lowTailUs) {
  std::vector<int> bits; for (uint8_t b : f) for (int i = 7; i >= 0; i--) bits.push_back((b >> i) & 1);
  size_t a = 0; while (a < bits.size() && !bits[a]) a++;
  size_t z = bits.size(); while (z > a && !bits[z - 1]) z--;
  lowHeadUs = a * 0.4; lowTailUs = (bits.size() - z) * 0.4;
  grb.clear(); uint32_t v = 0; int nb = 0;
  for (size_t i = a; i + 2 < bits.size() && (i < z || nb); i += 3) {
    if (bits[i] != 1 || bits[i + 2] != 0) return false;
    v = v << 1 | bits[i + 1];
    if (++nb == 24) { grb.push_back(v); v = 0; nb = 0; }
  }
  return true;
}
static void run(double s) { for (double t = 0; t < s; t += 0.005) { nowUs += 5000; Led::service(); } }
static std::vector<uint32_t> lastFrame() {
  std::vector<uint32_t> g; double h, t; decode(spiLog().frames.back(), g, h, t); return g;
}
static uint8_t G(uint32_t v) { return v >> 16; } static uint8_t R(uint32_t v) { return v >> 8; } static uint8_t B(uint32_t v) { return v; }

int main() {
  paramsBegin();
  Led::begin();
  run(0.2);
  CHECK(spiLog().frames.empty(), "LED_COUNT = 0: không khởi tạo SPI, không phát gì");

  P[PRM_LED_COUNT] = 8; P[PRM_LED_BRIGHT] = 100; P[PRM_LED_MODE] = 3; P[PRM_LED_MAX_MA] = 5000;
  uint8_t px[64 * 3] = {};
  px[0] = 255; px[1] = 0; px[2] = 0;             // pixel 1 đỏ
  px[3] = 0; px[4] = 255; px[5] = 0;             // pixel 2 xanh lá
  px[6] = 0; px[7] = 0; px[8] = 255;             // pixel 3 xanh lam
  px[9] = 128; px[10] = 128; px[11] = 128;       // pixel 4 xám
  Led::setPixels(px, 64);
  run(0.1);
  CHECK(spiLog().pin == 2 && spiLog().clk == 2500000, "SPI3 trên GPIO%d, %d Hz", spiLog().pin, spiLog().clk);
  std::vector<uint32_t> g; double lh, lt;
  bool ok = decode(spiLog().frames.back(), g, lh, lt);
  CHECK(ok && g.size() == 8, "mã 3 bit hợp lệ, %zu LED", g.size());
  CHECK(lh >= 280 && lt >= 280, "mức thấp đầu %.0f µs / cuối %.0f µs (reset > 280 µs)", lh, lt);
  CHECK(R(g[0]) == 255 && G(g[0]) == 0 && G(g[1]) == 255 && R(g[1]) == 0 && B(g[2]) == 255, "thứ tự G-R-B đúng (đỏ, xanh lá, xanh lam)");
  int gm = (int)lroundf(powf(128 / 255.0f, 2.2f) * 255);
  CHECK(R(g[3]) == gm && G(g[3]) == gm, "gamma 2,2: 128 -> %d (đo %d)", gm, R(g[3]));
  CHECK(g[4] == 0, "pixel màu đen phát 0");

  size_t n0 = spiLog().frames.size(); run(1.0);
  size_t sent = spiLog().frames.size() - n0;
  CHECK(sent >= 1 && sent <= 3, "khung tĩnh trong 1 s: phát %zu lần (chỉ làm tươi 2 Hz, không phải 50)", sent);

  P[PRM_LED_BRIGHT] = 50; run(0.05);
  g = lastFrame(); int want = (int)lroundf(255 * 0.5f);
  CHECK(R(g[0]) == want, "độ sáng 50 %%: đỏ 255 -> %d (đo %d)", want, R(g[0]));

  // giới hạn dòng: 8 LED trắng 100 % = 8 × 60 mA = 480 mA; giới hạn 200 mA
  for (int i = 0; i < 8; i++) px[i * 3] = px[i * 3 + 1] = px[i * 3 + 2] = 255;
  Led::setPixels(px, 64); P[PRM_LED_BRIGHT] = 100; P[PRM_LED_MAX_MA] = 200; run(0.05);
  g = lastFrame(); double sum = 0; for (auto v : g) sum += R(v) + G(v) + B(v);
  double ma = sum * 20 / 255 + 8;
  CHECK(ma <= 205 && ma > 150, "giới hạn dòng 200 mA: ước tính sau giảm %.0f mA (trước 488 mA)", ma);
  P[PRM_LED_MAX_MA] = 5000;

  // giảm số LED: lần phát đầu phải tắt các LED thừa
  P[PRM_LED_COUNT] = 4; run(0.05);
  g = lastFrame();
  CHECK(g.size() == 8 && g[5] == 0 && g[7] == 0 && R(g[0]) == 255, "LED_COUNT 8 -> 4: tắt 4 LED cuối (%zu LED trong khung)", g.size());
  run(0.05); g = lastFrame();
  { size_t f1 = spiLog().frames.size(); P[PRM_LED_BRIGHT] = 99; run(0.05); g = lastFrame(); P[PRM_LED_BRIGHT] = 100; CHECK(spiLog().frames.size() > f1 && g.size() == 4, "sau đó chỉ phát 4 LED (%zu)", g.size()); }
  P[PRM_LED_COUNT] = 8;

  // hiệu ứng thở: phát liên tục, độ sáng thay đổi
  P[PRM_LED_FX] = 1; n0 = spiLog().frames.size(); run(1.0);
  sent = spiLog().frames.size() - n0;
  CHECK(sent > 30, "hiệu ứng thở: %zu khung/s", sent);
  P[PRM_LED_FX] = 0;

  // chế độ trạng thái bay
  P[PRM_LED_MODE] = 2; gFc.armed = false; gFc.armBlock = 0; nowUs = 1000000; run(0.02);
  for (int k = 0; k < 50; k++) { run(0.02); g = lastFrame(); if (G(g[0]) > 200) break; }
  CHECK(G(g[0]) > 200 && R(g[0]) == 0, "chưa ARM, sẵn sàng: xanh lá (G %d R %d)", G(g[0]), R(g[0]));
  gFc.armed = true; gFc.mode = MODE_ALTHOLD; run(0.05); g = lastFrame();
  CHECK(B(g[0]) == 255 && R(g[0]) == 0, "ARM + ALTHOLD: xanh lam (B %d)", B(g[0]));
  gFc.failsafe = true; bool red = false, dark = false;
  for (int k = 0; k < 30; k++) { run(0.02); g = lastFrame(); if (R(g[0]) == 255 && G(g[0]) == 0 && B(g[0]) == 0) red = true; if (g[0] == 0) dark = true; }
  CHECK(red && dark, "mất sóng: đỏ chớp (có pha đỏ và pha tắt)");
  gFc.failsafe = false;

  // chế độ 1: màu tự đặt, pin yếu chớp cam đè
  P[PRM_LED_MODE] = 1; gBatt.warn = true; bool orange = false, base = false;
  for (int k = 0; k < 120; k++) { run(0.02); g = lastFrame(); if (R(g[0]) == 255 && G(g[0]) > 10 && G(g[0]) < 60 && B(g[0]) == 0) orange = true; if (R(g[0]) == 255 && G(g[0]) == 255) base = true; }
  CHECK(orange && base, "màu tự đặt + pin yếu: chớp cam đè lên, còn lại là màu tự đặt");
  gBatt.warn = false;

  // lưu flash khi DISARM, không lưu khi đang ARM
  gFc.armed = true; px[0] = 7; Led::setPixels(px, 64); run(2.0);
  Preferences pr; pr.begin("led", true); uint8_t st[192] = {}; size_t got = pr.getBytes("px", st, 192);
  CHECK(!(got == 192 && st[0] == 7), "đang ARM: chưa ghi flash");
  gFc.armed = false; run(1.5); got = pr.getBytes("px", st, 192);
  CHECK(got == 192 && st[0] == 7, "DISARM: đã lưu màu vào NVS");

  printf(fail ? "\n%d kiểm tra SAI\n" : "\nTất cả đúng\n", fail);
  return fail ? 1 : 0;
}
