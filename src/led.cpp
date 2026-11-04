// Dải LED WS2812B qua SPI3 + DMA. Xem led.h.
#include "led.h"
#include "state.h"
#include "params.h"
#include "blackbox.h"
#include <Preferences.h>
#include <driver/spi_master.h>
#include <esp_heap_caps.h>

namespace Led {
namespace {

constexpr int RST = 90;                 // byte 0 đầu + cuối khung: 720 bit × 0,4 µs = 288 µs mức thấp (WS2812B mới cần > 280 µs)
constexpr int BUF = MAXN * 9 + 2 * RST;
constexpr uint32_t FRAME_MS = 20;       // 50 Hz
constexpr uint32_t REFRESH_MS = 500;    // khung tĩnh: làm tươi 2 Hz (chống nhiễu làm sai màu)

spi_device_handle_t dev = nullptr;
spi_transaction_t tr;
uint8_t* dma = nullptr;                 // bộ đệm DMA (RAM trong)
bool busy = false, initFail = false;
uint8_t enc[256][3];                    // 1 byte màu -> 3 byte SPI
uint8_t lut[256]; int lutB = -1;        // gamma 2,2 × độ sáng
uint8_t px[MAXN][3];                    // màu tự đặt (RGB)
uint8_t out[MAXN][3], last[MAXN][3];    // khung cần phát / khung đã phát
int lastN = 0;
uint32_t tFrame = 0, tSent = 0, dirtyMs = 0, armedSeenMs = 0;
volatile bool dirty = false, force = true;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

inline void rgb(uint8_t* o, uint8_t r, uint8_t g, uint8_t b) { o[0] = r; o[1] = g; o[2] = b; }
inline void scale(uint8_t* o, const uint8_t* c, uint16_t s) {   // s: 0..256
  o[0] = (c[0] * s) >> 8; o[1] = (c[1] * s) >> 8; o[2] = (c[2] * s) >> 8;
}
inline uint16_t tri(uint32_t now, float hz, uint16_t lo) {       // tam giác lo..256 theo tần số hz
  uint32_t per = (uint32_t)(1000.0f / hz); if (per < 20) per = 20;
  uint32_t ph = (now % per) * 512 / per;                         // 0..511
  uint16_t t = ph < 256 ? ph : 511 - ph;
  return lo + ((256 - lo) * t >> 8);
}
inline void wheel(uint8_t* o, uint8_t h) {                       // cầu vồng: 0..255 -> RGB bão hòa
  uint8_t s = h % 85 * 3;
  if (h < 85) rgb(o, 255 - s, s, 0); else if (h < 170) rgb(o, 0, 255 - s, s); else rgb(o, s, 0, 255 - s);
}

bool initSpi(int pin) {
  spi_bus_config_t bc = {};
  bc.mosi_io_num = pin; bc.miso_io_num = -1; bc.sclk_io_num = -1; bc.quadwp_io_num = -1; bc.quadhd_io_num = -1;
  bc.max_transfer_sz = BUF;
  if (spi_bus_initialize(SPI3_HOST, &bc, SPI_DMA_CH_AUTO) != ESP_OK) return false;
  spi_device_interface_config_t dc = {};
  dc.clock_speed_hz = 2500000; dc.mode = 0; dc.spics_io_num = -1; dc.queue_size = 1;
  if (spi_bus_add_device(SPI3_HOST, &dc, &dev) != ESP_OK) { spi_bus_free(SPI3_HOST); return false; }
  dma = (uint8_t*)heap_caps_calloc(1, BUF, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!dma) { spi_bus_remove_device(dev); spi_bus_free(SPI3_HOST); dev = nullptr; return false; }
  return true;
}

// Cảnh báo đè (chế độ 1, 2): trả về true nếu có cảnh báo; on = đang ở pha sáng, c = màu
bool warning(uint32_t now, bool& on, uint8_t* c) {
  if (gFc.armed) armedSeenMs = now;
  bool lost = (gFc.boxMask & BOXBIT(BOX_BEEPER)) || (!gFc.armed && armedSeenMs && !gRc.link && now - armedSeenMs > 5000);
  uint32_t ph;
  if (lost)                         { ph = now % 1000; on = ph < 80 || (ph >= 160 && ph < 240); rgb(c, 255, 255, 255); }   // tìm máy: chớp trắng đôi
  else if (gFc.armed && gFc.failsafe) { on = now % 250 < 125; rgb(c, 255, 0, 0); }                                         // mất sóng: đỏ chớp nhanh
  else if (!gFc.armed && Blackbox::busy()) { on = now % 300 < 150; rgb(c, 0, 200, 255); }                                 // đang lưu blackbox: xanh ngọc chớp — chưa rút pin
  else if (gBatt.crit)              { on = now % 500 < 250; rgb(c, 255, 0, 0); }                                           // pin nguy hiểm
  else if (gCal.mode != CAL_NONE || gMotorTest.active) { on = now % 400 < 200; rgb(c, 0, 60, 255); }                       // hiệu chuẩn / thử motor
  else if (gBatt.warn)              { ph = now % 2000; on = ph < 120 || (ph >= 250 && ph < 370); rgb(c, 255, 90, 0); }     // pin yếu: cam chớp đôi
  else return false;
  return true;
}

// Màu theo trạng thái bay (chế độ 2). Trả về true nếu cần làm mới liên tục (có nhịp).
bool statusColors(uint32_t now, int n) {
  uint8_t c[3]; uint16_t s = 256; bool anim = true; int chase = -1;
  if (!gFc.armed) {
    if (gFc.armBlock) rgb(c, 255, 110, 0); else rgb(c, 0, 255, 0);   // chưa ARM được: hổ phách / sẵn sàng: xanh lá, thở chậm
    s = tri(now, 0.5f, 40);
  } else if (gFc.mode == MODE_RTH || (gFc.rthState >= 1 && gFc.rthState <= 4)) {
    rgb(c, 255, 0, 160); s = now % 1000 < 700 ? 256 : 0;
  } else if (gFc.navMode || gFc.mode == MODE_MISSION || gFc.mode == MODE_AUTO) {
    rgb(c, 120, 0, 255); chase = (int)((now % 1000) * n / 1000);
  } else {
    anim = false;
    switch (gFc.mode) {
      case MODE_POSHOLD: rgb(c, 120, 0, 255); break;
      case MODE_ALTHOLD: rgb(c, 0, 80, 255); break;
      case MODE_HORIZON: rgb(c, 0, 200, 200); break;
      case MODE_ACRO:    rgb(c, 255, 255, 255); break;
      default:           rgb(c, 0, 255, 0); break;               // ANGLE
    }
  }
  for (int i = 0; i < n; i++) {
    uint16_t k = s;
    if (chase >= 0) { int d = abs(i - chase); d = d < n - d ? d : n - d; k = d >= 3 ? 50 : 256 - d * 69; }
    scale(out[i], c, k);
  }
  return anim;
}

// Màu tự đặt + hiệu ứng. Trả về true nếu có hiệu ứng (cần làm mới liên tục).
bool customColors(uint32_t now, int n) {
  int fx = (int)PRM(LED_FX); float hz = PRM(LED_FX_SPD);
  uint8_t c[MAXN][3];
  portENTER_CRITICAL(&mux); memcpy(c, px, n * 3); portEXIT_CRITICAL(&mux);
  if (fx == 1) { uint16_t s = tri(now, hz, 40); for (int i = 0; i < n; i++) scale(out[i], c[i], s); return true; }
  if (fx == 2) {
    uint32_t per = (uint32_t)(1000.0f / hz); int pos = (int)((now % per) * n / per);
    for (int i = 0; i < n; i++) { int d = abs(i - pos); d = d < n - d ? d : n - d; scale(out[i], c[i], d >= 3 ? 50 : 256 - d * 69); }
    return true;
  }
  if (fx == 3) {
    uint32_t per = (uint32_t)(1000.0f / hz); uint8_t h0 = (uint8_t)((now % per) * 256 / per);
    for (int i = 0; i < n; i++) wheel(out[i], h0 + i * 256 / n);
    return true;
  }
  memcpy(out, c, n * 3);
  return false;
}

void send(int n) {
  int bright = (int)PRM(LED_BRIGHT);
  if (bright != lutB) {                                          // chỉ tính lại khi đổi độ sáng (powf: một lần)
    lutB = bright;
    for (int i = 0; i < 256; i++) lut[i] = (uint8_t)lroundf(powf(i / 255.0f, 2.2f) * 2.55f * bright);
  }
  int nTx = n > lastN ? n : lastN;                               // giảm số LED: tắt các LED thừa một lần
  uint32_t sum = 0;
  uint8_t g[MAXN][3];
  for (int i = 0; i < nTx; i++) for (int k = 0; k < 3; k++) { uint8_t v = i < n ? lut[out[i][k]] : 0; g[i][k] = v; sum += v; }
  // giới hạn dòng: ~20 mA mỗi kênh ở 255 + ~1 mA mỗi LED khi tắt
  uint32_t maxMa = (uint32_t)PRM(LED_MAX_MA), idle = (uint32_t)nTx;
  uint32_t ma = sum * 20 / 255 + idle;
  uint32_t sc = 256;
  if (ma > maxMa && sum) sc = maxMa > idle ? (uint32_t)((uint64_t)(maxMa - idle) * 255 * 256 / (20ull * sum)) : 0;
  uint8_t* p = dma + RST;
  for (int i = 0; i < nTx; i++) {
    uint8_t r = g[i][0], gg = g[i][1], b = g[i][2];
    if (sc < 256) { r = r * sc >> 8; gg = gg * sc >> 8; b = b * sc >> 8; }
    const uint8_t *eg = enc[gg], *er = enc[r], *eb = enc[b];   // WS2812B: thứ tự G, R, B
    p[0] = eg[0]; p[1] = eg[1]; p[2] = eg[2]; p[3] = er[0]; p[4] = er[1]; p[5] = er[2]; p[6] = eb[0]; p[7] = eb[1]; p[8] = eb[2];
    p += 9;
  }
  memset(p, 0, RST);
  memset(&tr, 0, sizeof(tr));
  tr.length = (size_t)(2 * RST + nTx * 9) * 8; tr.tx_buffer = dma;
  if (spi_device_queue_trans(dev, &tr, 0) == ESP_OK) busy = true;
  lastN = n;
}

}  // namespace

void begin() {
  for (int b = 0; b < 256; b++) {
    uint32_t v = 0;
    for (int i = 7; i >= 0; i--) v = (v << 3) | (((b >> i) & 1) ? 0b110 : 0b100);
    enc[b][0] = v >> 16; enc[b][1] = v >> 8; enc[b][2] = v;
  }
  for (int i = 0; i < MAXN; i++) { if (i % 8 < 4) rgb(px[i], 0, 255, 0); else rgb(px[i], 255, 0, 0); }   // mặc định: xanh lá / đỏ
  Preferences pr;
  if (pr.begin("led", true)) { pr.getBytes("px", px, sizeof(px)); pr.end(); }
}

void service() {
  uint32_t now = millis();
  if (now - tFrame < FRAME_MS) return;
  tFrame = now;
  // lưu màu tự đặt: chỉ khi DISARM (ghi flash dừng cả 2 core vài ms), 1 s sau lần đổi cuối
  if (dirty && !gFc.armed && now - dirtyMs > 1000) {
    uint8_t c[MAXN][3]; portENTER_CRITICAL(&mux); memcpy(c, px, sizeof(c)); dirty = false; portEXIT_CRITICAL(&mux);
    Preferences pr; if (pr.begin("led", false)) { pr.putBytes("px", c, sizeof(c)); pr.end(); }
  }
  int n = (int)PRM(LED_COUNT); if (n > MAXN) n = MAXN;
  int pin = (int)PRM(LED_PIN);
  if (!dev) {
    if (n <= 0 || pin <= 0 || initFail) return;
    if (!initSpi(pin)) { initFail = true; msgPush(2, "LED: không khởi tạo được SPI3 trên GPIO%d", pin); return; }
    msgPush(0, "LED: %d LED WS2812B trên GPIO%d (SPI3 + DMA)", n, pin);
  }
  if (busy) {                                                    // khung trước còn đang phát (DMA)? bỏ lượt này
    spi_transaction_t* r;
    if (spi_device_get_trans_result(dev, &r, 0) != ESP_OK) return;
    busy = false;
  }
  if (n <= 0 && lastN == 0) return;

  int mode = (int)PRM(LED_MODE);
  if (mode == 0 || n <= 0) memset(out, 0, sizeof(out));
  else if (mode == 2) statusColors(now, n);
  else customColors(now, n);
  if (mode == 1 || mode == 2) {
    bool on; uint8_t c[3];
    if (warning(now, on, c)) {
      if (on) for (int i = 0; i < n; i++) memcpy(out[i], c, 3);
      else if (mode == 2) memset(out, 0, n * 3);
    }
  }
  // chỉ phát khi khung khác khung trước (hiệu ứng / cảnh báo đổi theo nhịp), không thì làm tươi 2 Hz
  bool changed = force || n != lastN || memcmp(out, last, n * 3) != 0 || (int)PRM(LED_BRIGHT) != lutB;
  if (!changed && now - tSent < REFRESH_MS) return;
  memcpy(last, out, n * 3);
  force = false; tSent = now;
  send(n);
}

void setPixels(const uint8_t* rgb, int n) {
  if (n > MAXN) n = MAXN;
  portENTER_CRITICAL(&mux); memcpy(px, rgb, n * 3); dirty = true; dirtyMs = millis(); portEXIT_CRITICAL(&mux);
  force = true;
}

int getPixels(uint8_t* rgb) {
  portENTER_CRITICAL(&mux); memcpy(rgb, px, sizeof(px)); portEXIT_CRITICAL(&mux);
  return MAXN;
}

bool active() { return dev != nullptr && PRM(LED_COUNT) > 0; }

}  // namespace Led
