// Driver MTF-01P: đọc UART0, tự dò baud, tự nhận giao thức (MicoLink / MSPv2 / MAVLink),
// gửi loạt heartbeat MicoLink khi chưa có dữ liệu (module ở chế độ AUTO sẽ chuyển sang MicoLink),
// đếm byte / gói / lỗi CRC / tần số để web chẩn đoán tín hiệu.
#include "mtf.h"
#include "mtf_proto.h"
#include "config.h"
#include "state.h"
#include "params.h"
#include <Arduino.h>

namespace Mtf {

static HardwareSerial& port = Serial0;
static MtfProto::Parser parser;
static const uint32_t BAUDS[] = {115200, 921600, 460800, 230400, 57600, 38400};
static int baudIdx = 0;
static uint32_t baud = 115200, baudSince = 0, lastFrameMs = 0, lastValidMs = 0;
static uint32_t hbStart = 0, hbLast = 0, hbNext = 0; static uint8_t hbSeq = 0;
static uint32_t statT = 0, bytesAcc = 0, framesAcc = 0, distAcc = 0, flowAcc = 0;
static uint32_t totalBytes = 0;

static void openPort(uint32_t b) {
  port.end();
  port.setRxBufferSize(1024);
  port.begin(b, SERIAL_8N1, PIN_MTF_RX, PIN_MTF_TX);
  baud = b; baudSince = millis();
}

void begin() {
  uint32_t b = (uint32_t)PRM(MTF_BAUD);
  baudIdx = 0;
  openPort(b >= 9600 ? b : BAUDS[0]);
  hbNext = millis() + 1500;
}

void poll() {
  uint32_t now = millis();
  bool newDist = false, newFlow = false;
  int n = 0;
  while (port.available() && n < 512) {
    uint8_t c = (uint8_t)port.read(); n++;
    uint32_t f0 = parser.frames;
    if (parser.feed(c)) {
      uint32_t us = micros();
      bool fOk = parser.flow.ok || (PRM(FLOW_IGN_ST) > 0.5f && parser.flow.quality >= (uint8_t)PRM(FLOW_QMIN));
      portENTER_CRITICAL(&gRfMux);
      if (parser.dist.fresh) {
        parser.dist.fresh = false; newDist = true;
        gRf.distSeq++; gRf.distUs = us; gRf.distM = parser.dist.m; gRf.distOk = parser.dist.ok;
        gRf.strength = parser.dist.strength; gRf.precision = parser.dist.precision; gRf.distStatus = parser.dist.status;
      }
      if (parser.flow.fresh) {
        parser.flow.fresh = false; newFlow = true;
        gRf.flowSeq++; gRf.flowUs = us; gRf.flowX = parser.flow.x; gRf.flowY = parser.flow.y; gRf.flowOk = fOk;
        gRf.flowQ = parser.flow.quality; gRf.flowStatus = parser.flow.status; gRf.flowUnit = parser.flow.unit;
      }
      portEXIT_CRITICAL(&gRfMux);
      if (newDist) distAcc++;
      if (newFlow) flowAcc++;
    }
    if (parser.frames != f0) { lastFrameMs = now; framesAcc++; }
  }
  bytesAcc += n; totalBytes += n;
  if (newDist || newFlow) lastValidMs = now;

  bool link = now - lastFrameMs < 500 && lastFrameMs;
  if (link && !gRf.present) msgPush(0, "MTF-01P: nhận dữ liệu %s ở %lu baud", parser.proto == 1 ? "MicoLink" : parser.proto == 2 ? "MSP" : "MAVLink", (unsigned long)baud);
  if (!link && gRf.link) msgPush(1, "MTF-01P: mất tín hiệu");

  // ---- Tự dò baud: 1,5 s không có gói hợp lệ thì đổi tốc độ ----
  bool autoBaud = PRM(MTF_BAUD) < 9600;
  if (!link && autoBaud && now - baudSince > 1500) {
    baudIdx = (baudIdx + 1) % (int)(sizeof(BAUDS) / sizeof(BAUDS[0]));
    openPort(BAUDS[baudIdx]);
  }

  // ---- Heartbeat MicoLink: khi chưa có dữ liệu, phát loạt 50 Hz trong 3 s, lặp lại mỗi 8 s ----
  bool hbOn = PRM(MTF_HB) > 0.5f && now - lastValidMs > 2000;
  if (hbOn && now >= hbNext && !hbStart) { hbStart = now; }
  if (hbStart) {
    if (now - hbStart > 3000) { hbStart = 0; hbNext = now + 8000; }
    else if (now - hbLast >= 20) {
      hbLast = now;
      uint8_t f[24]; int len = MtfProto::micoHeartbeat(f, hbSeq++, now);
      if (port.availableForWrite() >= len) port.write(f, len);
    }
  }

  // ---- Thống kê mỗi giây ----
  if (now - statT >= 1000) {
    float k = 1000.0f / (now - statT);
    statT = now;
    gRf.bps = (uint32_t)(bytesAcc * k); gRf.fps = (uint32_t)(framesAcc * k);
    gRf.distHz = distAcc * k; gRf.flowHz = flowAcc * k;
    bytesAcc = framesAcc = distAcc = flowAcc = 0;
  }
  gRf.link = link; gRf.present |= link;
  gRf.proto = parser.proto; gRf.baud = baud; gRf.bytes = totalBytes; gRf.frames = parser.frames; gRf.crcErr = parser.crcErr;
  gRf.scanning = !link && autoBaud; gRf.hb = hbStart != 0;
}

}  // namespace Mtf
