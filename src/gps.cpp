// HGLRC M100 (u-blox M10) — UART2
// Đọc song song NMEA (TinyGPSPlus) và UBX NAV-PVT, tự dò baud, tự cấu hình module.
#include "gps.h"
#include "config.h"
#include "state.h"
#include "params.h"
#include <TinyGPSPlus.h>

namespace Gps {

static HardwareSerial& port = Serial2;
static TinyGPSPlus tg;
static const uint32_t BAUDS[] = {GPS_BAUD, 230400, 57600, 38400, 9600};
static constexpr int NBAUD = sizeof(BAUDS) / sizeof(BAUDS[0]);
static uint8_t baudIdx = 0;
static uint32_t lastGoodMs = 0, openedMs = 0;
static uint32_t lastNmeaOk = 0, lastUbxOk = 0;
static bool enabled = true;
static bool configured = false;
static uint32_t lastPvtMs = 0;

// ---------------- UBX ----------------
static void ubxSend(uint8_t cls, uint8_t id, const uint8_t* pl, uint16_t len) {
  uint8_t hdr[6] = {0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6; i++) { a += hdr[i]; b += a; }
  for (uint16_t i = 0; i < len; i++) { a += pl[i]; b += a; }
  port.write(hdr, 6);
  port.write(pl, len);
  uint8_t ck[2] = {a, b};
  port.write(ck, 2);
}

// CFG-VALSET (M10): ghi vào RAM. Bật NAV-PVT + giữ NMEA trên UART1, tốc độ 10 Hz.
static void configureM10() {
  uint8_t p[64]; int n = 0;
  p[n++] = 0x00; p[n++] = 0x01; p[n++] = 0; p[n++] = 0;     // version, layer=RAM, reserved
  auto key = [&](uint32_t k, const uint8_t* v, int vl) {
    p[n++] = k; p[n++] = k >> 8; p[n++] = k >> 16; p[n++] = k >> 24;
    for (int i = 0; i < vl; i++) p[n++] = v[i];
  };
  uint8_t one = 1;
  key(0x10740001, &one, 1);          // CFG-UART1OUTPROT-UBX   = 1
  key(0x10740002, &one, 1);          // CFG-UART1OUTPROT-NMEA  = 1
  key(0x20910007, &one, 1);          // CFG-MSGOUT-UBX_NAV_PVT_UART1 = mỗi chu kỳ
  // 10 Hz khi baud đủ nhanh; baud thấp (9600/38400) giữ 1 Hz để không tràn UART
  uint16_t ms = gGps.baud >= 57600 ? 100 : 1000;
  uint8_t rate[2] = {(uint8_t)(ms & 0xFF), (uint8_t)(ms >> 8)};
  key(0x30210001, rate, 2);          // CFG-RATE-MEAS
  uint8_t dyn = 8;                   // CFG-NAVSPG-DYNMODEL = airborne <4g (như ArduPilot/INAV cho multirotor)
  key(0x20110021, &dyn, 1);
  ubxSend(0x06, 0x8A, p, n);
}

static uint8_t ub[100];
static uint16_t ubLen = 0, ubPos = 0;
static uint8_t ubState = 0, ubCls = 0, ubId = 0, ckA = 0, ckB = 0;

static inline int32_t i32(const uint8_t* p) { return (int32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24)); }

static void handlePvt(const uint8_t* p) {
  uint8_t fixType = p[20], flags = p[21];
  portENTER_CRITICAL(&gGpsMux);
  gGps.sats  = p[23];
  gGps.lon   = i32(p + 24) * 1e-7;
  gGps.lat   = i32(p + 28) * 1e-7;
  gGps.alt   = i32(p + 36) / 1000.0f;
  gGps.hAcc  = (uint32_t)i32(p + 40) / 1000.0f;
  gGps.vAcc  = (uint32_t)i32(p + 44) / 1000.0f;
  gGps.velN  = i32(p + 48) / 1000.0f;
  gGps.velE  = i32(p + 52) / 1000.0f;
  gGps.velD  = i32(p + 56) / 1000.0f;
  gGps.speed = i32(p + 60) / 1000.0f;
  gGps.course= i32(p + 64) * 1e-5f;
  gGps.sAcc  = (uint32_t)i32(p + 68) / 1000.0f;
  gGps.hdop  = (p[76] | (p[77] << 8)) / 100.0f;    // pDOP
  gGps.fix   = fixType >= 3 && (flags & 0x01);
  gGps.fixType = fixType;
  gGps.velValid = true;
  lastPvtMs = millis();
  gGps.pvtMs = lastPvtMs;
  gGps.seq++;
  portEXIT_CRITICAL(&gGpsMux);
}

static void ubxByte(uint8_t c) {
  switch (ubState) {
    case 0: if (c == 0xB5) ubState = 1; break;
    case 1: ubState = (c == 0x62) ? 2 : 0; break;
    case 2: ubCls = c; ckA = ckB = 0; ckA += c; ckB += ckA; ubState = 3; break;
    case 3: ubId = c; ckA += c; ckB += ckA; ubState = 4; break;
    case 4: ubLen = c; ckA += c; ckB += ckA; ubState = 5; break;
    case 5:
      ubLen |= c << 8; ckA += c; ckB += ckA; ubPos = 0;
      ubState = ubLen > sizeof(ub) ? 0 : (ubLen ? 6 : 7);
      break;
    case 6:
      ub[ubPos++] = c; ckA += c; ckB += ckA;
      if (ubPos >= ubLen) ubState = 7;
      break;
    case 7: ubState = (c == ckA) ? 8 : 0; break;
    case 8:
      if (c == ckB) {
        gGps.ubxOk++;
        if (ubCls == 0x01 && ubId == 0x07 && ubLen == 92) handlePvt(ub);
        else if (ubCls == 0x05) gGps.ackOk += (ubId == 0x01) ? 1 : 0;   // ACK-ACK
      }
      ubState = 0;
      break;
  }
}

// ---------------- Baud ----------------
static void open(uint32_t b) {
  port.end();
  port.setRxBufferSize(2048);
  port.begin(b, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  gGps.baud = b;
  openedMs = millis();
  configured = false;
}

void begin() {
  enabled = PRM(GPS_ENABLE) > 0.5f;
  if (!enabled) return;
  open(BAUDS[0]);
  lastGoodMs = millis();
}

void poll() {
  if (!enabled) return;
  while (port.available()) {
    uint8_t c = port.read();
    gGps.bytes++;
    tg.encode(c);
    ubxByte(c);
  }

  uint32_t now = millis();
  uint32_t nOk = tg.passedChecksum();
  gGps.nmeaOk = nOk;
  gGps.nmeaFail = tg.failedChecksum();
  bool good = nOk != lastNmeaOk || gGps.ubxOk != lastUbxOk;
  lastNmeaOk = nOk; lastUbxOk = gGps.ubxOk;
  if (good) { lastGoodMs = now; gGps.ok = true; }

  // Có dữ liệu đúng baud -> cấu hình module một lần (bật UBX NAV-PVT 10 Hz)
  if (gGps.ok && !configured && now - openedMs > 1000) { configureM10(); configured = true; }

  // 2,5 s không có câu NMEA / gói UBX hợp lệ -> thử baud khác
  if (now - lastGoodMs > 2500 && now - openedMs > 2500) {
    gGps.ok = false; gGps.fix = false;
    baudIdx = (baudIdx + 1) % NBAUD;
    open(BAUDS[baudIdx]);
    static uint32_t lastWarn = 0;
    if (now - lastWarn > 15000) {   // tránh spam thông báo
      lastWarn = now;
      msgPush(1, gGps.bytes ? "GPS: có tín hiệu nhưng không đọc được, đang dò baud (%lu)"
                            : "GPS: không nhận được byte nào — kiểm tra dây TX GPS -> GPIO15", (unsigned long)BAUDS[baudIdx]);
    }
  }

  // Nếu không có NAV-PVT thì lấy từ NMEA
  if (now - lastPvtMs > 1500) {
    if (tg.satellites.isUpdated()) gGps.sats = tg.satellites.value();
    if (tg.hdop.isUpdated()) gGps.hdop = tg.hdop.hdop();
    bool newLoc = tg.location.isUpdated();
    portENTER_CRITICAL(&gGpsMux);
    if (newLoc) { gGps.lat = tg.location.lat(); gGps.lon = tg.location.lng(); }
    if (tg.altitude.isUpdated()) gGps.alt = tg.altitude.meters();
    if (tg.speed.isUpdated()) gGps.speed = tg.speed.mps();
    if (tg.course.isUpdated()) gGps.course = tg.course.deg();
    gGps.fix = tg.location.isValid() && tg.location.age() < 2000 && gGps.sats >= 4;
    gGps.fixType = gGps.fix ? 3 : 0;
    // NMEA không có vận tốc Doppler theo trục: suy ra từ tốc độ + hướng; sai số ước theo HDOP
    float cr = gGps.course * 0.0174533f;
    gGps.velN = gGps.speed * cosf(cr); gGps.velE = gGps.speed * sinf(cr);
    gGps.hAcc = gGps.hdop * 2.5f; gGps.sAcc = 0.5f; gGps.velValid = false;
    if (newLoc) gGps.seq++;
    portEXIT_CRITICAL(&gGpsMux);
  }

  // Tốc độ byte/giây để chẩn đoán
  static uint32_t rateT = 0, rateB = 0;
  if (now - rateT >= 1000) { gGps.bytesPerSec = gGps.bytes - rateB; rateB = gGps.bytes; rateT = now; }
}

} // namespace Gps
