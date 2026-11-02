// CRSF (ExpressLRS RP4TD) — UART1 420000 baud, full-duplex
#include "crsf.h"
#include "config.h"
#include "state.h"
#include "params.h"
#include "crsf_params.h"
#include "crsf_fm.h"

namespace Crsf {

static HardwareSerial& port = Serial1;
static constexpr uint8_t ADDR_FC = 0xC8;
static constexpr uint8_t T_GPS = 0x02, T_BATT = 0x08, T_LINK = 0x14, T_RC = 0x16, T_ATT = 0x1E, T_MODE = 0x21;

static uint8_t buf[64];

// ---- Menu tham số trên tay điều khiển (CRSF device parameters) ----
using namespace CrsfParams;
static const Item ITEMS[] = {
  {"PID", -1, K_FOLDER, 0, 0, "", 0},                                  // 1
  {"Roll P", PRM_RATE_RLL_P, K_FLOAT, 0, 1, "", 1}, {"Roll I", PRM_RATE_RLL_I, K_FLOAT, 0, 1, "", 1},
  {"Roll D", PRM_RATE_RLL_D, K_FLOAT, 0, 1, "", 1}, {"Pitch P", PRM_RATE_PIT_P, K_FLOAT, 0, 1, "", 1},
  {"Pitch I", PRM_RATE_PIT_I, K_FLOAT, 0, 1, "", 1}, {"Pitch D", PRM_RATE_PIT_D, K_FLOAT, 0, 1, "", 1},
  {"Yaw P", PRM_RATE_YAW_P, K_FLOAT, 0, 1, "", 1}, {"Yaw I", PRM_RATE_YAW_I, K_FLOAT, 0, 1, "", 1},
  {"TPA", PRM_TPA_RATE, K_FLOAT, 2, 0.05f, "", 1}, {"Angle P", PRM_ANG_P, K_FLOAT, 1, 0.5f, "", 1},   // 2..11
  {"Rates", -1, K_FOLDER, 0, 0, "", 0},                                // 12
  {"RP rate", PRM_RC_RATE_RP, K_FLOAT, 0, 10, "dps", 12}, {"Yaw rate", PRM_RC_RATE_Y, K_FLOAT, 0, 10, "dps", 12},
  {"RP expo", PRM_RC_EXPO_RP, K_FLOAT, 2, 0.05f, "", 12}, {"Yaw expo", PRM_RC_EXPO_Y, K_FLOAT, 2, 0.05f, "", 12},
  {"Angle max", PRM_ANG_MAX, K_FLOAT, 0, 1, "deg", 12},                // 13..17
  {"Battery", -1, K_INFO, 0, 0, "", 0}, {"Status", -1, K_INFO, 0, 0, "", 0},   // 18, 19
  {"Save", -1, K_COMMAND, 0, 0, "", 0},                                // 20
};
static float hGet(int i) { return P[i]; }
static bool hSet(int i, float v) {
  bool ok = !gFc.armed || !strcmp(PARAM_DEFS[i].group, "PID") || !strcmp(PARAM_DEFS[i].group, "Angle") || !strcmp(PARAM_DEFS[i].group, "Rates");
  if (ok && paramSet(i, v)) { msgPush(0, "Tay điều khiển: %s = %.2f (chưa lưu)", PARAM_DEFS[i].name, P[i]); return true; }
  return false;
}
static void hRange(int i, float& mn, float& mx, float& d) { mn = PARAM_DEFS[i].min; mx = PARAM_DEFS[i].max; d = PARAM_DEFS[i].def; }
static const char* hCmd(int, bool) {
  if (gFc.armed) return "DISARM truoc";
  paramsSave(); msgPush(0, "Tay điều khiển: đã lưu tham số");
  return "Da luu";
}
static const char* hInfo(int idx) {
  static char b[24];
  if (idx == 18) snprintf(b, sizeof(b), "%.1fV %.2f/c", gBatt.voltage, gBatt.cellV);
  else snprintf(b, sizeof(b), "%s %.0fHz", gFc.armed ? "ARM" : "SAFE", gFc.loopHz);
  return b;
}
static Menu menu(ITEMS, sizeof(ITEMS) / sizeof(ITEMS[0]), "ESP32 FC", Host{hGet, hSet, hRange, hCmd, hInfo});

static uint8_t pos = 0;
static uint32_t lastByteUs = 0;

static uint8_t crc8(const uint8_t* p, size_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0xD5) : (uint8_t)(c << 1);
  }
  return c;
}

void begin() {
  port.setRxBufferSize(512);
  port.begin(CRSF_BAUD, SERIAL_8N1, PIN_CRSF_RX, PIN_CRSF_TX);
  for (auto& c : gRc.ch) c = 1500;
  gRc.ch[2] = 988;   // throttle thấp mặc định
}

static void handleFrame(const uint8_t* f) {
  uint8_t len = f[1];
  uint8_t type = f[2];
  const uint8_t* pl = &f[3];

  if (type == T_RC && len == 24) {
    uint16_t ch[16];
    uint32_t bits = 0; int nb = 0, idx = 0;
    for (int i = 0; i < 22 && idx < 16; i++) {
      bits |= (uint32_t)pl[i] << nb; nb += 8;
      while (nb >= 11 && idx < 16) { ch[idx++] = toUs(bits & 0x7FF); bits >>= 11; nb -= 11; }
    }
    portENTER_CRITICAL(&gRcMux);
    memcpy(gRc.ch, ch, sizeof(ch));
    gRc.lastMs = millis();
    gRc.frames++;
    portEXIT_CRITICAL(&gRcMux);
  } else if (type >= 0x28 && type <= 0x2D && len >= 4 && PRM(CRSF_PARAMS) > 0.5f) {
    uint8_t out[64];
    int n = menu.handle(f, out);
    if (n > 0) port.write(out, n);
  } else if (type == T_LINK && len >= 12) {
    gRc.rssi = -(int16_t)pl[0];
    gRc.lq = pl[2];
    gRc.snr = (int8_t)pl[3];
    gRc.txPower = pl[6];
  }
}

void poll() {
  uint32_t now = micros();
  while (port.available()) {
    uint8_t b = port.read();
    // khoảng lặng > 1 ms => bắt đầu khung mới
    if (pos > 0 && (now - lastByteUs) > 1000) pos = 0;
    lastByteUs = now;

    if (pos == 0 && b != ADDR_FC && b != 0xEE && b != 0xEA) continue;
    buf[pos++] = b;
    if (pos == 2 && (b < 2 || b > 62)) { pos = 0; continue; }
    if (pos >= 2 && pos == buf[1] + 2) {
      if (crc8(&buf[2], buf[1] - 1) == buf[pos - 1]) handleFrame(buf);
      pos = 0;
    }
    if (pos >= sizeof(buf)) pos = 0;
  }
  gRc.link = gRc.frames > 0 && (millis() - gRc.lastMs) < (uint32_t)PRM(FS_TIMEOUT);
}

// ---------- Telemetry ----------
static void sendFrame(uint8_t type, const uint8_t* pl, uint8_t n) {
  uint8_t f[64];
  f[0] = ADDR_FC;
  f[1] = n + 2;
  f[2] = type;
  memcpy(&f[3], pl, n);
  f[3 + n] = crc8(&f[2], n + 1);
  port.write(f, n + 4);
}

static void be16(uint8_t* p, int32_t v) { p[0] = v >> 8; p[1] = v; }
static void be32(uint8_t* p, int32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }

void sendTelemetry() {
  if (!gRc.link) return;
  static uint8_t slot = 0;
  uint8_t pl[24];
  switch (slot++ % 6) {
    case 0: {  // pin: CRSF chỉ có điện áp (0,1 V); CRSF_CELL_V = 1 gửi điện áp trung bình mỗi cell (như report_cell_voltage của BF)
      bool perCell = PRM(CRSF_CELL_V) > 0.5f && gBatt.cells > 0;
      be16(pl, (int32_t)lroundf((perCell ? gBatt.cellV : gBatt.voltage) * 10));
      be16(pl + 2, 0);
      pl[4] = pl[5] = pl[6] = 0;
      pl[7] = (uint8_t)gBatt.pct;
      sendFrame(T_BATT, pl, 8);
    } break;
    case 1: {  // tư thế (rad * 10000)
      be16(pl,     (int32_t)(gAtt.pitch * DEG_TO_RAD * 10000));
      be16(pl + 2, (int32_t)(gAtt.roll  * DEG_TO_RAD * 10000));
      float y = gAtt.yaw > 180 ? gAtt.yaw - 360 : gAtt.yaw;
      be16(pl + 4, (int32_t)(y * DEG_TO_RAD * 10000));
      sendFrame(T_ATT, pl, 6);
    } break;
    case 2: {  // chế độ bay
      const char* m = gFc.failsafe ? "!FS!" :
                      gFc.mode == MODE_ACRO ? "ACRO" : gFc.mode == MODE_ANGLE ? "ANGL" : gFc.mode == MODE_HORIZON ? "HOR" :
                      (gFc.atState >= 1 && gFc.atState <= 3) ? "TUNE" :
                      gFc.mode == MODE_POSHOLD ? "POSH" : gFc.mode == MODE_RTH ? "RTH" : gFc.mode == MODE_AUTO ? (gFc.afState == 4 || gFc.afState == 5 ? "LAND" : "AUTO") :
                      gFc.mode == MODE_MISSION ? (gFc.navMode == 2 ? "ORBT" : gFc.navMode == 3 ? "CRUS" : gFc.navMode == 4 ? "FOLW" : "MISN") : "ALTH";
      char s[24];
      if (gFc.safetyAct == 2 && gFc.armed) m = "LAND";
      // kèm khoảng cách + hướng về home (kiểu kim đồng hồ so với mũi), xen kẽ thời gian pin còn lại (CRSF_FM_INFO)
      bool homeOk = (gFc.homeLat != 0 || gFc.homeLon != 0) && gGps.fix;
      float rel = gFc.homeBrg + 180.0f - gAtt.yaw;                 // homeBrg: hướng từ home tới máy
      CrsfFm::format(s, sizeof(s), m, gFc.headless, gFc.armed, (int)PRM(CRSF_FM_INFO), homeOk, gFc.homeDist, rel, gFc.battRemainS, millis());
      sendFrame(T_MODE, (const uint8_t*)s, strlen(s) + 1);
    } break;
    case 3: {  // GPS
      if (!gGps.ok) break;
      be32(pl,     (int32_t)(gGps.lat * 1e7));
      be32(pl + 4, (int32_t)(gGps.lon * 1e7));
      be16(pl + 8, (int32_t)(gGps.speed * 3.6f * 10));
      be16(pl + 10,(int32_t)(gGps.course * 100));
      be16(pl + 12,(int32_t)(gGps.alt + 1000));
      pl[14] = gGps.sats;
      sendFrame(T_GPS, pl, 15);
    } break;
    case 4: {  // vario (cm/s)
      be16(pl, (int32_t)constrain(gFc.vz * 100, -32000.0f, 32000.0f));
      sendFrame(0x07, pl, 2);
    } break;
    case 5: {  // độ cao baro: dm + 10000 (bit 15 = 0); > 2276 m thì đơn vị m với bit 15 = 1
      float a = gFc.altEst;
      uint16_t v = a < 2276.0f ? (uint16_t)constrain(a * 10 + 10000, 0.0f, 32767.0f) : (uint16_t)(0x8000 | (uint16_t)constrain(a, 0.0f, 32767.0f));
      be16(pl, v);
      sendFrame(0x09, pl, 2);
    } break;
  }
}

} // namespace Crsf
