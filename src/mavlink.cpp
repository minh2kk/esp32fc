// MAVLink qua WiFi UDP 14550 cho QGroundControl / Mission Planner / MAVProxy.
// Gửi: HEARTBEAT, SYS_STATUS, ATTITUDE, GLOBAL_POSITION_INT, GPS_RAW_INT, VFR_HUD, RC_CHANNELS, BATTERY_STATUS,
//      HOME_POSITION, EXTENDED_SYS_STATE, MISSION_CURRENT, STATUSTEXT (bỏ dấu tiếng Việt cho GCS không hiển thị UTF-8).
// Nhận: giao thức PARAM (đọc/ghi, cùng giới hạn khi ARM như web), MISSION (nạp/tải waypoint, lưu NVS),
//       COMMAND_LONG/INT (REQUEST_MESSAGE, AUTOPILOT_CAPABILITIES; từ chối ARM từ xa), FOLLOW_TARGET (follow-me).
// Chạy trong task hệ thống (core 0), không đụng vòng điều khiển.
#include "mavlink.h"
#include "mavlink_codec.h"
#include "missionstore.h"
#include "state.h"
#include "params.h"
#include "config.h"
#include <WiFi.h>
#include <WiFiUdp.h>

namespace Mavlink {

static WiFiUDP udp;
static bool started = false;
static IPAddress peer; static uint16_t peerPort = 14550; static uint32_t peerMs = 0; static bool havePeer = false;
static uint8_t gcsSys = 255, gcsComp = 190;
static uint8_t seq = 0;
static Mav::Parser parser;
static const uint8_t SYS = 1, COMP = 1;
static uint32_t txPk = 0, rxPk = 0;

// Gửi tham số theo lô
static int paramNext = -1;
// Mission: nạp lên (GCS -> FC)
static struct { bool active = false; uint16_t n = 0, next = 0; uint8_t tries = 0; uint32_t lastMs = 0; bool useInt = true; Mis::Plan plan; uint16_t skipped = 0; } up;
static uint8_t lastMisIdx = 0xFF;
static uint32_t saveDueMs = 0;
// Follow-me: ước lượng vận tốc khi GCS không gửi
static double fLat = 0, fLon = 0; static uint32_t fMs = 0; static float fVn = 0, fVe = 0;

static void send(uint32_t id, const Mav::W& w) {
  if (!started) return;
  uint8_t b[280];
  int n = Mav::frame(b, seq, SYS, COMP, id, w);
  if (!n) return;
  IPAddress dst = havePeer ? peer
                : ((WiFi.getMode() & WIFI_MODE_STA) && WiFi.status() == WL_CONNECTED) ? WiFi.broadcastIP() : WiFi.softAPBroadcastIP();
  if (!udp.beginPacket(dst, havePeer ? peerPort : 14550)) return;
  udp.write(b, n);
  udp.endPacket();
  txPk++;
}

// ---- Bỏ dấu tiếng Việt (UTF-8 -> ASCII) ----
static const char* VI[] = {
  "aàáạảãâầấậẩẫăằắặẳẵ", "AÀÁẠẢÃÂẦẤẬẨẪĂẰẮẶẲẴ", "eèéẹẻẽêềếệểễ", "EÈÉẸẺẼÊỀẾỆỂỄ", "iìíịỉĩ", "IÌÍỊỈĨ",
  "oòóọỏõôồốộổỗơờớợởỡ", "OÒÓỌỎÕÔỒỐỘỔỖƠỜỚỢỞỠ", "uùúụủũưừứựửữ", "UÙÚỤỦŨƯỪỨỰỬỮ", "yỳýỵỷỹ", "YỲÝỴỶỸ", "dđ", "DĐ",
  "-—–", "x×", "u\xC2\xB5", "2²",
};
static uint32_t utf8(const char*& s) {
  uint8_t c = *s++;
  if (c < 0x80) return c;
  int n = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : 1; uint32_t cp = c & (0x3F >> n);
  while (n-- && (*s & 0xC0) == 0x80) cp = (cp << 6) | (*s++ & 0x3F);
  return cp;
}
static void toAscii(const char* in, char* out, size_t cap) {
  size_t o = 0;
  while (*in && o + 1 < cap) {
    uint32_t cp = utf8(in);
    char r = 0;
    if (cp < 0x80) r = (char)cp;
    else for (const char* g : VI) { const char* p = g + 1; while (*p) if (utf8(p) == cp) { r = g[0]; break; } if (r) break; }
    if (cp == 0xB0) continue;                       // dấu độ
    if (cp == 0x2026) { for (int k = 0; k < 3 && o + 1 < cap; k++) out[o++] = '.'; continue; }
    out[o++] = r ? r : '?';
  }
  out[o] = 0;
}

void statusText(uint8_t sev, const char* msg) {
  if (!started || PRM(MAV_ENABLE) < 0.5f || !havePeer) return;
  static uint16_t tid = 0;
  char a[160]; toAscii(msg, a, sizeof(a));
  size_t L = strlen(a);
  uint8_t ms = sev == 2 ? 3 : sev == 1 ? 4 : 6;      // ERROR / WARNING / INFO
  uint16_t id = L > 50 ? ++tid : 0;
  for (uint8_t ch = 0; ch * 50 < (int)L || ch == 0; ch++) {
    Mav::W w; w.at<uint8_t>(0, ms); w.str(1, a + ch * 50, 50); w.at<uint16_t>(51, id).at<uint8_t>(53, ch);
    send(Mav::STATUSTEXT, w);
    if (!id) break;
  }
}

static void sendParam(int i) {
  Mav::W w; w.at<float>(0, P[i]).at<uint16_t>(4, PARAM_COUNT).at<uint16_t>(6, i).str(8, PARAM_DEFS[i].name, 16).at<uint8_t>(24, 9);
  send(Mav::PARAM_VALUE, w);
}
static void ack(uint16_t cmd, uint8_t res) {
  Mav::W w; w.at<uint16_t>(0, cmd).at<uint8_t>(2, res).at<uint8_t>(8, gcsSys).at<uint8_t>(9, gcsComp);
  send(Mav::COMMAND_ACK, w);
}
static void misAck(uint8_t type, uint8_t mtype = 0) {
  Mav::W w; w.at<uint8_t>(0, gcsSys).at<uint8_t>(1, gcsComp).at<uint8_t>(2, type).at<uint8_t>(3, mtype);
  send(Mav::MISSION_ACK, w);
}
static void misCount(uint16_t n, uint8_t mtype) {
  Mav::W w; w.at<uint16_t>(0, n).at<uint8_t>(2, gcsSys).at<uint8_t>(3, gcsComp).at<uint8_t>(4, mtype);
  send(Mav::MISSION_COUNT, w);
}
static void misRequest(uint16_t s) {
  Mav::W w; w.at<uint16_t>(0, s).at<uint8_t>(2, gcsSys).at<uint8_t>(3, gcsComp);
  send(up.useInt ? Mav::MISSION_REQUEST_INT : Mav::MISSION_REQUEST, w);
  up.lastMs = millis();
}

static void sendHome() {
  if (gFc.homeLat == 0 && gFc.homeLon == 0) return;
  Mav::W w; w.at<int32_t>(0, (int32_t)lround(gFc.homeLat * 1e7)).at<int32_t>(4, (int32_t)lround(gFc.homeLon * 1e7)).at<float>(24, 1.0f);
  send(Mav::HOME_POSITION, w);
}
static void sendVersion() {
  Mav::W w;
  w.at<uint64_t>(0, 2 | 4 | 8192)                                  // PARAM_FLOAT, MISSION_INT, MAVLINK2
   .at<uint32_t>(16, 0x01000000u).at<uint16_t>(34, 0x4643);        // v1.0.0, "FC"
  uint64_t mac = ESP.getEfuseMac(); w.at<uint64_t>(8, mac);
  send(Mav::AUTOPILOT_VERSION, w);
}

// ---- Nhận ----
static void handle(const Mav::Msg& m) {
  rxPk++;
  if (m.sys != SYS) { gcsSys = m.sys; gcsComp = m.comp; }
  switch (m.id) {
    case Mav::HEARTBEAT: break;
    case Mav::PARAM_REQUEST_LIST: paramNext = 0; break;
    case Mav::PARAM_REQUEST_READ: {
      int16_t idx = Mav::rd<int16_t>(m, 0);
      if (idx < 0) { char id[17] = {}; memcpy(id, m.p + 4, 16); idx = paramFind(id); }
      if (idx >= 0 && idx < PARAM_COUNT) sendParam(idx);
      break;
    }
    case Mav::PARAM_SET: {
      char id[17] = {}; memcpy(id, m.p + 6, 16);
      int idx = paramFind(id);
      if (idx < 0) break;
      bool ok = !gFc.armed || !strcmp(PARAM_DEFS[idx].group, "PID") || !strcmp(PARAM_DEFS[idx].group, "Angle") || !strcmp(PARAM_DEFS[idx].group, "Rates");
      if (ok && paramSet(idx, Mav::rd<float>(m, 0))) {
        saveDueMs = millis() + 1500;                 // gom nhiều lần ghi liên tiếp thành 1 lần lưu flash
        if (PARAM_DEFS[idx].reboot) msgPush(1, "%s đổi — cần khởi động lại", PARAM_DEFS[idx].name);
      } else if (!ok) msgPush(1, "MAVLink: %s không chỉnh được khi đang ARM", PARAM_DEFS[idx].name);
      sendParam(idx);                               // trả giá trị thật (đã giới hạn min/max)
      break;
    }
    case Mav::MISSION_REQUEST_LIST: {
      uint8_t mt = m.p[2];
      misCount(mt == 0 ? MissionStore::count() : 0, mt);
      break;
    }
    case Mav::MISSION_REQUEST_INT:
    case Mav::MISSION_REQUEST: {
      uint16_t s = Mav::rd<uint16_t>(m, 0); uint8_t mt = m.p[4];
      if (mt != 0) { misAck(15 /*INVALID_SEQUENCE*/, mt); break; }
      static Mis::Plan pl; if (s == 0) MissionStore::get(pl);
      if (s >= pl.n) { misAck(15); break; }
      const Mis::Wp& wp = pl.wp[s];
      Mav::W w;
      w.at<float>(0, wp.act == 1 ? 0 : wp.holdS).at<float>(24, wp.alt).at<uint16_t>(28, s).at<uint16_t>(30, wp.act == 1 ? 21 : 16)
       .at<uint8_t>(32, gcsSys).at<uint8_t>(33, gcsComp).at<uint8_t>(36, 1);
      if (m.id == Mav::MISSION_REQUEST_INT) {
        w.at<int32_t>(16, (int32_t)lround(wp.lat * 1e7)).at<int32_t>(20, (int32_t)lround(wp.lon * 1e7)).at<uint8_t>(34, 6);   // GLOBAL_RELATIVE_ALT_INT
        send(Mav::MISSION_ITEM_INT, w);
      } else {
        w.at<float>(16, (float)wp.lat).at<float>(20, (float)wp.lon).at<uint8_t>(34, 3);
        send(Mav::MISSION_ITEM, w);
      }
      break;
    }
    case Mav::MISSION_COUNT: {
      uint8_t mt = m.p[4];
      if (mt != 0) { misAck(mt == 255 ? 1 : 3 /*UNSUPPORTED*/, mt); break; }   // hàng rào / điểm tập kết: chưa hỗ trợ
      uint16_t n = Mav::rd<uint16_t>(m, 0);
      up.active = true; up.n = n; up.next = 0; up.tries = 0; up.plan = Mis::Plan(); up.skipped = 0;
      if (n == 0) { String e; MissionStore::set(up.plan, true, e); up.active = false; misAck(0); msgPush(0, "MAVLink: đã xóa mission"); break; }
      misRequest(0);
      break;
    }
    case Mav::MISSION_ITEM_INT:
    case Mav::MISSION_ITEM: {
      if (!up.active || m.p[37] != 0) break;
      uint16_t s = Mav::rd<uint16_t>(m, 28);
      if (s != up.next) { misRequest(up.next); break; }
      uint16_t cmd = Mav::rd<uint16_t>(m, 30); uint8_t frame = m.p[34];
      double lat, lon;
      if (m.id == Mav::MISSION_ITEM_INT) { lat = Mav::rd<int32_t>(m, 16) * 1e-7; lon = Mav::rd<int32_t>(m, 20) * 1e-7; }
      else { lat = Mav::rd<float>(m, 16); lon = Mav::rd<float>(m, 20); }
      float alt = Mav::rd<float>(m, 24), p1 = Mav::rd<float>(m, 0);
      bool nav = cmd == 16 || cmd == 19 || cmd == 21;           // WAYPOINT, LOITER_TIME, LAND
      if (nav && frame != 3 && frame != 6) { up.active = false; misAck(6 /*UNSUPPORTED_FRAME*/); msgPush(2, "MAVLink: mission phải dùng độ cao TƯƠNG ĐỐI (Relative)"); break; }
      if (nav && (lat != 0 || lon != 0) && up.plan.n < Mis::MAXWP) {
        Mis::Wp& w = up.plan.wp[up.plan.n++];
        w.lat = lat; w.lon = lon; w.alt = cmd == 21 ? fmaxf(alt, 2.0f) : alt; w.holdS = cmd == 21 ? 0 : fmaxf(p1, 0); w.act = cmd == 21 ? 1 : 0;
      } else up.skipped++;
      up.next++; up.tries = 0;
      if (up.next < up.n) misRequest(up.next);
      else {
        up.active = false;
        String e;
        if (up.plan.n == 0) { misAck(1); msgPush(2, "MAVLink: mission không có waypoint hợp lệ"); break; }
        if (MissionStore::set(up.plan, true, e)) {
          misAck(0);
          msgPush(0, "MAVLink: nạp mission %u điểm%s", up.plan.n, up.skipped ? " (bỏ qua lệnh không hỗ trợ: cất cánh/DO_*)" : "");
        } else { misAck(1); msgPush(2, "MAVLink: mission lỗi: %s", e.c_str()); }
      }
      break;
    }
    case Mav::MISSION_CLEAR_ALL: {
      if (m.p[2] != 0) { misAck(0, m.p[2]); break; }
      String e; MissionStore::set(Mis::Plan(), true, e); misAck(0); msgPush(0, "MAVLink: đã xóa mission");
      break;
    }
    case Mav::MISSION_ACK: break;
    case Mav::MISSION_SET_CURRENT: msgPush(1, "MAVLink: đổi waypoint hiện tại chưa hỗ trợ — gạt MISSION tắt/bật để chạy lại từ đầu"); break;
    case Mav::COMMAND_LONG:
    case Mav::COMMAND_INT: {
      bool lng = m.id == Mav::COMMAND_LONG;
      uint16_t cmd = Mav::rd<uint16_t>(m, lng ? 28 : 28);
      float p1 = Mav::rd<float>(m, 0);
      if (cmd == 520) { ack(cmd, 0); sendVersion(); }                                  // REQUEST_AUTOPILOT_CAPABILITIES
      else if (cmd == 512) {                                                             // REQUEST_MESSAGE
        uint32_t id = (uint32_t)p1;
        if (id == Mav::AUTOPILOT_VERSION) { ack(cmd, 0); sendVersion(); }
        else if (id == Mav::HOME_POSITION) { ack(cmd, 0); sendHome(); }
        else ack(cmd, 3);
      } else if (cmd == 410) { ack(cmd, 0); sendHome(); }                                // GET_HOME_POSITION
      else if (cmd == 400) { ack(cmd, 2); msgPush(1, "MAVLink: ARM/DISARM chỉ bằng công tắc tay điều khiển (an toàn)"); }
      else if (cmd == 511) ack(cmd, 0);                                                 // SET_MESSAGE_INTERVAL: chấp nhận, dùng nhịp cố định
      else ack(cmd, 3);
      break;
    }
    case Mav::FOLLOW_TARGET: {
      double lat = Mav::rd<int32_t>(m, 16) * 1e-7, lon = Mav::rd<int32_t>(m, 20) * 1e-7;
      if (lat == 0 && lon == 0) break;
      uint8_t est = m.p[92]; uint32_t now = millis();
      float vn = Mav::rd<float>(m, 28), ve = Mav::rd<float>(m, 32);
      if (!(est & 2)) {                                       // không có vận tốc: tự suy từ 2 vị trí liên tiếp
        float dt = (now - fMs) * 1e-3f;
        if (fMs && dt > 0.2f && dt < 5) {
          float n = (float)((lat - fLat) * 111319.49), e = (float)((lon - fLon) * 111319.49 * cos(lat * 0.0174533));
          float k = fminf(dt / 2.0f, 1.0f); fVn += (n / dt - fVn) * k; fVe += (e / dt - fVe) * k;
        }
        vn = fVn; ve = fVe;
      }
      fLat = lat; fLon = lon; fMs = now;
      MissionStore::setFollow(lat, lon, vn, ve);
      break;
    }
    default: break;
  }
}

void begin() {
  if (PRM(MAV_ENABLE) < 0.5f) return;
  started = udp.begin(14550);
  if (started) msgPush(0, "MAVLink: UDP 14550 (QGroundControl tự kết nối khi cùng mạng WiFi)");
}

uint32_t txCount() { return txPk; }
uint32_t rxCount() { return rxPk; }
bool connected() { return havePeer; }

void loop() {
  if (!started || PRM(MAV_ENABLE) < 0.5f) return;
  uint32_t now = millis();
  // Nhận (tối đa 8 gói mỗi lần để không giữ task hệ thống lâu)
  for (int k = 0; k < 8; k++) {
    int len = udp.parsePacket();
    if (len <= 0) break;
    peer = udp.remoteIP(); peerPort = udp.remotePort(); peerMs = now;
    if (!havePeer) { havePeer = true; msgPush(0, "MAVLink: GCS %s đã kết nối", peer.toString().c_str()); sendHome(); }
    uint8_t buf[300]; int n = udp.read(buf, sizeof(buf));
    Mav::Msg m;
    for (int i = 0; i < n; i++) if (parser.push(buf[i], m)) handle(m);
  }
  if (havePeer && now - peerMs > 5000) { havePeer = false; msgPush(1, "MAVLink: mất GCS"); paramNext = -1; up.active = false; }

  // Mission upload: hỏi lại nếu GCS không trả lời
  if (up.active && now - up.lastMs > 1000) {
    if (++up.tries > 5) { up.active = false; misAck(1); msgPush(2, "MAVLink: nạp mission quá thời gian"); }
    else misRequest(up.next);
  }
  // Lưu tham số sau khi GCS ngừng ghi 1,5 s (chỉ khi DISARM — ghi flash lúc bay làm giật task hệ thống)
  if (saveDueMs && (int32_t)(now - saveDueMs) > 0 && !gFc.armed) { saveDueMs = 0; paramsSave(); msgPush(0, "MAVLink: đã lưu tham số"); }

  // Danh sách tham số: 4 tham số / 10 ms (~0,7 s cho toàn bộ)
  static uint32_t tP = 0;
  if (paramNext >= 0 && now - tP >= 10) {
    tP = now;
    for (int k = 0; k < 4 && paramNext < PARAM_COUNT; k++) sendParam(paramNext++);
    if (paramNext >= PARAM_COUNT) paramNext = -1;
  }

  // Luồng định kỳ
  static uint32_t tHb = 0, tAtt = 0, tPos = 0, tSlow = 0;
  if (now - tHb >= 1000) {
    tHb = now;
    uint8_t base = 1 | (gFc.armed ? 128 : 0) | (gFc.mode == MODE_ACRO ? 64 : 16) |
                   ((gFc.mode == MODE_POSHOLD || gFc.mode == MODE_RTH) ? 8 : 0) | (gFc.mode == MODE_MISSION || gFc.mode == MODE_AUTO ? 4 : 0);
    uint8_t stt = gFc.failsafe || gFc.safetyAct ? 5 : gFc.armed ? 4 : 3;
    Mav::W w; w.at<uint32_t>(0, gFc.mode | (gFc.navMode << 8)).at<uint8_t>(4, 2).at<uint8_t>(5, 0).at<uint8_t>(6, base).at<uint8_t>(7, stt).at<uint8_t>(8, 3);
    send(Mav::HEARTBEAT, w);
    if (!havePeer) return;                       // chưa có GCS: chỉ phát heartbeat quảng bá
    // SYS_STATUS: cảm biến (bit MAV_SYS_STATUS_SENSOR_*): gyro 1, accel 2, mag 4, baro 8, GPS 32, RC 65536, AHRS 2097152, pin 33554432
    uint32_t pres = 1 | 2 | 4 | 8 | 32 | 65536 | 2097152 | 33554432;
    uint32_t hlth = (gImu.ok ? 3 : 0) | (gMag.ok && !gMag.mismatch ? 4 : 0) | (gBaro.ok ? 8 : 0) | (gGps.fix ? 32 : 0) |
                    (gRc.link ? 65536 : 0) | 2097152 | (gBatt.crit ? 0 : 33554432);
    Mav::W s; s.at<uint32_t>(0, pres).at<uint32_t>(4, pres).at<uint32_t>(8, hlth)
               .at<uint16_t>(12, (uint16_t)constrain(gFc.loopCpuMax / 3.125f, 0.0f, 1000.0f))
               .at<uint16_t>(14, (uint16_t)(gBatt.voltage * 1000)).at<int16_t>(16, -1).at<int8_t>(30, (int8_t)constrain(gBatt.pct, 0.0f, 100.0f));
    send(Mav::SYS_STATUS, s);
    Mav::W e; e.at<uint8_t>(1, !gFc.armed ? 1 : !gFc.airborne || gFc.landed ? 1 : gFc.afState == 2 ? 3 : gFc.afState == 4 ? 4 : 2);
    send(Mav::EXTENDED_SYS_STATE, e);
    Mav::W b; b.at<int32_t>(0, -1).at<int32_t>(4, -1).at<int16_t>(8, INT16_MAX);
    for (int i = 0; i < 10; i++) b.at<uint16_t>(10 + 2 * i, i < gBatt.cells ? (uint16_t)(gBatt.cellV * 1000) : UINT16_MAX);
    b.at<int16_t>(30, -1).at<uint8_t>(34, 1).at<int8_t>(35, (int8_t)constrain(gBatt.pct, 0.0f, 100.0f))
     .at<int32_t>(36, gFc.battRemainS >= 0 ? (int32_t)gFc.battRemainS : 0).at<uint8_t>(40, gBatt.crit ? 4 : gBatt.warn ? 3 : 1);
    send(Mav::BATTERY_STATUS, b);
    if (gFc.navMode == 1 || MissionStore::count()) {
      Mav::W c; c.at<uint16_t>(0, gFc.misIdx).at<uint16_t>(2, MissionStore::count())
                 .at<uint8_t>(4, gFc.navMode == 1 ? (gFc.misState == 3 ? 5 : 3) : 2);   // 2 chưa chạy, 3 đang chạy, 5 xong
      send(Mav::MISSION_CURRENT, c);
    }
  }
  if (!havePeer) return;
  if (gFc.navMode == 1 && lastMisIdx != 0xFF && gFc.misIdx > lastMisIdx) { Mav::W w; w.at<uint16_t>(0, lastMisIdx); send(Mav::MISSION_ITEM_REACHED, w); }
  lastMisIdx = gFc.navMode == 1 ? gFc.misIdx : 0xFF;

  uint32_t attP = 1000 / (uint32_t)constrain(PRM(MAV_RATE), 1.0f, 25.0f);
  if (now - tAtt >= attP) {
    tAtt = now;
    const float D = 0.01745329f;
    Mav::W w; w.at<uint32_t>(0, now).at<float>(4, gAtt.roll * D).at<float>(8, gAtt.pitch * D).at<float>(12, gAtt.yaw * D)
               .at<float>(16, gImu.gyro.x * D).at<float>(20, -gImu.gyro.y * D).at<float>(24, -gImu.gyro.z * D);
    send(Mav::ATTITUDE, w);
  }
  if (now - tPos >= 200) {
    tPos = now;
    GpsData g; portENTER_CRITICAL(&gGpsMux); g = gGps; portEXIT_CRITICAL(&gGpsMux);
    float hdg = gAtt.yaw < 0 ? gAtt.yaw + 360 : gAtt.yaw;
    Mav::W w; w.at<uint32_t>(0, now).at<int32_t>(4, (int32_t)lround(g.lat * 1e7)).at<int32_t>(8, (int32_t)lround(g.lon * 1e7))
               .at<int32_t>(12, (int32_t)(g.alt * 1000)).at<int32_t>(16, (int32_t)(gFc.altEst * 1000))
               .at<int16_t>(20, (int16_t)(gFc.velN * 100)).at<int16_t>(22, (int16_t)(gFc.velE * 100)).at<int16_t>(24, (int16_t)(-gFc.vz * 100))
               .at<uint16_t>(26, (uint16_t)(hdg * 100));
    send(Mav::GLOBAL_POSITION_INT, w);
    Mav::W v; v.at<float>(4, hypotf(gFc.velN, gFc.velE)).at<float>(8, gFc.altEst).at<float>(12, gFc.vz)
               .at<int16_t>(16, (int16_t)hdg).at<uint16_t>(18, (uint16_t)(gFc.throttle * 100));
    send(Mav::VFR_HUD, v);
  }
  if (now - tSlow >= 500) {
    tSlow = now;
    GpsData g; portENTER_CRITICAL(&gGpsMux); g = gGps; portEXIT_CRITICAL(&gGpsMux);
    Mav::W w; w.at<uint64_t>(0, (uint64_t)now * 1000).at<int32_t>(8, (int32_t)lround(g.lat * 1e7)).at<int32_t>(12, (int32_t)lround(g.lon * 1e7))
               .at<int32_t>(16, (int32_t)(g.alt * 1000)).at<uint16_t>(20, (uint16_t)constrain(g.hdop * 100, 0.0f, 65534.0f)).at<uint16_t>(22, UINT16_MAX)
               .at<uint16_t>(24, (uint16_t)(g.speed * 100)).at<uint16_t>(26, (uint16_t)(g.course * 100))
               .at<uint8_t>(28, !g.ok ? 0 : !g.fix ? 1 : g.fixType >= 3 ? 3 : 2).at<uint8_t>(29, g.sats)
               .at<uint32_t>(34, (uint32_t)(g.hAcc * 1000)).at<uint32_t>(38, (uint32_t)(g.vAcc * 1000));
    send(Mav::GPS_RAW_INT, w);
    RcData rc; portENTER_CRITICAL(&gRcMux); rc = gRc; portEXIT_CRITICAL(&gRcMux);
    Mav::W r; r.at<uint32_t>(0, now);
    for (int i = 0; i < 16; i++) r.at<uint16_t>(4 + 2 * i, rc.link ? rc.ch[i] : 0);
    r.at<uint8_t>(40, rc.link ? 16 : 0).at<uint8_t>(41, rc.link ? (uint8_t)constrain(rc.lq * 254 / 100, 0, 254) : 0);
    send(Mav::RC_CHANNELS, r);
    static uint32_t tHome = 0;
    if (now - tHome > 5000) { tHome = now; sendHome(); }
  }
}

}  // namespace Mavlink
