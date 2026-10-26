// Web GCS: WiFi AP/STA, HTTP (trang nhúng gzip), WebSocket telemetry/lệnh, OTA
#include "webgcs.h"
#include <esp_wifi.h>
#include "config.h"
#include "state.h"
#include "params.h"
#include "flight.h"
#include "motors.h"
#include "sensors.h"
#include "web_index_gz.h"
#include "blackbox.h"
#include <WiFi.h>
#include "mavlink.h"
#include "missionstore.h"
#include "motors.h"
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <esp_system.h>

namespace WebGcs {

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static volatile bool rebootReq = false;
static uint32_t rebootAt = 0;
static String ipStr = "0.0.0.0";
static bool otaOk = false;

// ---- Danh sách client (tự quản lý, không duyệt list nội bộ của thư viện từ task khác) ----
// div: chỉ gửi 1 trong div khung (tự tăng khi client không nhận kịp, tự giảm khi ổn) -> WiFi yếu vẫn giữ kết nối
// pendFull: client đã lỡ khung đầy đủ gần nhất -> lần gửi tới dùng khung đầy đủ
struct Cl { uint32_t id = 0; bool paused = false; uint32_t fullSince = 0; bool fft = false;
            uint8_t div = 1, cnt = 0; uint16_t ok = 0; bool pendFull = true; };
static constexpr int MAX_CL = 6;
static Cl cls[MAX_CL];
static portMUX_TYPE clMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t tlmDropped = 0, tlmSent = 0;

static void clAdd(uint32_t id) {
  portENTER_CRITICAL(&clMux);
  for (auto& c : cls) if (c.id == 0) { c = Cl(); c.id = id; break; }
  portEXIT_CRITICAL(&clMux);
}
static void clRemove(uint32_t id) {
  portENTER_CRITICAL(&clMux);
  for (auto& c : cls) if (c.id == id) c = Cl();
  portEXIT_CRITICAL(&clMux);
}
static void clPause(uint32_t id, bool p) {
  portENTER_CRITICAL(&clMux);
  for (auto& c : cls) if (c.id == id) c.paused = p;
  portEXIT_CRITICAL(&clMux);
}
static void clFft(uint32_t id, bool on) {
  portENTER_CRITICAL(&clMux);
  for (auto& c : cls) if (c.id == id) c.fft = on;
  portEXIT_CRITICAL(&clMux);
}

// ------------------------------------------------------------------
static void sendJson(AsyncWebSocketClient* c, JsonDocument& d) {
  String s; serializeJson(d, s);
  if (c) c->text(s); else ws.textAll(s);
}

static void sendAck(AsyncWebSocketClient* c, const char* cmd, bool ok, const String& msg = "") {
  JsonDocument d;
  d["t"] = "ack"; d["cmd"] = cmd; d["ok"] = ok;
  if (msg.length()) d["msg"] = msg;
  sendJson(c, d);
}

// Danh sách đầy đủ (tên, mô tả, giới hạn) ~25 KB — chỉ gửi khi web yêu cầu
static void sendParamsFull(AsyncWebSocketClient* c) {
  JsonDocument d;
  d["t"] = "params";
  JsonArray a = d["list"].to<JsonArray>();
  for (int i = 0; i < PARAM_COUNT; i++) {
    JsonObject o = a.add<JsonObject>();
    o["n"] = PARAM_DEFS[i].name;
    o["v"] = P[i];
    o["d"] = PARAM_DEFS[i].def;
    o["mn"] = PARAM_DEFS[i].min;
    o["mx"] = PARAM_DEFS[i].max;
    o["g"] = PARAM_DEFS[i].group;
    o["r"] = PARAM_DEFS[i].reboot;
    o["h"] = PARAM_DEFS[i].desc;
  }
  sendJson(c, d);
}

// Chỉ giá trị (~1 KB). Web đã có sẵn tên/mô tả vì được build cùng firmware.
static void sendParams(AsyncWebSocketClient* c) {
  String s; s.reserve(PARAM_COUNT * 10 + 32);
  s += "{\"t\":\"pv\",\"n\":"; s += PARAM_COUNT; s += ",\"h\":\"";
  s += PARAM_DEFS[0].name; s += PARAM_DEFS[PARAM_COUNT - 1].name; s += "\",\"v\":[";
  char b[20];
  for (int i = 0; i < PARAM_COUNT; i++) {
    snprintf(b, sizeof(b), i ? ",%.6g" : "%.6g", P[i]);
    s += b;
  }
  s += "]}";
  if (c) c->text(s); else ws.textAll(s);
}

static const char* resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "Power-on";
    case ESP_RST_SW: return "Software";
    case ESP_RST_PANIC: return "Panic/Exception";
    case ESP_RST_INT_WDT: return "Interrupt WDT";
    case ESP_RST_TASK_WDT: return "Task WDT";
    case ESP_RST_BROWNOUT: return "Brownout";
    case ESP_RST_USB: return "USB";
    default: return "Khác";
  }
}

// Kết quả AutoTune (mô hình nhận dạng + PID cũ/mới từng trục)
static void sendAtune(AsyncWebSocketClient* c) {
  const AtuneReport& r = Flight::atuneReport();
  char b[1100];
  int n = snprintf(b, sizeof(b), "{\"t\":\"atune\",\"have\":%d,\"applied\":%d,\"saved\":%d,\"st\":%u,\"ax\":[", r.have, r.applied, r.saved, r.state);
  for (int a = 0; a < 3; a++) {
    const auto& x = r.ax[a];
    n += snprintf(b + n, sizeof(b) - n, "%s{\"ok\":%d,\"lim\":%d,\"A\":%.0f,\"tau\":%.1f,\"d\":%.2f,\"r2\":%.3f,\"wc\":%.1f,\"pm\":%.0f,"
                  "\"old\":[%.1f,%.1f,%.1f,%.1f,%.1f],\"new\":[%.1f,%.1f,%.1f,%.1f,%.1f]}", a ? "," : "",
                  x.ok, x.limited, x.A, x.tauMs, x.dMs, x.r2, x.wcHz, x.pm, x.oldG[0], x.oldG[1], x.oldG[2], x.oldG[3], x.oldG[4],
                  x.newG[0], x.newG[1], x.newG[2], x.newG[3], x.newG[4]);
  }
  n += snprintf(b + n, sizeof(b) - n, "]}");
  if (n > 0 && n < (int)sizeof(b)) c->text(b, n);
}

static void sendInfo(AsyncWebSocketClient* c) {
  JsonDocument d;
  d["t"] = "info";
  d["fw"] = FW_NAME; d["ver"] = FW_VERSION; d["build"] = __DATE__ " " __TIME__;
  d["chip"] = ESP.getChipModel(); d["rev"] = ESP.getChipRevision(); d["cpu"] = ESP.getCpuFreqMHz();
  d["flash"] = ESP.getFlashChipSize(); d["psram"] = ESP.getPsramSize();
  d["heap"] = ESP.getFreeHeap(); d["sketch"] = ESP.getSketchSize(); d["sketchFree"] = ESP.getFreeSketchSpace();
  d["mac"] = WiFi.macAddress(); d["ip"] = ipStr; d["reset"] = resetReason();
  d["esc"] = Motors::protoName(); d["imuSpi"] = Icm45686::spiHz / 1000000; d["escFast"] = Motors::fastLedc(); d["baroAddr"] = Bmp280::addr; d["baroChip"] = Bmp280::chipName();
  d["wifiMode"] = gWifi.mode; d["ssid"] = gWifi.ssid; d["apSsid"] = gWifi.apSsid;
  d["imuEndian"] = gImu.littleEndian ? "little" : "big";
  d["drdy"] = Flight::drdyCount();
  sendJson(c, d);
}

// ------------------------------------------------------------------
static void sendMission(AsyncWebSocketClient* c) {
  static Mis::Plan p; MissionStore::get(p);
  JsonDocument d; d["t"] = "mis"; d["ver"] = p.ver;
  JsonArray a = d["wp"].to<JsonArray>();
  for (int i = 0; i < p.n; i++) {
    JsonArray w = a.add<JsonArray>();
    w.add(serialized(String(p.wp[i].lat, 7))); w.add(serialized(String(p.wp[i].lon, 7)));
    w.add(p.wp[i].alt); w.add(p.wp[i].holdS); w.add(p.wp[i].act);
  }
  sendJson(c, d);
}

static void handleCmd(AsyncWebSocketClient* c, const char* data, size_t len) {
  JsonDocument d;
  if (deserializeJson(d, data, len)) return;
  const char* cmd = d["cmd"] | "";
  String err;

  if (!strcmp(cmd, "get_params")) { sendParams(c); }
  else if (!strcmp(cmd, "get_params_full")) { sendParamsFull(c); }
  else if (!strcmp(cmd, "ping")) {
    char b[64]; snprintf(b, sizeof(b), "{\"t\":\"pong\",\"c\":%.0f}", (double)(d["c"] | 0.0));
    c->text(b);
  }
  else if (!strcmp(cmd, "pause")) { clPause(c->id(), d["on"] | false); }
  else if (!strcmp(cmd, "get_info")) { sendInfo(c); }
  else if (!strcmp(cmd, "set_param")) {
    int idx = paramFind(d["name"] | "");
    bool ok = idx >= 0;
    // Khi đang ARM chỉ cho chỉnh nhóm PID / Rates (tune trên không)
    if (ok && gFc.armed) ok = !strcmp(PARAM_DEFS[idx].group, "PID") || !strcmp(PARAM_DEFS[idx].group, "Angle") ||
                              !strcmp(PARAM_DEFS[idx].group, "Rates");
    ok = ok && paramSet(idx, d["value"] | NAN);
    JsonDocument r; r["t"] = "param"; r["n"] = d["name"]; r["ok"] = ok;
    if (idx >= 0) r["v"] = P[idx];
    sendJson(nullptr, r);
  }
  else if (!strcmp(cmd, "set_params")) {   // nạp file .param
    if (gFc.armed) { sendAck(c, cmd, false, "Đang ARM"); return; }
    JsonObject o = d["values"].as<JsonObject>();
    int n = 0;
    for (JsonPair kv : o) if (paramSet(paramFind(kv.key().c_str()), kv.value().as<float>())) n++;
    sendAck(c, cmd, true, String(n) + " tham số");
    sendParams(nullptr);
  }
  else if (!strcmp(cmd, "save_params")) { if (paramsSaveSafe()) { sendAck(c, cmd, true); msgPush(0, "Đã lưu tham số vào flash"); } else sendAck(c, cmd, true, "Sẽ lưu khi DISARM"); }
  else if (!strcmp(cmd, "reset_params")) {
    if (gFc.armed) { sendAck(c, cmd, false, "Đang ARM"); return; }
    paramsResetDefaults(); paramsSave(); sendParams(nullptr);
    msgPush(1, "Đã khôi phục tham số mặc định");
  }
  else if (!strcmp(cmd, "cal_gyro"))  sendAck(c, cmd, Flight::requestGyroCal());
  else if (!strcmp(cmd, "cal_level")) sendAck(c, cmd, Flight::requestLevelCal());
  else if (!strcmp(cmd, "acc6_start")) sendAck(c, cmd, Flight::acc6Start());
  else if (!strcmp(cmd, "acc6_capture")) sendAck(c, cmd, Flight::acc6Capture(d["pos"] | 0));
  else if (!strcmp(cmd, "cal_cancel")) { Flight::calCancel(); sendAck(c, cmd, true); }
  else if (!strcmp(cmd, "mag_start")) sendAck(c, cmd, Flight::magCalStart());
  else if (!strcmp(cmd, "mag_finish")) { String r; bool ok = Flight::magCalFinish(r); sendAck(c, cmd, ok, r); if (ok) sendParams(nullptr); }
  else if (!strcmp(cmd, "baro_zero")) { Flight::baroZero(); sendAck(c, cmd, true); }
  else if (!strcmp(cmd, "fft_on")) { clFft(c->id(), d["on"] | false); }
  else if (!strcmp(cmd, "flow_cal_start")) { bool ok = Flight::flowCalStart(err); sendAck(c, cmd, ok, err); }
  else if (!strcmp(cmd, "flow_cal_finish")) { Flight::flowCalFinish(); sendAck(c, cmd, true, "Đang tính kết quả…"); }
  else if (!strcmp(cmd, "flow_cal_cancel")) { Flight::flowCalCancel(); }
  else if (!strcmp(cmd, "atune_get")) sendAtune(c);
  else if (!strcmp(cmd, "atune_save")) { bool ok = Flight::atuneSave(err); sendAck(c, cmd, ok, err); if (ok) { sendParams(nullptr); sendAtune(c); } }
  else if (!strcmp(cmd, "bb_erase")) { bool ok = Blackbox::erase(err); sendAck(c, cmd, ok, err); }
  else if (!strcmp(cmd, "bb_save")) { bool ok = Blackbox::saveNow(err); sendAck(c, cmd, ok, err); }
  else if (!strcmp(cmd, "motor_test")) {
    if (!(d["confirm"] | false)) { sendAck(c, cmd, false, "Chưa xác nhận tháo cánh quạt"); return; }
    bool ok = Flight::motorTest(d["motor"] | 0, d["value"] | 0.0f, err, d["port"] | false);
    if (!ok) sendAck(c, cmd, false, err);
  }
  else if (!strcmp(cmd, "motor_stop")) { Flight::motorStop(); }
  else if (!strcmp(cmd, "compassmot_start")) { bool ok = Flight::compassMotStart(err); sendAck(c, cmd, ok, err); }
  else if (!strcmp(cmd, "compassmot_cancel")) { Flight::compassMotCancel(); sendAck(c, cmd, true); }
  else if (!strcmp(cmd, "mis_get")) sendMission(c);
  else if (!strcmp(cmd, "mis_set")) {
    Mis::Plan p; JsonArray a = d["wp"].as<JsonArray>();
    if (a.size() > Mis::MAXWP) { sendAck(c, cmd, false, "Tối đa 32 điểm"); return; }
    for (JsonArray w : a) {
      Mis::Wp& x = p.wp[p.n++];
      x.lat = w[0] | 0.0; x.lon = w[1] | 0.0; x.alt = w[2] | 10.0f; x.holdS = w[3] | 0.0f; x.act = w[4] | 0;
    }
    bool ok = MissionStore::set(p, true, err);
    sendAck(c, cmd, ok, ok ? String(p.n) + " điểm" + (gFc.navMode == 1 ? " — áp dụng khi bật lại MISSION" : "") : err);
    if (ok) { msgPush(0, "Web: đã lưu mission %u điểm", p.n); sendMission(nullptr); }
  }
  else if (!strcmp(cmd, "follow_pos")) {   // vị trí người cho follow-me (điện thoại / script)
    double la = d["lat"] | 0.0, lo = d["lon"] | 0.0;
    if (la != 0 || lo != 0) MissionStore::setFollow(la, lo, d["vn"] | 0.0f, d["ve"] | 0.0f);
  }
  else if (!strcmp(cmd, "esc_cal_begin")) {
    if (!(d["confirm"] | false)) { sendAck(c, cmd, false, "Chưa xác nhận"); return; }
    sendAck(c, cmd, Flight::escCalBegin(err), err);
  }
  else if (!strcmp(cmd, "esc_cal_low")) { Flight::escCalSet(0); msgPush(1, "ESC cal: ga MIN — chờ bíp xác nhận"); }
  else if (!strcmp(cmd, "esc_cal_end")) { Flight::escCalEnd(); }
  else if (!strcmp(cmd, "batt_cal")) {
    float meas = d["measured"] | 0.0f;
    if (meas > 1 && gBatt.voltage > 1) {
      PRM(BATT_SCALE) = constrain(PRM(BATT_SCALE) * meas / gBatt.voltage, 1.0f, 20.0f);
      paramsSave(); sendParams(nullptr);
      msgPush(0, "Pin: hệ số mới %.4f", PRM(BATT_SCALE));
      sendAck(c, cmd, true);
    } else sendAck(c, cmd, false, "Cần cắm pin và nhập điện áp đo bằng đồng hồ");
  }
  else if (!strcmp(cmd, "i2c_scan")) {
    String r = i2cScan();
    JsonDocument o; o["t"] = "i2c"; o["list"] = r; sendJson(c, o);
  }
  else if (!strcmp(cmd, "set_wifi")) {
    gWifi.mode = d["mode"] | 0;
    strlcpy(gWifi.ssid, d["ssid"] | "", sizeof(gWifi.ssid));
    strlcpy(gWifi.pass, d["pass"] | "", sizeof(gWifi.pass));
    const char* aps = d["apSsid"] | ""; const char* app = d["apPass"] | "";
    if (strlen(aps)) strlcpy(gWifi.apSsid, aps, sizeof(gWifi.apSsid));
    if (strlen(app) >= 8) strlcpy(gWifi.apPass, app, sizeof(gWifi.apPass));
    wifiCfgSave();
    sendAck(c, cmd, true, "Đã lưu — khởi động lại để áp dụng");
  }
  else if (!strcmp(cmd, "reboot")) {
    if (gFc.armed) { sendAck(c, cmd, false, "Đang ARM"); return; }
    sendAck(c, cmd, true); rebootReq = true; rebootAt = millis() + 500;
  }
}

static void onWsEvent(AsyncWebSocket*, AsyncWebSocketClient* c, AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    c->setCloseClientOnQueueFull(false);   // đầy hàng đợi thì bỏ gói, không đóng kết nối
    c->keepAlivePeriod(2);                 // ping 2 s/lần để phát hiện client chết
    clAdd(c->id());
    msgPush(0, "GCS #%lu kết nối từ %s", (unsigned long)c->id(), c->remoteIP().toString().c_str());
    sendInfo(c);
    sendParams(c);
  } else if (type == WS_EVT_DISCONNECT) {
    clRemove(c->id());
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT)
      handleCmd(c, (const char*)data, len);
  }
}

// ------------------------------------------------------------------
static void startWifi() {
  WiFi.persistent(false);
  bool sta = false;
  if (gWifi.mode == 1 && strlen(gWifi.ssid)) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(MDNS_NAME);
    WiFi.begin(gWifi.ssid, gWifi.pass);
    uint32_t t = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t < 10000) delay(100);
    sta = WiFi.status() == WL_CONNECTED;
    if (sta) { ipStr = WiFi.localIP().toString(); msgPush(0, "WiFi STA: %s", ipStr.c_str()); }
    else msgPush(1, "WiFi STA lỗi — chuyển sang AP");
  }
  if (!sta) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(gWifi.apSsid, gWifi.apPass, (int)PRM(WIFI_CH), 0, 4);
    ipStr = WiFi.softAPIP().toString();
    msgPush(0, "WiFi AP '%s' — http://%s", gWifi.apSsid, ipStr.c_str());
  }
  WiFi.setSleep(false);                                   // không ngủ: giảm trễ, tránh rớt
  // Băng thông kênh 20 MHz (thay vì 40): ít va chạm với WiFi xung quanh, tín hiệu xa ổn định hơn — đủ dư cho
  // telemetry (~25 KB/s). Đủ cho cả AP lẫn STA.
  esp_wifi_set_bandwidth(sta ? WIFI_IF_STA : WIFI_IF_AP, WIFI_BW_HT20);
  WiFi.setTxPower((wifi_power_t)(int)(PRM(WIFI_TX_DBM) * 4)); // đơn vị 0,25 dBm
  MDNS.begin(MDNS_NAME);
  MDNS.addService("http", "tcp", 80);
}

void begin() {
  startWifi();

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r) {
    AsyncWebServerResponse* res = r->beginResponse(200, "text/html", WEB_INDEX_GZ, WEB_INDEX_GZ_LEN);
    res->addHeader("Content-Encoding", "gzip");
    res->addHeader("Cache-Control", "no-cache");
    r->send(res);
  });

  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* r) {
    char b[256];
    snprintf(b, sizeof(b), "{\"armed\":%d,\"mode\":%d,\"loop\":%.0f,\"vbat\":%.2f,\"rc\":%d,\"imu\":%d,\"baro\":%d,\"mag\":%d,\"gps\":%d}",
             gFc.armed, gFc.mode, gFc.loopHz, gBatt.voltage, gRc.link, gImu.ok, gBaro.ok, gMag.ok, gGps.ok);
    r->send(200, "application/json", b);
  });

  // OTA firmware (.bin) — chỉ khi DISARM
  server.on("/update", HTTP_POST,
    [](AsyncWebServerRequest* r) {
      bool ok = otaOk && !Update.hasError();
      r->send(ok ? 200 : 500, "text/plain", ok ? "OK — đang khởi động lại" : "Cập nhật thất bại");
      if (ok) { rebootReq = true; rebootAt = millis() + 800; }
    },
    [](AsyncWebServerRequest* r, const String& fn, size_t index, uint8_t* data, size_t len, bool final) {
      if (index == 0) {
        otaOk = false;
        if (gFc.armed) { msgPush(2, "OTA bị từ chối: đang ARM"); return; }
        msgPush(1, "OTA: nhận %s", fn.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) { msgPush(2, "OTA: %s", Update.errorString()); return; }
      }
      if (!Update.isRunning()) return;
      if (Update.write(data, len) != len) { msgPush(2, "OTA ghi lỗi: %s", Update.errorString()); Update.abort(); return; }
      if (final) {
        otaOk = Update.end(true);
        msgPush(otaOk ? 0 : 2, otaOk ? "OTA: hoàn tất (%u byte)" : "OTA: lỗi kết thúc (%u byte)", (unsigned)(index + len));
      }
    });

  // Blackbox: /bb?src=ram (log trong RAM) hoặc /bb?src=flash (log đã lưu) — chỉ khi DISARM
  server.on("/bb", HTTP_GET, [](AsyncWebServerRequest* r) {
    int src = r->hasParam("src") && r->getParam("src")->value() == "flash" ? 1 : 0;
    size_t len = Blackbox::openDownload(src);
    if (!len) { r->send(409, "text/plain", gFc.armed ? "Đang ARM" : Blackbox::busy() ? "Đang lưu flash, thử lại sau" : "Chưa có log"); return; }
    AsyncWebServerResponse* res = r->beginResponse("application/octet-stream", len,
      [](uint8_t* buf, size_t maxLen, size_t index) -> size_t { return Blackbox::readDownload(buf, maxLen, index); });
    res->addHeader("Content-Disposition", src ? "attachment; filename=\"esp32fc_flash.bbl\"" : "attachment; filename=\"esp32fc_ram.bbl\"");
    res->addHeader("Cache-Control", "no-store");
    r->send(res);
  });

  server.onNotFound([](AsyncWebServerRequest* r) { r->redirect("/"); });
  server.begin();
}

// ------------------------------------------------------------------
static void sendTelemetry() {
  if (ws.count() == 0) return;
  uint16_t ch[16];
  portENTER_CRITICAL(&gRcMux);
  memcpy(ch, gRc.ch, sizeof(ch));
  portEXIT_CRITICAL(&gRcMux);

  uint32_t st = (gImu.ok ? 1 : 0) | (gBaro.ok ? 2 : 0) | (gMag.ok ? 4 : 0) | (gGps.ok ? 8 : 0) |
                (gGps.fix ? 16 : 0) | (gRc.link ? 32 : 0) | (Flight::drdyCount() > 0 ? 64 : 0) |
                (gMag.mismatch ? 128 : 0);

  Blackbox::Status bb; Blackbox::status(bb);
  RangeFlowData rf;
  portENTER_CRITICAL(&gRfMux); rf = gRf; portEXIT_CRITICAL(&gRfMux);
  // Khung đầy đủ (mọi trường) 1/4 số lần; còn lại là khung nhanh (tư thế, gyro, motor, RC, độ cao, laser…)
  // Trình duyệt GỘP các khung (khung nhanh chỉ ghi đè trường nó có) -> băng thông giảm ~40%.
  static uint32_t tick = 0;
  static char b[4600], fb[1800];
  static int nFull = 0;
  bool full = (tick++ & 3) == 0;
  int nFast = 0;
  if (!full) {
    nFast = snprintf(fb, sizeof(fb),
      "{\"t\":\"tl\",\"f\":1,\"ms\":%lu,\"att\":[%.2f,%.2f,%.2f],\"gy\":[%.1f,%.1f,%.1f],\"ac\":[%.3f,%.3f,%.3f],"
      "\"mg\":[%.3f,%.3f,%.3f],\"mh\":%.1f,\"alt\":%.2f,\"vz\":%.2f,\"at\":%.2f,\"ae\":%.2f,\"bc\":%.2f,"
      "\"rc\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u],\"arm\":%d,\"mode\":%u,\"fs\":%d,\"am\":%lu,"
      "\"mot\":[%.3f,%.3f,%.3f,%.3f],\"thr\":%.3f,\"sp\":[%.0f,%.0f,%.0f],\"pid\":[%.3f,%.3f,%.3f],\"ff\":[%.3f,%.3f,%.3f],\"dg\":[%.1f,%.1f,%.1f],"
      "\"az\":[%.3f,%.2f,%.2f,%.3f,%d,%d],\"actl\":%.2f,\"rfq\":[%.3f,%d,%d,%.3f],\"flq\":[%.2f,%.2f],\"cal\":[%u,%.2f,%u,%lu]}",
      (unsigned long)millis(), gAtt.roll, gAtt.pitch, gAtt.yaw,
      gImu.gyro.x, -gImu.gyro.y, -gImu.gyro.z, gImu.acc.x, gImu.acc.y, gImu.acc.z,
      gMag.raw.x, gMag.raw.y, gMag.raw.z, gMag.heading,
      gBaro.alt, gFc.vz, gFc.altTarget, gFc.altEst, gFc.baroCorr,
      ch[0], ch[1], ch[2], ch[3], ch[4], ch[5], ch[6], ch[7], ch[8], ch[9], ch[10], ch[11], ch[12], ch[13], ch[14], ch[15],
      gFc.armed, gFc.mode, gFc.failsafe, (unsigned long)gFc.activeMask,
      gFc.motor[0], gFc.motor[1], gFc.motor[2], gFc.motor[3], gFc.throttle,
      gFc.rateSp[0], gFc.rateSp[1], gFc.rateSp[2], gFc.pidOut[0], gFc.pidOut[1], gFc.pidOut[2],
      gFc.ffOut[0], gFc.ffOut[1], gFc.ffOut[2], gFc.dGain[0], gFc.dGain[1], gFc.dGain[2],
      gFc.altInnovSd, gFc.accZ, gFc.accZSp, gFc.battComp, gFc.vibClip ? 1 : 0, gFc.gndEffect ? 1 : 0, gFc.altCtrl,
      rf.distM, rf.distOk, gFc.rfOk, gFc.rfAgl, gFc.flowVx, gFc.flowVy,
      gCal.mode, gCal.progress, gCal.acc6Done, (unsigned long)gCal.magSamples);
    if (nFast <= 0 || nFast >= (int)sizeof(fb)) return;
  }
  int n = !full ? 0 : snprintf(b, sizeof(b),
    "{\"t\":\"tl\",\"ms\":%lu,\"att\":[%.2f,%.2f,%.2f],\"gy\":[%.1f,%.1f,%.1f],\"ac\":[%.3f,%.3f,%.3f],"
    "\"ar\":[%.3f,%.3f,%.3f],\"mg\":[%.3f,%.3f,%.3f],\"mc\":[%.3f,%.3f,%.3f],\"mh\":%.1f,\"myr\":%.2f,"
    "\"alt\":%.2f,\"vz\":%.2f,\"at\":%.2f,\"bp\":%.0f,\"bT\":%.1f,"
    "\"gps\":[%d,%d,%.7f,%.7f,%.1f,%.1f,%.0f,%.2f,%lu],\"gpx\":[%lu,%lu,%lu,%lu,%u,%lu],"
    "\"rc\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u],\"lnk\":[%d,%d,%u,%d],"
    "\"bat\":[%.2f,%u,%.0f,%d,%d],\"arm\":%d,\"mode\":%u,\"fs\":%d,\"blk\":%lu,"
    "\"mot\":[%.3f,%.3f,%.3f,%.3f],\"thr\":%.3f,\"loop\":[%.0f,%lu,%lu,%.0f,%lu,%lu],\"st\":%lu,\"imT\":%.1f,"
    "\"cal\":[%u,%.2f,%u,%lu],\"sp\":[%.0f,%.0f,%.0f],\"pid\":[%.3f,%.3f,%.3f],\"ff\":[%.3f,%.3f,%.3f],\"dg\":[%.1f,%.1f,%.1f],\"tpa\":%.2f,\"ag\":%.2f,\"pon\":%d,\"bx\":%lu,\"am\":%lu,\"hov\":%.3f,\"hl\":%d,\"ae\":%.2f,\"ab\":%.2f,\"bc\":%.2f,\"bcok\":%d,\"vib\":[%.1f,%.1f,%.1f],\"clip\":%lu,\"lnd\":%d,\"nav\":[%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.0f,%lu,%.2f],\"dn\":[[%.0f,%.0f,%.0f],[%.0f,%.0f,%.0f],[%.0f,%.0f,%.0f]],\"bb\":[%u,%lu,%lu,%lu,%lu,%.0f,%.0f,%lu,%lu],\"rth\":[%u,%u,%.1f,%d],\"az\":[%.3f,%.2f,%.2f,%.3f,%d,%d],\"rf\":[%d,%u,%lu,%lu,%lu,%lu,%.0f,%.0f,%.3f,%d,%u,%u,%d,%.3f,%.2f,%d,%lu,%lu,%d,%d,%d],\"fl\":[%.3f,%.3f,%d,%u,%u,%u,%d,%.2f,%.2f,%lu,%d,%lu,%.2f],\"actl\":%.2f,\"lt\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.0f,%lu],\"osc\":[%.3f,%.3f,%.3f,%.3f,%.1f],\"auto\":[%u,%.2f],\"atn\":[%u,%u,%u,%.3f,%d,%d,%d],\"mt\":%d,\"heap\":%lu,"
    "\"x\":[%u,%.0f,%u,%lu,%.0f,%.2f,%.2f,%d,%.0f,%.1f,%.1f,%u,%u,%u,%u,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%d,%lu,%lu,%d,%d,%d]}",
    (unsigned long)millis(), gAtt.roll, gAtt.pitch, gAtt.yaw,
    gImu.gyro.x, -gImu.gyro.y, -gImu.gyro.z, gImu.acc.x, gImu.acc.y, gImu.acc.z,
    gImu.accRaw.x, gImu.accRaw.y, gImu.accRaw.z,
    gMag.raw.x, gMag.raw.y, gMag.raw.z, gMag.cal.x, gMag.cal.y, gMag.cal.z, gMag.heading, gMag.yawRatio,
    gBaro.alt, gFc.vz, gFc.altTarget, gBaro.pressPa, gBaro.tempC,
    gGps.fix, gGps.sats, gGps.lat, gGps.lon, gGps.alt, gGps.speed, gGps.course, gGps.hdop, (unsigned long)gGps.baud,
    (unsigned long)gGps.bytesPerSec, (unsigned long)gGps.nmeaOk, (unsigned long)gGps.nmeaFail, (unsigned long)gGps.ubxOk,
    gGps.fixType, (unsigned long)gGps.bytes,
    ch[0], ch[1], ch[2], ch[3], ch[4], ch[5], ch[6], ch[7], ch[8], ch[9], ch[10], ch[11], ch[12], ch[13], ch[14], ch[15],
    gRc.link, gRc.rssi, gRc.lq, gRc.snr,
    gBatt.voltage, gBatt.cells, gBatt.pct, gBatt.warn, gBatt.crit,
    gFc.armed, gFc.mode, gFc.failsafe, (unsigned long)gFc.armBlock,
    gFc.motor[0], gFc.motor[1], gFc.motor[2], gFc.motor[3], gFc.throttle,
    gFc.loopHz, (unsigned long)gFc.loopUs, (unsigned long)gFc.loopMaxUs,
    gFc.attHz, (unsigned long)gFc.attUs, (unsigned long)gFc.attMaxUs, (unsigned long)st, gImu.tempC,
    gCal.mode, gCal.progress, gCal.acc6Done, (unsigned long)gCal.magSamples,
    gFc.rateSp[0], gFc.rateSp[1], gFc.rateSp[2], gFc.pidOut[0], gFc.pidOut[1], gFc.pidOut[2],
    gFc.ffOut[0], gFc.ffOut[1], gFc.ffOut[2], gFc.dGain[0], gFc.dGain[1], gFc.dGain[2], gFc.tpa, gFc.antiGrav, (gFc.pidOn ? 1 : 0) | (gFc.airborne ? 2 : 0),
    (unsigned long)gFc.boxMask, (unsigned long)gFc.activeMask, gFc.hoverEst, gFc.hoverLearned ? 1 : 0, gFc.altEst, gFc.accBias, gFc.baroCorr, gFc.gpsAltOk ? 1 : 0,
    gFc.vib[0], gFc.vib[1], gFc.vib[2], (unsigned long)gFc.accClip, (gFc.landed ? 1 : 0) | (gFc.fsCtrlDescent ? 2 : 0),
    (unsigned long)gFc.navFlags, gFc.posN, gFc.posE, gFc.velN, gFc.velE, gFc.tgtN, gFc.tgtE, gGps.hAcc, gFc.homeDist, gFc.homeBrg, (unsigned long)gFc.navGlitch, gGps.sAcc,
    gFc.dynHz[0][0], gFc.dynHz[0][1], gFc.dynHz[0][2], gFc.dynHz[1][0], gFc.dynHz[1][1], gFc.dynHz[1][2], gFc.dynHz[2][0], gFc.dynHz[2][1], gFc.dynHz[2][2],
    bb.state, (unsigned long)bb.used, (unsigned long)bb.cap, (unsigned long)bb.saved, (unsigned long)bb.savePct, bb.seconds, bb.savedSec, (unsigned long)bb.flights, (unsigned long)bb.unsaved,
    gFc.rthState, gFc.rthWhy, gFc.rthTgtAlt, gFc.rthByFs ? 1 : 0,
    gFc.altInnovSd, gFc.accZ, gFc.accZSp, gFc.battComp, gFc.vibClip ? 1 : 0, gFc.gndEffect ? 1 : 0,
    rf.link, rf.proto, (unsigned long)rf.baud, (unsigned long)rf.bps, (unsigned long)rf.fps, (unsigned long)rf.crcErr, rf.distHz, rf.flowHz,
    rf.distM, rf.distOk, rf.strength, rf.precision, gFc.rfOk, gFc.rfAgl, gFc.rfVz, gFc.surface, (unsigned long)gFc.rfSteps, (unsigned long)gFc.rfSpikes,
    rf.scanning, rf.hb, rf.present,
    rf.flowX, rf.flowY, rf.flowOk, rf.flowQ, rf.flowUnit, (unsigned)PRM(FLOW_CAL_UNIT), gFc.flowGood, gFc.flowVx, gFc.flowVy, (unsigned long)gFc.flowRejects,
    gFc.flowCal, (unsigned long)gFc.flowCalN, gFc.flowCalRate, gFc.altCtrl,
    gFc.loopStage[0], gFc.loopStage[1], gFc.loopStage[2], gFc.loopStage[3], gFc.loopStage[4], gFc.loopCpuMax, (unsigned long)gFc.imuMiss,
    gFc.dRms[0], gFc.pRms[0], gFc.dRms[1], gFc.pRms[1], gFc.satPct,
    gFc.afState, gFc.afTgt, gFc.atState, gFc.atAxis, gFc.atProg, gFc.atAmp,
    Flight::atuneReport().have, Flight::atuneReport().applied, Flight::atuneReport().saved,
    gMotorTest.active, (unsigned long)ESP.getFreeHeap(),
    gFc.safetyAct, gFc.battRemainS, gFc.crashWhy, (unsigned long)gFc.crashCount, gFc.thrNotchHz, gFc.windN, gFc.windE, gFc.windOk ? 1 : 0,
    gFc.magMotPct, gFc.tcGyroRange, gFc.tcBaroRange, gFc.navMode, gFc.misIdx, gFc.misN, gFc.misState, gFc.misDist, gFc.headless ? 1 : 0,
    gFc.orbitR, gFc.orbitV, gFc.cruiseV, gFc.followDist, Mavlink::connected() ? 1 : 0, (unsigned long)Mavlink::txCount(), (unsigned long)Mavlink::rxCount(),
    Motors::mapValid() ? 1 : 0, (int)PRM(BEEP_EN), (int)Motors::proto());
  if (full) { if (n <= 0 || n >= (int)sizeof(b)) return; nFull = n; }

  // Gửi riêng từng client: một client chậm/chết không làm dừng client khác
  Cl list[MAX_CL];
  portENTER_CRITICAL(&clMux);
  memcpy(list, cls, sizeof(list));
  portEXIT_CRITICAL(&clMux);
  uint32_t now = millis();
  for (int i = 0; i < MAX_CL; i++) {
    Cl& c = list[i];
    if (!c.id || c.paused) continue;
    if (full) c.pendFull = true;
    if (++c.cnt < c.div) goto wb;                // giảm tốc cho client chậm
    c.cnt = 0;
    if (ws.availableForWrite(c.id)) {
      bool sendFull = c.pendFull && nFull > 0;
      if (sendFull) { ws.text(c.id, b, nFull); c.pendFull = false; } else ws.text(c.id, fb, nFast);
      tlmSent++;
      c.fullSince = 0;
      if (++c.ok > 60 && c.div > 1) { c.div--; c.ok = 0; }
    } else {
      tlmDropped++; c.ok = 0;
      if (c.div < 6) c.div++;                    // 20 Hz -> tối thiểu ~3 Hz, vẫn giữ kết nối
      if (!c.fullSince) c.fullSince = now ? now : 1;
      else if (now - c.fullSince > 6000) {       // kẹt 6 s: client đã chết -> đóng để giải phóng
        msgPush(1, "GCS #%lu không nhận dữ liệu 6 s — đóng kết nối", (unsigned long)c.id);
        ws.close(c.id);
        c.fullSince = 0;
      }
    }
  wb:
    portENTER_CRITICAL(&clMux);
    for (auto& x : cls) if (x.id == c.id) { x.fullSince = c.fullSince; x.div = c.div; x.cnt = c.cnt; x.ok = c.ok; x.pendFull = c.pendFull; }
    portEXIT_CRITICAL(&clMux);
  }
}

// Phổ gyro (cho trang Tuning) — chỉ gửi cho client đã bật, 5 Hz
static void sendFft() {
  Cl list[MAX_CL];
  portENTER_CRITICAL(&clMux);
  memcpy(list, cls, sizeof(list));
  portEXIT_CRITICAL(&clMux);
  bool any = false;
  for (auto& c : list) any |= c.id && c.fft && !c.paused;
  if (!any) return;
  static char b[1400];
  static float sp[3][64];
  float fs = 0;
  for (int a = 0; a < 3; a++) if (!Flight::dynSpectrum(a, sp[a], 64, fs)) return;
  int n = snprintf(b, sizeof(b), "{\"t\":\"fft\",\"fs\":%.0f,\"ax\":[", fs);
  for (int a = 0; a < 3; a++) {
    n += snprintf(b + n, sizeof(b) - n, a ? ",[" : "[");
    for (int i = 0; i < 64 && n < (int)sizeof(b) - 16; i++) n += snprintf(b + n, sizeof(b) - n, i ? ",%d" : "%d", (int)lrintf(sp[a][i]));
    n += snprintf(b + n, sizeof(b) - n, "]");
  }
  n += snprintf(b + n, sizeof(b) - n, "]}");
  if (n >= (int)sizeof(b) - 1) return;
  for (auto& c : list) if (c.id && c.fft && !c.paused && ws.availableForWrite(c.id)) ws.text(c.id, b, n);
}

void loop() {
  static uint32_t lastTl = 0, lastClean = 0, lastFft = 0;
  uint32_t now = millis();
  // Đang tải log blackbox: nhường băng thông WiFi / TCP cho việc tải. Chỉ gửi gói "còn sống" 2 Hz (kèm % tải) để
  // trình duyệt không tưởng mất kết nối, và không đóng client vì chậm (hàng đợi đầy là do việc tải, không phải client chết).
  if (Blackbox::downloading()) {
    static uint32_t lastKa = 0;
    if (now - lastKa >= 500) {
      lastKa = now;
      char b[48]; int n = snprintf(b, sizeof(b), "{\"t\":\"ka\",\"dl\":%u}", (unsigned)Blackbox::downloadPct());
      Cl list[MAX_CL];
      portENTER_CRITICAL(&clMux);
      for (auto& x : cls) x.fullSince = 0;
      memcpy(list, cls, sizeof(list));
      portEXIT_CRITICAL(&clMux);
      for (auto& c : list) if (c.id && ws.availableForWrite(c.id)) ws.text(c.id, b, n);
    }
  } else {
    if (now - lastFft >= 200) { lastFft = now; sendFft(); }
    uint32_t period = 1000 / (uint32_t)constrain(PRM(TLM_RATE), 2.0f, 50.0f);
    if (now - lastTl >= period) { lastTl = now; sendTelemetry(); }
  }

  // Gửi thông báo trong hàng đợi
  uint8_t sev; char m[128];
  while (msgPop(sev, m, sizeof(m))) {
    if (Serial.availableForWrite() > 64) Serial.printf("[%c] %s\n", sev == 0 ? 'I' : sev == 1 ? 'W' : 'E', m);
    Mavlink::statusText(sev, m);
    if (ws.count() == 0) continue;
    JsonDocument d; d["t"] = "msg"; d["s"] = sev; d["m"] = m;
    sendJson(nullptr, d);
  }

  if (now - lastClean > 1000) { lastClean = now; ws.cleanupClients(4); }
  if (rebootReq && (int32_t)(now - rebootAt) > 0) ESP.restart();
}

} // namespace WebGcs
