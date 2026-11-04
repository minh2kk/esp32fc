// Web GCS: WiFi AP/STA, HTTP (trang nhúng gzip), WebSocket telemetry/lệnh, OTA
#include "webgcs.h"
#include "telemetry_fields.h"
#include "cpuprof.h"
#include <esp_wifi.h>
#include "config.h"
#include "state.h"
#include "params.h"
#include "flight.h"
#include "motors.h"
#include "sensors.h"
#include "web_index_gz.h"
#include "blackbox.h"
#include "flightrec.h"
#include <WiFi.h>
#include "mavlink.h"
#include "missionstore.h"
#include "led.h"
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
struct Cl { uint32_t id = 0; bool paused = false; uint32_t fullSince = 0; bool fft = false, cpu = false;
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
static void clCpu(uint32_t id, bool on) {
  portENTER_CRITICAL(&clMux);
  for (auto& c : cls) if (c.id == id) c.cpu = on;
  portEXIT_CRITICAL(&clMux);
}

// ------------------------------------------------------------------
static void sendSchema(AsyncWebSocketClient* c);   // bảng telemetry nhị phân (định nghĩa ở dưới)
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

// Lịch sử thông báo: GCS kết nối sau (vd. sau khi hạ cánh) vẫn thấy được thông báo lúc bay (lý do DISARM, cảnh báo pin...)
static constexpr int HIST = 40;
static struct { uint32_t ms, q; uint8_t sev; char text[128]; } hist[HIST];
static uint32_t histSeq = 0;
static void histAdd(uint8_t sev, const char* m) {
  auto& h = hist[histSeq % HIST]; h.ms = millis(); h.sev = sev; h.q = ++histSeq; strlcpy(h.text, m, sizeof(h.text));
}
static void sendHist(AsyncWebSocketClient* c) {
  uint32_t n = histSeq < HIST ? histSeq : HIST, now = millis();
  JsonDocument d; d["t"] = "msghist"; JsonArray a = d["l"].to<JsonArray>();
  for (uint32_t i = histSeq - n; i < histSeq; i++) {
    auto& h = hist[i % HIST]; JsonArray e = a.add<JsonArray>();
    e.add(h.q); e.add((now - h.ms) / 1000); e.add(h.sev); e.add(h.text);
  }
  sendJson(c, d);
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
  d["frec"] = FlightRec::alert();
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

// Màu tự đặt của dải LED: chuỗi hex RRGGBB × 64
static void sendLed(AsyncWebSocketClient* c) {
  uint8_t px[Led::MAXN * 3]; Led::getPixels(px);
  static const char* H = "0123456789abcdef";
  char b[24 + Led::MAXN * 6];
  int w = snprintf(b, sizeof(b), "{\"t\":\"led\",\"c\":\"");
  for (int i = 0; i < Led::MAXN * 3; i++) { b[w++] = H[px[i] >> 4]; b[w++] = H[px[i] & 15]; }
  b[w++] = '"'; b[w++] = '}'; b[w] = 0;
  if (c) c->text(b, w); else ws.textAll(b, w);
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
  else if (!strcmp(cmd, "cpu_on")) { clCpu(c->id(), d["on"] | false); }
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
  else if (!strcmp(cmd, "led_get")) sendLed(c);
  else if (!strcmp(cmd, "led_set")) {     // áp dụng ngay; FC tự lưu flash khi DISARM
    const char* h = d["c"] | ""; size_t n = strlen(h) / 6; if (n > Led::MAXN) n = Led::MAXN;
    uint8_t px[Led::MAXN * 3]; Led::getPixels(px);
    auto hx = [](char ch) -> uint8_t { return ch <= '9' ? ch - '0' : (ch | 32) - 'a' + 10; };
    for (size_t i = 0; i < n * 3; i++) px[i] = (uint8_t)(hx(h[2 * i]) << 4 | hx(h[2 * i + 1]));
    Led::setPixels(px, Led::MAXN);
  }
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
    sendSchema(c);
    sendInfo(c);
    sendParams(c);
    sendHist(c);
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

  // Bản ghi chuyến bay nhẹ: /frec (danh sách) hoặc /frec?seq=n (một bản ghi)
  server.on("/frec", HTTP_GET, [](AsyncWebServerRequest* r) {
    String j = r->hasParam("seq") ? FlightRec::getJson((uint32_t)r->getParam("seq")->value().toInt()) : FlightRec::listJson();
    if (!j.length()) { r->send(404, "text/plain", "Không có"); return; }
    AsyncWebServerResponse* res = r->beginResponse(200, "application/json", j);
    res->addHeader("Cache-Control", "no-store");
    r->send(res);
  });

  server.onNotFound([](AsyncWebServerRequest* r) { r->redirect("/"); });
  server.begin();
}

// ------------------------------------------------------------------
// ---- Telemetry nhị phân (xem telemetry_fields.h) ----
// Khung: [loại 1 B][phiên bản bảng 1 B][các trường theo đúng thứ tự bảng, little-endian, không đệm]
enum : uint8_t { TLM_KIND_FAST = 1, TLM_KIND_FULL = 2, TLM_KIND_FFT = 3 };
#define TLM_S(path, t, p, e) path ":" #t ":" #p ","
static const char TLM_SCHEMA_FAST[] = TLM_FAST(TLM_S);
static const char TLM_SCHEMA_FULL[] = TLM_FULL(TLM_S);
#undef TLM_S
#define TLM_SZ(path, t, p, e) + (sizeof(#t) == 2 && #t[0] == 'd' ? 8 : 4)
static constexpr int TLM_FAST_MAX = 2 TLM_FAST(TLM_SZ), TLM_FULL_MAX = 2 TLM_FULL(TLM_SZ);
#undef TLM_SZ
static uint8_t tlmVer() {           // băm bảng: trình duyệt bỏ khung không khớp bảng đã nhận
  static uint8_t v = 0;
  if (!v) { uint32_t h = 2166136261u; for (const char* q : {TLM_SCHEMA_FAST, TLM_SCHEMA_FULL}) for (; *q; q++) h = (h ^ (uint8_t)*q) * 16777619u; v = (uint8_t)(h | 1); }
  return v;
}
struct TlmW {
  uint8_t* p;
  void hdr(uint8_t kind) { *p++ = kind; *p++ = tlmVer(); }
  void f(float v) { memcpy(p, &v, 4); p += 4; }
  void i(int32_t v) { memcpy(p, &v, 4); p += 4; }
  void u(uint32_t v) { memcpy(p, &v, 4); p += 4; }
  void d(double v) { memcpy(p, &v, 8); p += 8; }
};
static void sendSchema(AsyncWebSocketClient* c) {
  String s; s.reserve(sizeof(TLM_SCHEMA_FAST) + sizeof(TLM_SCHEMA_FULL) + 64);
  s += "{\"t\":\"tls\",\"v\":"; s += tlmVer(); s += ",\"fast\":\""; s += TLM_SCHEMA_FAST; s += "\",\"full\":\""; s += TLM_SCHEMA_FULL; s += "\"}";
  c->text(s);
}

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
  // Khung đầy đủ (mọi trường) 1/4 số lần; còn lại là khung nhanh. Nhị phân theo bảng telemetry_fields.h:
  // không còn ~300 lần định dạng số thực bằng snprintf mỗi khung (vài ms CPU core 0), gói nhỏ hơn ~3 lần.
  static uint32_t tick = 0;
  static uint8_t b[TLM_FULL_MAX], fb[TLM_FAST_MAX];
  static int nFull = 0;
  bool full = (tick++ & 3) == 0;
  int nFast = 0;
#define TLM_W(path, t, p, e) w.t(e);
  if (!full) {
    TlmW w{fb}; w.hdr(TLM_KIND_FAST);
    TLM_FAST(TLM_W)
    nFast = w.p - fb;
  }
  int n = 0;
  if (full) {
    TlmW w{b}; w.hdr(TLM_KIND_FULL);
    TLM_FULL(TLM_W)
    n = w.p - b;
  }
#undef TLM_W
  if (full) nFull = n;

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
      if (sendFull) { ws.binary(c.id, b, nFull); c.pendFull = false; } else ws.binary(c.id, fb, nFast);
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
  // Nhị phân: [3][phiên bản][fs float32][3 trục x 64 int16 (dB x1)] = 390 byte (JSON cũ ~900 byte + 200 lần snprintf)
  static uint8_t b[2 + 4 + 3 * 64 * 2];
  static float sp[3][64];
  float fs = 0;
  for (int a = 0; a < 3; a++) if (!Flight::dynSpectrum(a, sp[a], 64, fs)) return;
  b[0] = TLM_KIND_FFT; b[1] = tlmVer(); memcpy(b + 2, &fs, 4);
  for (int a = 0; a < 3; a++) for (int i = 0; i < 64; i++) { int16_t v = (int16_t)lrintf(constrain(sp[a][i], -32000.0f, 32000.0f)); memcpy(b + 6 + (a * 64 + i) * 2, &v, 2); }
  for (auto& c : list) if (c.id && c.fft && !c.paused && ws.availableForWrite(c.id)) ws.binary(c.id, b, sizeof(b));
}

// Tải CPU (trang Hệ thống) — chỉ gửi cho client đang mở bảng, 1 Hz. Bảng task FreeRTOS chỉ lấy khi DISARM.
static void sendCpu() {
  Cl list[MAX_CL];
  portENTER_CRITICAL(&clMux);
  memcpy(list, cls, sizeof(list));
  portEXIT_CRITICAL(&clMux);
  bool any = false;
  for (auto& c : list) any |= c.id && c.cpu && !c.paused;
  if (!any) return;
  static char b[3000];
  int n = CpuProf::json(b, sizeof(b), !gFc.armed);
  if (n <= 0) return;
  for (auto& c : list) if (c.id && c.cpu && !c.paused && ws.availableForWrite(c.id)) ws.text(c.id, b, n);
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
    { static uint32_t lastCpu = 0; if (now - lastCpu >= 1000) { lastCpu = now; sendCpu(); } }
    uint32_t period = 1000 / (uint32_t)constrain(PRM(TLM_RATE), 2.0f, 50.0f);
    if (now - lastTl >= period) { lastTl = now; sendTelemetry(); }
  }

  // Gửi thông báo trong hàng đợi
  uint8_t sev; char m[128];
  while (msgPop(sev, m, sizeof(m))) {
    if (Serial.availableForWrite() > 64) Serial.printf("[%c] %s\n", sev == 0 ? 'I' : sev == 1 ? 'W' : 'E', m);
    Mavlink::statusText(sev, m);
    FlightRec::note(sev, m);
    histAdd(sev, m);
    if (ws.count() == 0) continue;
    JsonDocument d; d["t"] = "msg"; d["s"] = sev; d["m"] = m; d["q"] = histSeq;
    sendJson(nullptr, d);
  }

  if (now - lastClean > 1000) { lastClean = now; ws.cleanupClients(4); }
  if (rebootReq && (int32_t)(now - rebootAt) > 0) ESP.restart();
}

} // namespace WebGcs
