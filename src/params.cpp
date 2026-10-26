#include "params.h"
#include "config.h"
#include "state.h"
#include <Preferences.h>

const ParamDef PARAM_DEFS[PARAM_COUNT] = {
#define X(n, d, mn, mx, g, rb, desc) { #n, (float)(d), (float)(mn), (float)(mx), g, rb, desc },
  PARAM_LIST(X)
#undef X
};

float P[PARAM_COUNT];
WifiCfg gWifi;

static Preferences prefs;

void paramsResetDefaults() {
  for (int i = 0; i < PARAM_COUNT; i++) P[i] = PARAM_DEFS[i].def;
}

void paramsBegin() {
  paramsResetDefaults();
  prefs.begin("params", true);
  for (int i = 0; i < PARAM_COUNT; i++) {
    if (prefs.isKey(PARAM_DEFS[i].name)) {
      float v = prefs.getFloat(PARAM_DEFS[i].name, PARAM_DEFS[i].def);
      if (!isnan(v)) P[i] = constrain(v, PARAM_DEFS[i].min, PARAM_DEFS[i].max);
    }
  }
  prefs.end();

  prefs.begin("wifi", true);
  gWifi.mode = prefs.getUChar("mode", 0);  // 0 = AP, 1 = STA (fallback AP)
  strlcpy(gWifi.ssid,   prefs.getString("ssid", "").c_str(), sizeof(gWifi.ssid));
  strlcpy(gWifi.pass,   prefs.getString("pass", "").c_str(), sizeof(gWifi.pass));
  strlcpy(gWifi.apSsid, prefs.getString("apssid", WIFI_AP_SSID).c_str(), sizeof(gWifi.apSsid));
  strlcpy(gWifi.apPass, prefs.getString("appass", WIFI_AP_PASS).c_str(), sizeof(gWifi.apPass));
  prefs.end();
}

void paramsSave() {
  prefs.begin("params", false);
  for (int i = 0; i < PARAM_COUNT; i++) {
    // chỉ lưu giá trị khác mặc định để tiết kiệm NVS
    if (P[i] != PARAM_DEFS[i].def) prefs.putFloat(PARAM_DEFS[i].name, P[i]);
    else if (prefs.isKey(PARAM_DEFS[i].name)) prefs.remove(PARAM_DEFS[i].name);
  }
  prefs.end();
}

static volatile bool saveDeferred = false;
bool paramsSaveSafe() {
  if (gFc.armed) {
    if (!saveDeferred) msgPush(1, "Đang ARM: tham số sẽ được LƯU khi DISARM (ghi flash lúc bay làm khựng cả 2 core)");
    saveDeferred = true;
    return false;
  }
  paramsSave();
  return true;
}
void paramsService() {
  if (saveDeferred && !gFc.armed) { saveDeferred = false; paramsSave(); msgPush(0, "Đã lưu tham số (hoãn từ lúc đang bay)"); }
}

void wifiCfgSave() {
  prefs.begin("wifi", false);
  prefs.putUChar("mode", gWifi.mode);
  prefs.putString("ssid", gWifi.ssid);
  prefs.putString("pass", gWifi.pass);
  prefs.putString("apssid", gWifi.apSsid);
  prefs.putString("appass", gWifi.apPass);
  prefs.end();
}

int paramFind(const char* name) {
  for (int i = 0; i < PARAM_COUNT; i++)
    if (strcmp(PARAM_DEFS[i].name, name) == 0) return i;
  return -1;
}

bool paramSet(int idx, float v) {
  if (idx < 0 || idx >= PARAM_COUNT || isnan(v)) return false;
  P[idx] = constrain(v, PARAM_DEFS[idx].min, PARAM_DEFS[idx].max);
  return true;
}
