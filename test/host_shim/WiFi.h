#pragma once
#include "Arduino.h"
#include <arpa/inet.h>
struct IPAddress {
  uint32_t a = 0; IPAddress() {} IPAddress(uint32_t x) : a(x) {}
  String toString() const { in_addr i; i.s_addr = a; return String(inet_ntoa(i)); }
};
#define WIFI_MODE_STA 1
#define WL_CONNECTED 3
struct WiFiClass {
  int getMode() { return 0; } int status() { return 0; }
  IPAddress broadcastIP() { return IPAddress(inet_addr("127.0.0.1")); }
  IPAddress softAPBroadcastIP() { return IPAddress(inet_addr("127.0.0.1")); }
};
static WiFiClass WiFi;
