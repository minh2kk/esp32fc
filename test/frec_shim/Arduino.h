// Shim cho test/frec_test.cpp: đồng hồ ảo + Arduino tối thiểu (flash giả dùng chung test/bb_shim/esp_partition.h)
#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <algorithm>
using std::isnan;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) (void)(x)
#define portEXIT_CRITICAL(x) (void)(x)
#define IRAM_ATTR
#define ESP_OK 0
typedef int esp_err_t;
inline uint32_t gTestMs = 0;
inline uint32_t millis() { return gTestMs; }
inline uint32_t micros() { return gTestMs * 1000; }
template <class T, class L, class H> inline T constrain(T v, L lo, H hi) { return v < lo ? (T)lo : v > hi ? (T)hi : v; }
inline float constrain(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
inline size_t strlcpy_(char* d, const char* s, size_t n) { size_t l = strlen(s); if (n) { size_t c = l < n - 1 ? l : n - 1; memcpy(d, s, c); d[c] = 0; } return l; }
#define strlcpy strlcpy_
class String {
 public:
  std::string s;
  String() {} String(const char* c) : s(c ? c : "") {}
  const char* c_str() const { return s.c_str(); }
  size_t length() const { return s.size(); }
  void reserve(size_t n) { s.reserve(n); }
  String operator+(const char* c) const { return String((s + c).c_str()); }
  String& operator+=(const char* c) { s += c; return *this; }
  String& operator+=(char c) { s += c; return *this; }
};
