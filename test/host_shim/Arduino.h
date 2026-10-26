// Shim tối thiểu để chạy mavlink.cpp / mission.cpp / params.cpp trên PC (test/mav_sitl.cpp)
#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <string>
#include <chrono>
#include <algorithm>
using std::isnan;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) (void)(x)
#define portEXIT_CRITICAL(x) (void)(x)
#define IRAM_ATTR
inline uint32_t millis() { using namespace std::chrono; static auto t0 = steady_clock::now(); return (uint32_t)duration_cast<milliseconds>(steady_clock::now() - t0).count(); }
inline uint32_t micros() { return millis() * 1000; }
template <class T, class L, class H> inline T constrain(T v, L lo, H hi) { return v < lo ? (T)lo : v > hi ? (T)hi : v; }
inline float constrain(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
class String {
 public:
  std::string s;
  String() {} String(const char* c) : s(c ? c : "") {} String(const std::string& x) : s(x) {} String(int v) : s(std::to_string(v)) {}
  const char* c_str() const { return s.c_str(); }
  String operator+(const String& o) const { return String(s + o.s); }
  friend String operator+(const char* a, const String& b) { return String(std::string(a) + b.s); }
  String& operator=(const char* c) { s = c; return *this; }
  size_t length() const { return s.size(); }
  String& operator+=(const char* c) { s += c; return *this; }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(char c) { s += c; return *this; }
  String& operator+=(int v) { s += std::to_string(v); return *this; }
  String& operator+=(unsigned v) { s += std::to_string(v); return *this; }
};
struct EspClass { uint64_t getEfuseMac() { return 0x123456789ABCull; } };
static EspClass ESP;
