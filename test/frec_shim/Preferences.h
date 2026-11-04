#pragma once
#include "Arduino.h"
#include <map>
#include <vector>
// NVS giả trong bộ nhớ
class Preferences {
  static std::map<std::string, std::vector<uint8_t>>& db() { static std::map<std::string, std::vector<uint8_t>> d; return d; }
  std::string ns;
  std::string k(const char* x) { return ns + "/" + x; }
 public:
  bool begin(const char* n, bool) { ns = n; return true; } void end() {}
  bool isKey(const char* x) { return db().count(k(x)); }
  void remove(const char* x) { db().erase(k(x)); }
  template <class T> void putT(const char* x, T v) { auto& d = db()[k(x)]; d.assign((uint8_t*)&v, (uint8_t*)&v + sizeof(T)); }
  template <class T> T getT(const char* x, T def) { if (!isKey(x)) return def; T v; memcpy(&v, db()[k(x)].data(), sizeof(T)); return v; }
  void putFloat(const char* x, float v) { putT(x, v); } float getFloat(const char* x, float d) { return getT(x, d); }
  void putUChar(const char* x, uint8_t v) { putT(x, v); } uint8_t getUChar(const char* x, uint8_t d) { return getT(x, d); }
  size_t putBytes(const char* x, const void* b, size_t n) { auto& d = db()[k(x)]; d.assign((uint8_t*)b, (uint8_t*)b + n); return n; }
  size_t getBytes(const char* x, void* b, size_t n) { if (!isKey(x)) return 0; auto& d = db()[k(x)]; size_t m = std::min(n, d.size()); memcpy(b, d.data(), m); return m; }
  void putString(const char* x, const String& v) { auto& d = db()[k(x)]; d.assign(v.s.begin(), v.s.end()); }
  String getString(const char* x, const char* def) { if (!isKey(x)) return String(def); auto& d = db()[k(x)]; return String(std::string(d.begin(), d.end()).c_str()); }
};
