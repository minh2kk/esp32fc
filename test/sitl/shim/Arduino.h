// Shim Arduino + FreeRTOS cho SITL (test/sitl/sitl.cpp): đồng hồ ảo, task chạy lần lượt (xác định, lặp lại được)
#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <string>
#include <algorithm>
using std::isnan; using std::min; using std::max;

#define IRAM_ATTR
#define DRAM_ATTR
#define PROGMEM
#define DEG_TO_RAD 0.017453292519943295
#define RAD_TO_DEG 57.29577951308232
#define RISING 1
#define OUTPUT 1
#define HIGH 1
#define LOW 0
template <class T, class L, class H> inline T constrain(T v, L lo, H hi) { return v < (T)lo ? (T)lo : v > (T)hi ? (T)hi : v; }

// ---- đồng hồ ảo (sitl.cpp) ----
uint64_t sitlNowUs();
inline uint32_t millis() { return (uint32_t)(sitlNowUs() / 1000); }
inline uint32_t micros() { return (uint32_t)sitlNowUs(); }
inline void delay(uint32_t) {}
inline void delayMicroseconds(uint32_t) {}
inline uint32_t getCpuFrequencyMhz() { return 240; }
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}

// ---- FreeRTOS tối thiểu ----
typedef void* TaskHandle_t;
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned UBaseType_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) (void)(x)
#define portEXIT_CRITICAL(x) (void)(x)
#define portENTER_CRITICAL_ISR(x) (void)(x)
#define portEXIT_CRITICAL_ISR(x) (void)(x)
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define portMAX_DELAY 0xFFFFFFFFu
#define configMAX_PRIORITIES 25
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portYIELD_FROM_ISR(x) (void)(x)
typedef void (*TaskFunction_t)(void*);
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char* name, uint32_t stack, void* arg, UBaseType_t prio, TaskHandle_t* h, int core);
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t timeout);
void vTaskNotifyGiveFromISR(TaskHandle_t h, BaseType_t* woken);
BaseType_t xTaskNotifyGive(TaskHandle_t h);
void vTaskDelay(TickType_t t);
void vTaskDelayUntil(TickType_t* last, TickType_t inc);
inline TickType_t xTaskGetTickCount() { return millis(); }
void attachInterrupt(int pin, void (*isr)(), int mode);

class String {
 public:
  std::string s;
  String() {} String(const char* c) : s(c ? c : "") {} String(const std::string& x) : s(x) {}
  const char* c_str() const { return s.c_str(); }
  String& operator=(const char* c) { s = c ? c : ""; return *this; }
  size_t length() const { return s.size(); }
  String& operator+=(const char* c) { s += c; return *this; }
  String& operator+=(const String& o) { s += o.s; return *this; }
};
struct EspClass { uint32_t getFreeHeap() { return 200000; } void restart() {} };
static EspClass ESP;
