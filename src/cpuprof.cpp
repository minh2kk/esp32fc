#include "cpuprof.h"
#include "state.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>

namespace CpuProf {

volatile float atUs[AT_N] = {};
volatile float syUs[SY_N] = {};
static uint32_t sySum[SY_N] = {};
static uint32_t syT0 = 0;
static portMUX_TYPE syMux = portMUX_INITIALIZER_UNLOCKED;

static inline float cycToUs(uint32_t c) { return c / (float)(getCpuFrequencyMhz() ? getCpuFrequencyMhz() : 240); }

void atPublish(const uint32_t cyc[AT_N], uint32_t loops) {
  if (!loops) return;
  for (int k = 0; k < AT_N; k++) atUs[k] = cycToUs(cyc[k]) / loops;
}

void syAdd(uint8_t k, uint32_t cycles) {
  if (k >= SY_N) return;
  sySum[k] += cycles;                                   // chỉ task hệ thống ghi
  uint32_t now = millis();
  if (now - syT0 >= 1000) {
    float s = 1000.0f / (now - syT0);
    portENTER_CRITICAL(&syMux);
    for (int i = 0; i < SY_N; i++) { syUs[i] = cycToUs(sySum[i]) * s; sySum[i] = 0; }
    portEXIT_CRITICAL(&syMux);
    syT0 = now;
  }
}

// ---- Bảng task ----
static constexpr int MAXT = 40;
struct Prev { TaskHandle_t h; uint64_t rt; };
static Prev prev[MAXT]; static int prevN = 0;
static uint64_t prevT = 0;
static TaskStatus_t st[MAXT];

int json(char* out, size_t n, bool withTasks) {
  int w = snprintf(out, n, "{\"t\":\"cpu\",\"at\":[");
  for (int k = 0; k < AT_N; k++) w += snprintf(out + w, n - w, k ? ",%.1f" : "%.1f", (double)atUs[k]);
  w += snprintf(out + w, n - w, "],\"sy\":[");
  for (int k = 0; k < SY_N; k++) w += snprintf(out + w, n - w, k ? ",%.0f" : "%.0f", (double)syUs[k]);
  w += snprintf(out + w, n - w, "]");
  if (withTasks) {
    uint64_t now = esp_timer_get_time();
    UBaseType_t cnt = uxTaskGetSystemState(st, MAXT, nullptr);
    float dt = prevT ? (float)(now - prevT) : 0;
    w += snprintf(out + w, n - w, ",\"tk\":[");
    bool first = true;
    Prev cur[MAXT]; int curN = 0;
    for (UBaseType_t i = 0; i < cnt && curN < MAXT; i++) {
      uint64_t rt = st[i].ulRunTimeCounter;
      cur[curN++] = { st[i].xHandle, rt };
      if (dt <= 0) continue;
      uint64_t prt = 0; bool found = false;
      for (int j = 0; j < prevN; j++) if (prev[j].h == st[i].xHandle) { prt = prev[j].rt; found = true; break; }
      if (!found || rt < prt) continue;
      float pct = (float)(rt - prt) * 100.0f / dt;           // % của MỘT core
      int core = st[i].xCoreID == 0 || st[i].xCoreID == 1 ? (int)st[i].xCoreID : -1;
      if (w > (int)n - 80) break;
      w += snprintf(out + w, n - w, "%s[\"%s\",%d,%.2f,%u,%u]", first ? "" : ",", st[i].pcTaskName, core, (double)pct,
                    (unsigned)st[i].uxCurrentPriority, (unsigned)(st[i].usStackHighWaterMark));
      first = false;
    }
    w += snprintf(out + w, n - w, "]");
    memcpy(prev, cur, sizeof(Prev) * curN); prevN = curN; prevT = now;
  } else prevT = 0;                                       // lần bật sau đo lại từ đầu
  w += snprintf(out + w, n - w, "}");
  return w < (int)n ? w : 0;
}

} // namespace CpuProf
