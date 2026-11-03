#pragma once
// Task WDT giả cho SITL: ghi lại lần nuôi cuối của từng người dùng (kịch bản kiểm tra có thể đọc)
#include <cstdint>
typedef int esp_err_t_wdt;
struct esp_task_wdt_config_t { uint32_t timeout_ms; uint32_t idle_core_mask; bool trigger_panic; };
typedef int* esp_task_wdt_user_handle_t;
#ifndef ESP_OK
#define ESP_OK 0
#endif
inline int& sitlWdtTimeout() { static int t = 0; return t; }
inline int esp_task_wdt_reconfigure(const esp_task_wdt_config_t* c) { sitlWdtTimeout() = (int)c->timeout_ms; return ESP_OK; }
inline int esp_task_wdt_init(const esp_task_wdt_config_t* c) { sitlWdtTimeout() = (int)c->timeout_ms; return ESP_OK; }
inline int esp_task_wdt_add_user(const char*, esp_task_wdt_user_handle_t* h) { static int u[2]; static int n = 0; *h = &u[n++ & 1]; return ESP_OK; }
uint64_t sitlNowUs();
inline int esp_task_wdt_reset_user(esp_task_wdt_user_handle_t h) { *h = (int)(sitlNowUs() / 1000); return ESP_OK; }
