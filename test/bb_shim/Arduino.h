// Shim cho test/bb_codec_test.cpp: Arduino tối thiểu + FreeRTOS giả (lưu flash chạy đồng bộ qua testDoSave)
#pragma once
#include "../host_shim/Arduino.h"
#include <cstdlib>
typedef void* TaskHandle_t;
#define pdTRUE 1
#define portMAX_DELAY 0xFFFFFFFFu
inline uint32_t ulTaskNotifyTake(int, uint32_t) { return 1; }
inline void xTaskNotifyGive(TaskHandle_t) {}
inline void vTaskDelay(int) {}
inline int xTaskCreatePinnedToCore(void (*)(void*), const char*, int, void*, int, TaskHandle_t* h, int) { *h = (void*)1; return 1; }
#define ESP_OK 0
typedef int esp_err_t;
typedef void* SemaphoreHandle_t;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return (void*)1; }
inline int xSemaphoreTake(SemaphoreHandle_t, uint32_t) { return 1; }
inline int xSemaphoreGive(SemaphoreHandle_t) { return 1; }
