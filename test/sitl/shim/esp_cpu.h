#pragma once
#include <cstdint>
#include <x86intrin.h>
// SITL: bộ đếm chu kỳ của CPU máy tính (để so tỉ lệ thời gian giữa các chặng, không phải số µs trên ESP32)
inline uint32_t esp_cpu_get_cycle_count() { return (uint32_t)__rdtsc(); }
