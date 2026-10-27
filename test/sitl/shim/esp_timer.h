#pragma once
#include <cstdint>
uint64_t sitlNowUs();
inline int64_t esp_timer_get_time() { return (int64_t)sitlNowUs(); }
