#pragma once
#include <cstdlib>
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
inline void* heap_caps_malloc(size_t n, int) { return calloc(1, n); }
#define MALLOC_CAP_DMA 4
#define MALLOC_CAP_INTERNAL 8
inline void* heap_caps_calloc(size_t n, size_t s, int) { return calloc(n, s); }
