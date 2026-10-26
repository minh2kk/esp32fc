#pragma once
#include <cstdlib>
#define MALLOC_CAP_SPIRAM 1
extern size_t gTestPsram;
inline size_t heap_caps_get_largest_free_block(int) { return gTestPsram; }
inline void* heap_caps_malloc(size_t n, int) { return calloc(1, n); }
