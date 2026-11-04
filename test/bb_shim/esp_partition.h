// Flash NOR giả: xóa theo sector 4 KB -> 0xFF; ghi chỉ đổi bit 1 -> 0 (AND), như chip thật.
#pragma once
#include <cstdint>
#include <cstring>
#include <vector>
#include <cstdio>
#define ESP_PARTITION_TYPE_DATA 1
#define ESP_PARTITION_SUBTYPE_DATA_SPIFFS 0x82
struct esp_partition_t { uint32_t size; };
extern esp_partition_t gTestPart; extern std::vector<uint8_t> gTestFlash; extern int gTestErases;
// Mất điện giả: sau gTestCutOps lần ghi/xóa nữa thì flash không đổi gì nữa (như rút pin khi đang lưu)
extern long gTestCutOps;
inline bool testDead() { if (gTestCutOps < 0) return false; if (gTestCutOps == 0) return true; gTestCutOps--; return false; }
inline const esp_partition_t* esp_partition_find_first(int, int, const char*) { return gTestPart.size ? &gTestPart : nullptr; }
inline int esp_partition_read(const esp_partition_t*, uint32_t off, void* d, size_t n) { if (off + n > gTestPart.size) { printf("ĐỌC NGOÀI VÙNG %u+%zu\n", off, n); return 1; } memcpy(d, &gTestFlash[off], n); return 0; }
inline int esp_partition_write(const esp_partition_t*, uint32_t off, const void* s, size_t n) {
  if (off + n > gTestPart.size) { printf("GHI NGOÀI VÙNG %u+%zu\n", off, n); return 1; }
  if (testDead()) return 0;
  const uint8_t* b = (const uint8_t*)s; for (size_t i = 0; i < n; i++) gTestFlash[off + i] &= b[i]; return 0;
}
inline int esp_partition_erase_range(const esp_partition_t*, uint32_t off, size_t n) {
  if ((off & 4095) || (n & 4095) || off + n > gTestPart.size) { printf("XÓA SAI %u+%zu\n", off, n); return 1; }
  if (testDead()) return 0;
  memset(&gTestFlash[off], 0xFF, n); gTestErases++; return 0;
}
// mmap giả: trỏ thẳng vào ảnh flash trong RAM (đọc được ngay cả sau khi ghi, như cache đã được làm mới)
#define ESP_PARTITION_MMAP_DATA 0
typedef uint32_t esp_partition_mmap_handle_t;
extern int gTestMaps;
inline int esp_partition_mmap(const esp_partition_t*, size_t off, size_t, int, const void** p, esp_partition_mmap_handle_t* h) { *p = &gTestFlash[off]; *h = 1; gTestMaps++; return 0; }
inline void esp_partition_munmap(esp_partition_mmap_handle_t) { gTestMaps--; }
