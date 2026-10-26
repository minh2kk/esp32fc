#pragma once
#include <cstdint>
inline uint32_t esp_rom_crc32_le(uint32_t crc, const uint8_t* b, uint32_t n) {
  crc = ~crc; for (uint32_t i = 0; i < n; i++) { crc ^= b[i]; for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1)); } return ~crc;
}
