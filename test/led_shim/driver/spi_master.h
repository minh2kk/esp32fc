#pragma once
// SPI giả cho test/led_test.cpp: ghi lại mọi khung được phát
#include <cstdint>
#include <cstring>
#include <vector>
typedef int esp_err_t;
#define ESP_OK 0
#define SPI3_HOST 2
#define SPI_DMA_CH_AUTO 3
struct spi_bus_config_t { int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num, max_transfer_sz; };
struct spi_device_interface_config_t { int clock_speed_hz, mode, spics_io_num, queue_size; };
struct spi_transaction_t { size_t length; const void* tx_buffer; };
typedef int* spi_device_handle_t;
struct SpiLog { std::vector<std::vector<uint8_t>> frames; int clk = 0, pin = -1; bool pending = false; };
inline SpiLog& spiLog() { static SpiLog l; return l; }
inline esp_err_t spi_bus_initialize(int, const spi_bus_config_t* b, int) { spiLog().pin = b->mosi_io_num; return ESP_OK; }
inline esp_err_t spi_bus_add_device(int, const spi_device_interface_config_t* d, spi_device_handle_t* h) { static int x; *h = &x; spiLog().clk = d->clock_speed_hz; return ESP_OK; }
inline esp_err_t spi_bus_remove_device(spi_device_handle_t) { return ESP_OK; }
inline esp_err_t spi_bus_free(int) { return ESP_OK; }
inline esp_err_t spi_device_queue_trans(spi_device_handle_t, spi_transaction_t* t, int) {
  const uint8_t* p = (const uint8_t*)t->tx_buffer; spiLog().frames.emplace_back(p, p + t->length / 8); spiLog().pending = true; return ESP_OK; }
inline esp_err_t spi_device_get_trans_result(spi_device_handle_t, spi_transaction_t** r, int) {
  if (!spiLog().pending) return 1; spiLog().pending = false; *r = nullptr; return ESP_OK; }
