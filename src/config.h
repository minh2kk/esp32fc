#pragma once
// =====================================================================
//  ESP32-S3 N16R8 Flight Controller — sơ đồ chân flight-critical cố định
// =====================================================================
#define FW_NAME     "ESP32S3-FC"
#define FW_VERSION  "1.0.0"

// ---- ESC (quad X) ----
#define PIN_M1  4   // Front-left,  CCW
#define PIN_M2  5   // Front-right, CW
#define PIN_M3  6   // Rear-right,  CCW
#define PIN_M4  7   // Rear-left,   CW

// ---- ICM45686 trên FSPI riêng ----
#define PIN_IMU_CS    10
#define PIN_IMU_MOSI  11
#define PIN_IMU_SCK   12
#define PIN_IMU_MISO  13
#define PIN_IMU_INT1  14          // data-ready, rising edge
#define IMU_SPI_HZ    10000000UL  // mode 0, 10 MHz (dự phòng)
#define IMU_SPI_FAST_HZ 20000000UL // thử trước; tự về 10 MHz nếu kiểm tra lúc khởi động lỗi

// ---- I2C: QMC5883P + BMP280 ----
#define PIN_I2C_SDA   8
#define PIN_I2C_SCL   9
#define I2C_HZ        400000UL

// ---- GPS (UART2) — tên chân theo phía ESP32 ----
#define PIN_GPS_RX    15   // ESP RX  <- TX của GPS
#define PIN_GPS_TX    16   // ESP TX  -> RX của GPS
#define GPS_BAUD      115200

// ---- CRSF / ExpressLRS RP4TD (UART1) ----
#define PIN_CRSF_TX   17   // ESP TX  -> RX của RP4TD
#define PIN_CRSF_RX   18   // ESP RX  <- TX của RP4TD
#define CRSF_BAUD     420000

// ---- Cảm biến khoảng cách + optical flow (MicoAir MTF-01P) — UART0 (Serial vẫn là USB CDC) ----
// UART0 của ESP32-S3 nối qua ma trận GPIO sang 40/41 (hợp lệ: mọi UART ra được mọi chân GPIO). CỐ Ý tránh chân
// mặc định 43 (TX) / 44 (RX) của UART0: ROM bootloader in log và nghe lệnh nạp ở đó lúc khởi động, cảm biến đang phát
// dữ liệu vào GPIO44 có thể làm hỏng việc nạp qua UART. 40/41 không phải chân strapping (0, 3, 45, 46), không thuộc
// flash/PSRAM octal (26–37), không phải USB (19, 20); là chân JTAG MTDO/MTDI nhưng JTAG đi qua USB nên bỏ trống.
// Serial (log) chạy qua USB-CDC (ARDUINO_USB_CDC_ON_BOOT=1), log ESP-IDF được chuyển sang USB trong main.cpp.
#define PIN_MTF_RX    40   // ESP RX  <- TX của MTF-01P
#define PIN_MTF_TX    41   // ESP TX  -> RX của MTF-01P (gửi heartbeat MicoLink)

// ---- Pin: cầu chia 3,3k (trên) / 1k (dưới) => hệ số 4,3 ----
#define PIN_VBAT      1    // ADC1_CH0
#define VBAT_DIV_DEFAULT 4.3f

// ---- Loop ----
// Tần số vòng rate: tham số IMU_ODR (1,6 / 3,2 kHz)
#define CORE_FLIGHT   1
#define CORE_SYSTEM   0

// ---- WiFi mặc định (đổi được trên web) ----
#define WIFI_AP_SSID  "ESP32S3-FC"
#define WIFI_AP_PASS  "flycontrol"
#define MDNS_NAME     "esp32fc"
