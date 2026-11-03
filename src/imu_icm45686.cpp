// ICM-45686 driver — SPI mode 0, 10 MHz, FSPI riêng.
// Thanh ghi tham chiếu theo datasheet ICM-45686 (bank UI).
#include "sensors.h"
#include "config.h"
#include <SPI.h>
#include "fastmath.h"
#include <soc/spi_struct.h>
#include <soc/gpio_struct.h>
#include <hal/gpio_ll.h>

namespace Icm45686 {

static SPIClass spi(FSPI);
static const SPISettings SPI_CFG(IMU_SPI_HZ, MSBFIRST, SPI_MODE0);

// --- Thanh ghi ---
static constexpr uint8_t REG_ACCEL_DATA_X1 = 0x00;  // 0x00..0x05 accel, 0x06..0x0B gyro, 0x0C..0x0D temp
static constexpr uint8_t REG_PWR_MGMT0     = 0x10;
static constexpr uint8_t REG_INT1_CONFIG0  = 0x16;
static constexpr uint8_t REG_INT1_CONFIG2  = 0x18;
static constexpr uint8_t REG_ACCEL_CONFIG0 = 0x1B;
static constexpr uint8_t REG_GYRO_CONFIG0  = 0x1C;
static constexpr uint8_t REG_WHO_AM_I      = 0x72;
static constexpr uint8_t REG_MISC2         = 0x7F;
static constexpr uint8_t REG_IREG_ADDR_H   = 0x7C;  // truy cập thanh ghi gián tiếp (IPREG): địa chỉ 16 bit + dữ liệu 0x7E
static constexpr uint8_t REG_IREG_DATA     = 0x7E;
static constexpr uint16_t IPREG_GYRO_LPF   = 0xA4AC; // IPREG_SYS1_REG_172: bit 2:0 GYRO_UI_LPFBW_SEL (0 tắt, 1 ODR/4 … 6 ODR/128)
static constexpr uint16_t IPREG_ACCEL_LPF  = 0xA583; // IPREG_SYS2_REG_131: bit 2:0 ACCEL_UI_LPFBW_SEL
static constexpr uint8_t WHO_AM_I_VALUE    = 0xE9;

// FS_SEL (bit 6:4) | ODR (bit 3:0)
// ACCEL_UI_FS_SEL: 0 = ±32 g, 1 = ±16 g, 2 = ±8 g, 3 = ±4 g, 4 = ±2 g. GYRO_UI_FS_SEL: 1 = ±2000 °/s
static constexpr uint8_t ACCEL_FS_32G  = 0x0 << 4;
static constexpr uint8_t GYRO_FS_2000  = 0x1 << 4;
static constexpr uint8_t ODR_1600HZ    = 0x05;
static constexpr uint8_t ODR_3200HZ    = 0x04;

volatile uint32_t drdyCount = 0;
static bool littleEndian = true;
uint32_t spiHz = IMU_SPI_HZ;

// ---- Đọc nhanh ở mức thanh ghi (vòng rate, core 1) ----
// SPIClass mỗi lần đọc phải lấy mutex, digitalWrite CS, tách 2 lần truyền (1 byte địa chỉ + 14 byte), và toàn bộ
// nằm trên flash. Bus FSPI (= GPSPI2 trên S3) chỉ có IMU dùng, nên sau khi SPIClass đã cấu hình (chế độ, xung nhịp)
// ta tự chạy MỘT giao dịch song công 15 byte bằng thanh ghi — giống hệt spiTransferBytesNL của Arduino nhưng
// trong IRAM, không mutex. CS điều khiển bằng thanh ghi GPIO.
static spi_dev_t* const dev = &GPSPI2;
volatile uint32_t spiTimeouts = 0;
// Chờ cờ phần cứng có giới hạn: 15 byte ở 20 MHz mất ~6 µs; quá ~0,2–0,4 ms (bus kẹt) thì bỏ giao dịch, KHÔNG treo vòng bay.
static FC_HOT bool xfer(uint8_t* buf, int n) {        // song công, ghi đè buf; n <= 64
  uint32_t w[16];
  int L = (n + 3) >> 2;
  w[L - 1] = 0; memcpy(w, buf, n);
  gpio_ll_set_level(&GPIO, PIN_IMU_CS, 0);
  dev->ms_dlen.ms_data_bitlen = n * 8 - 1;
  for (int i = 0; i < L; i++) dev->data_buf[i] = w[i];
  dev->cmd.update = 1;
  uint32_t guard = 0;
  while (dev->cmd.update) if (++guard > 4000) { gpio_ll_set_level(&GPIO, PIN_IMU_CS, 1); spiTimeouts = spiTimeouts + 1; return false; }
  dev->cmd.usr = 1;
  guard = 0;
  while (dev->cmd.usr) if (++guard > 4000) { gpio_ll_set_level(&GPIO, PIN_IMU_CS, 1); spiTimeouts = spiTimeouts + 1; return false; }
  for (int i = 0; i < L; i++) w[i] = dev->data_buf[i];
  gpio_ll_set_level(&GPIO, PIN_IMU_CS, 1);
  memcpy(buf, w, n);
  return true;
}
static uint8_t fastWho() { uint8_t b[2] = {(uint8_t)(0x72 | 0x80), 0}; xfer(b, 2); return b[1]; }

static void writeReg(uint8_t reg, uint8_t val) {
  spi.beginTransaction(SPI_CFG);
  digitalWrite(PIN_IMU_CS, LOW);
  spi.transfer(reg & 0x7F);
  spi.transfer(val);
  digitalWrite(PIN_IMU_CS, HIGH);
  spi.endTransaction();
  delayMicroseconds(10);
}

static void readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  spi.beginTransaction(SPI_CFG);
  digitalWrite(PIN_IMU_CS, LOW);
  spi.transfer(reg | 0x80);
  spi.transferBytes(nullptr, buf, n);
  digitalWrite(PIN_IMU_CS, HIGH);
  spi.endTransaction();
}

// Thanh ghi gián tiếp (theo trình điều khiển chính hãng TDK, inv_imu_transport.c): ghi liền 0x7C = địa chỉ cao,
// 0x7D = địa chỉ thấp, 0x7E = dữ liệu; đọc: ghi 2 byte địa chỉ rồi đọc 0x7E. Mỗi lần truy cập cách nhau >= 4 µs.
static void iregWrite(uint16_t a, uint8_t v) {
  spi.beginTransaction(SPI_CFG);
  digitalWrite(PIN_IMU_CS, LOW);
  spi.transfer(REG_IREG_ADDR_H & 0x7F); spi.transfer(a >> 8); spi.transfer(a & 0xFF); spi.transfer(v);
  digitalWrite(PIN_IMU_CS, HIGH);
  spi.endTransaction();
  delayMicroseconds(10);
}
static uint8_t iregRead(uint16_t a) {
  spi.beginTransaction(SPI_CFG);
  digitalWrite(PIN_IMU_CS, LOW);
  spi.transfer(REG_IREG_ADDR_H & 0x7F); spi.transfer(a >> 8); spi.transfer(a & 0xFF);
  digitalWrite(PIN_IMU_CS, HIGH);
  spi.endTransaction();
  delayMicroseconds(10);
  uint8_t v = 0; readRegs(REG_IREG_DATA, &v, 1);
  delayMicroseconds(10);
  return v;
}
int8_t lpfBoot[2] = {-1, -1}, lpfNow[2] = {-1, -1};
// Đặt 3 bit thấp (giữ các bit khác), đọc lại để xác nhận
static void setLpf(uint16_t a, uint8_t sel, int k) {
  uint8_t r = iregRead(a);
  lpfBoot[k] = r & 7;
  iregWrite(a, (r & ~7) | (sel & 7));
  lpfNow[k] = iregRead(a) & 7;
}

uint8_t whoAmI() {
  uint8_t v = 0;
  readRegs(REG_WHO_AM_I, &v, 1);
  return v;
}

FC_INLINE int16_t mk16(const uint8_t* p, bool le) {
  return le ? (int16_t)((p[1] << 8) | p[0]) : (int16_t)((p[0] << 8) | p[1]);
}

FC_HOT bool read(int16_t acc[3], int16_t gyr[3], int16_t& temp) {
  uint8_t r[15] = {(uint8_t)(REG_ACCEL_DATA_X1 | 0x80)};
  if (!xfer(r, 15)) return false;
  const uint8_t* b = r + 1;
  for (int i = 0; i < 3; i++) {
    acc[i] = mk16(&b[i * 2], littleEndian);
    gyr[i] = mk16(&b[6 + i * 2], littleEndian);
  }
  temp = mk16(&b[12], littleEndian);
  // Giá trị -32768 = dữ liệu chưa sẵn sàng
  return !(acc[0] == -32768 && acc[1] == -32768);
}

// Tự nhận thứ tự byte: chọn kiểu cho |a| gần 1 g nhất khi đứng yên.
static void detectEndian() {
  float errLE = 0, errBE = 0;
  for (int k = 0; k < 20; k++) {
    uint8_t b[6];
    readRegs(REG_ACCEL_DATA_X1, b, 6);
    float le2 = 0, be2 = 0;
    for (int i = 0; i < 3; i++) {
      float a = mk16(&b[i * 2], true) / ACC_LSB_PER_G;
      float c = mk16(&b[i * 2], false) / ACC_LSB_PER_G;
      le2 += a * a; be2 += c * c;
    }
    errLE += fabsf(sqrtf(le2) - 1.0f);
    errBE += fabsf(sqrtf(be2) - 1.0f);
    delay(2);
  }
  littleEndian = errLE <= errBE;
}

bool begin(uint32_t odrHz, uint8_t gLpf, uint8_t aLpf) {
  const uint8_t ODR = odrHz >= 3200 ? ODR_3200HZ : ODR_1600HZ;
  pinMode(PIN_IMU_CS, OUTPUT);
  digitalWrite(PIN_IMU_CS, HIGH);
  spi.begin(PIN_IMU_SCK, PIN_IMU_MISO, PIN_IMU_MOSI, PIN_IMU_CS);
  delay(10);

  // Đọc vài lần để IMU chuyển sang giao tiếp SPI
  whoAmI(); delay(1);
  if (whoAmI() != WHO_AM_I_VALUE) {
    delay(20);
    if (whoAmI() != WHO_AM_I_VALUE) return false;
  }

  writeReg(REG_MISC2, 0x02);        // soft reset
  delay(10);
  if (whoAmI() != WHO_AM_I_VALUE) return false;

  // Lọc chống chồng phổ trong chip (đặt khi cảm biến còn tắt). Không lọc thì nhiễu motor/cánh trên ODR/2 gập xuống
  // dải PID và không lọc lại được bằng phần mềm. 1..3 -> ODR/4, /8, /16 (mã 1..3 của chip).
  setLpf(IPREG_GYRO_LPF, gLpf > 3 ? 3 : gLpf, 0);
  setLpf(IPREG_ACCEL_LPF, aLpf > 3 ? 3 : aLpf, 1);
  writeReg(REG_ACCEL_CONFIG0, ACCEL_FS_32G | ODR);
  writeReg(REG_GYRO_CONFIG0,  GYRO_FS_2000 | ODR);
  writeReg(REG_PWR_MGMT0, 0x0F);    // gyro LN + accel LN
  delay(2);

  // INT1: active-high, pulse, push-pull ; bật nguồn ngắt data-ready
  writeReg(REG_INT1_CONFIG2, 0x01);
  writeReg(REG_INT1_CONFIG0, 0x04);

  delay(60);                        // gyro khởi động
  detectEndian();
  gImu.littleEndian = littleEndian;

  // Chuyển sang đường đọc nhanh: cấu hình bus một lần (chế độ 0, xung nhịp) rồi nhả mutex — các thanh ghi giữ nguyên.
  // Thử 20 MHz (ICM-45686 cho phép 24 MHz); kiểm tra 300 lần WHO_AM_I + 50 lần |a| ≈ 1 g, lỗi thì về 10 MHz.
  auto useHz = [](uint32_t hz) { spi.beginTransaction(SPISettings(hz, MSBFIRST, SPI_MODE0)); spi.endTransaction(); spiHz = hz; };
  auto verify = [&]() {
    for (int i = 0; i < 300; i++) if (fastWho() != WHO_AM_I_VALUE) return false;
    for (int i = 0; i < 50; i++) {
      int16_t a[3], g[3], t; read(a, g, t);
      float n = sqrtf((float)a[0] * a[0] + (float)a[1] * a[1] + (float)a[2] * a[2]) / ACC_LSB_PER_G;
      if (n < 0.7f || n > 1.3f) return false;           // máy đứng yên lúc khởi động
      delayMicroseconds(400);
    }
    return true;
  };
  useHz(IMU_SPI_FAST_HZ);
  if (!verify()) useHz(IMU_SPI_HZ);
  pinMode(PIN_IMU_INT1, INPUT);
  return true;
}

} // namespace Icm45686
