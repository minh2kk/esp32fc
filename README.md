# ESP32-S3 N16R8 Flight Controller + Web GCS

Firmware điều khiển bay quad X cho ESP32-S3 N16R8, kèm trạm mặt đất (GCS) chạy trên trình duyệt, được nhúng sẵn trong firmware. Kết nối WiFi của ESP32, mở trình duyệt là cấu hình được, không cần cài phần mềm.

## Phần cứng

| Thiết bị | Giao tiếp | Ghi chú |
|---|---|---|
| ICM45686 | SPI riêng (FSPI) 10 MHz, mode 0 | ODR 1,6 kHz, ±2000 dps, ±16 g, ngắt data-ready INT1 |
| BMP280 | I2C 0x76 hoặc 0x77, 400 kHz | Tự dò địa chỉ |
| La bàn QMC5883P / QMC5883L | I2C 0x2C / 0x0D, 400 kHz | Tự nhận loại chip; dải ±8 G, 100 Hz (QMC5883L có trên HGLRC M100-5883, Matek M10Q-5883…) |
| HGLRC M100 | UART2 115200 | NMEA; tự dò baud 115200 / 57600 / 38400 / 9600 / 230400 |
| Radiomaster Pocket + RP4TD | CRSF UART1 420000 | Nhận 16 kênh, gửi telemetry pin / tư thế / GPS / chế độ bay về tay điều khiển |
| ESC × 4 | GPIO 4–7 | DShot300 (mặc định), DShot600, PWM 400 Hz, OneShot125 |

### Sơ đồ chân (cố định)

| Chức năng | GPIO | Đấu nối |
|---|---:|---|
| ESC M1 | 4 | Front-left, CCW |
| ESC M2 | 5 | Front-right, CW |
| ESC M3 | 6 | Rear-right, CCW |
| ESC M4 | 7 | Rear-left, CW |
| ICM45686 CS | 10 | |
| ICM45686 MOSI / SCK / MISO | 11 / 12 / 13 | MOSI→SDI, MISO←SDO |
| ICM45686 INT1 | 14 | |
| I2C SDA / SCL | 8 / 9 | Cần trở kéo lên 3,3 V (module GPS-compass thường có sẵn) |
| GPS RX / TX | 15 / 16 | **GPIO15 ← TX của GPS**, **GPIO16 → RX của GPS** |
| CRSF TX / RX | 17 / 18 | **GPIO17 → RX của RP4TD**, **GPIO18 ← TX của RP4TD** |
| Battery ADC | 1 | Pin+ → 3,3 kΩ → GPIO1 → 1 kΩ → GND |

> **Lưu ý pin:** cầu chia 3,3 kΩ / 1 kΩ (hệ số 4,3) và ADC ESP32-S3 đọc tối đa khoảng 3,1 V nên chỉ đo được pin đến khoảng **13,3 V (3S)**. Pin 4S đầy (16,8 V) sẽ đưa 3,9 V vào GPIO1 và có thể làm hỏng chân. Với 4S–6S hãy dùng 10 kΩ / 1 kΩ và đặt `BATT_SCALE = 11`.

Các chân đều tránh được GPIO 35–37 (PSRAM octal của N16R8), 19/20 (USB) và chân strapping 0/3/45/46.

## Build và nạp

Cần [PlatformIO](https://platformio.org) (VS Code extension hoặc CLI).

```bash
pio run -t upload          # build + nạp qua USB
pio device monitor         # xem log 115200
```

Script `tools/embed_web.py` tự chạy trước mỗi lần build: ghép `web/index.html` + `web/style.css` + `web/js/*.js` (+ `web/bb_analyze.js` cho Web Worker) thành một trang, bỏ dòng chú thích, nén gzip thành `src/web_index_gz.h` (≈ 100 KB) và chèn bảng tham số từ `src/params.h` vào chế độ mô phỏng. Sửa web xong chỉ cần build lại.

Lần sau có thể nạp qua WiFi: trang **Hệ thống → Cập nhật firmware (OTA)**, chọn `.pio/build/esp32s3/firmware.bin`.

## Dùng Web GCS

1. Cấp nguồn, kết nối WiFi **ESP32S3-FC**, mật khẩu **flycontrol**.
2. Mở `http://192.168.4.1` (hoặc `http://esp32fc.local`). Trang tự kết nối WebSocket.
3. Muốn dùng WiFi nhà: **Hệ thống → WiFi → Station**, nhập SSID/mật khẩu, khởi động lại. Nếu không vào được mạng sau 10 s, FC tự quay về chế độ AP.

Xem giao diện trên máy tính (không cần ESP32): chạy `python tools/embed_web.py` rồi mở `build/gcs_preview.html` — trang chạy **chế độ mô phỏng**. (Không mở thẳng `web/index.html`: bảng tham số mô phỏng chỉ được chèn lúc ghép.)

| Trang | Chức năng |
|---|---|
| Bay | HUD (đường chân trời, la bàn, độ cao, tốc độ), bản đồ vết bay theo mét, ô số liệu, danh sách lý do chặn ARM, thanh ga 4 động cơ, nhật ký thông báo |
| Thiết lập | Trạng thái cảm biến + quét I2C, mô hình 3D kiểm tra hướng lắp, accel 6 mặt + level, la bàn (3 mặt phẳng điểm mẫu), 16 kênh RC + gán kênh + chế độ bay, test động cơ, giao thức ESC, hiệu chuẩn ESC, hiệu chuẩn điện áp pin |
| Tuning | PID rate, angle, rates + expo có đồ thị, bộ lọc (kèm notch động), **phổ gyro trực tiếp** với vạch notch động, AltHold, PosHold |
| Tham số | Toàn bộ 212 tham số: tìm kiếm, lọc nhóm, đánh dấu giá trị đã đổi, xuất / nạp file `.param`, khôi phục mặc định |
| Đồ thị | Đồ thị thời gian thực: tư thế, gyro, setpoint vs đo, accel, động cơ, độ cao, RC, PID |
| Blackbox | Tải log từ RAM/flash, mở/lưu file `.bbl`; đồ thị theo thời gian (gyro thô/lọc, setpoint, P/I/D/FF, motor, độ cao, notch…), phổ gyro thô vs sau lọc, phổ theo ga (heatmap), đáp ứng bước roll/pitch/yaw |
| Hệ thống | Thông tin chip, WiFi, OTA, khởi động lại, sơ đồ chân |

## Điều khiển

### Chế độ theo dải kênh (kiểu INAV)

Trang **Thiết lập → Chế độ**: 8 dòng, mỗi dòng = *chế độ + kênh + dải µs*. Kênh nằm trong dải thì chế độ đó bật; nhiều chế độ bật cùng lúc được.

| Chế độ | Tác dụng |
|---|---|
| ARM | Cho phép quay motor. Phải gạt về OFF ít nhất một lần sau khi bật nguồn; ga < 1050 µs, nghiêng < 25° |
| ANGLE | Tự cân bằng, cần điều khiển = góc nghiêng |
| HORIZON | Tự cân bằng khi cần ở giữa, gạt hết cần thì lật được. Ưu tiên hơn ANGLE |
| ALTHOLD | Giữ độ cao. Lồng với ANGLE/HORIZON; nếu không có chế độ tư thế nào thì tự ép ANGLE. Chỉ chạy sau khi đã cất cánh |
| AIRMODE | PID luôn tác động khi đã ARM, kể cả ga 0 (mặc định chỉ sau khi đã vượt 25% ga) |
| POSHOLD | Giữ vị trí GPS (kèm luôn ALTHOLD + ANGLE). Xem mục *Giữ vị trí GPS* |
| RTH | Bay về home và hạ cánh. Xem mục *RTH* |
| FAILSAFE | Giả lập mất tín hiệu: tự cân bằng, ga `FS_THR`, sau `FS_LAND_TIME` thì DISARM. Dùng để thử failsafe |
| AUTO CẤT/HẠ | Gạt lên khi đang trên đất = tự cất cánh lên `TKOF_ALT` rồi treo; gạt xuống khi đang bay = tự hạ cánh + DISARM. Xem mục *Tự cất / hạ cánh* |
| AUTOTUNE | Tự đo mô hình máy khi treo và tính PID mới. Xem mục *AutoTune PID* |

Không bật ANGLE/HORIZON = ACRO. Mặc định: CH5 cao = ARM; CH6 thấp = ANGLE; CH6 giữa = ANGLE + ALTHOLD; CH6 cao = ACRO.

### AltHold

- **Ước lượng độ cao** (500 Hz, core 0): gia tốc đứng từ ICM45686 (đã quy về hệ đất bằng AHRS, lọc PT2 `ACC_LPF_HZ`) **tích phân 2 lần** cho độ cao/vận tốc mượt và nhanh; baro chỉ sửa chậm (`ALT_EST_W`, mặc định 0,5 rad/s) và đồng thời học bias accel, nên độ cao chỉ trôi chậm theo baro chứ không nhảy theo nhiễu áp.
  - **Bù trễ baro:** BMP280 có bộ lọc IIR trong chip (`BARO_IIR`, mặc định ×4 ≈ trễ 0,15 s; ×16 ≈ 0,6 s). Độ cao ước lượng được đưa qua đúng bộ lọc đó trước khi so với baro, nên trễ không gây dao động. Mô phỏng `test/sim_alt2.cpp`: cách cũ (so baro trễ ×16 + lọc thêm 4 Hz với độ cao hiện tại) có thể dao động chậm ±6 m; cách mới giữ 0,31 m RMS.
  - Sai lệch baro bất thường (luồng gió cánh, gió giật) bị cắt theo độ lệch chuẩn đo được khi bay (hiện ở Tuning → AltHold *Nhiễu baro khi bay*). Rung > 15 m/s² thì tự tin baro hơn.
  - **Vận tốc đứng GPS Doppler** (`ALT_GPS_VZ`, mặc định 1,5/s, bù trễ `GPS_DELAY_MS`) khi ≥ 8 vệ tinh và sai số vận tốc < 0,6 m/s: giảm nhấp nhô thêm ~40% (mô phỏng: 0,36 → 0,22 m).
- **Vòng gia tốc đứng** (`ALT_ACC_P`, mặc định 0,04): độ cao → vận tốc → gia tốc mong muốn → ga = ga treo × (1 + a/g) + P × (a mong muốn − a đo). Phản ứng ngay khi lực đẩy đổi (gió, pin sụt, ga treo lệch) trước khi kịp lệch độ cao. Mô phỏng ga treo học sai 15%: không có vòng gia tốc lệch 0,69 m RMS và vọt 3,3 m khi dừng leo; có thì 0,29 m và 0,5 m. Đặt 0 để quay về kiểu cũ. Đồ thị → *Gia tốc đứng* so đặt / đo.
- **Các chi tiết làm êm thêm** (mô phỏng `test/sim_alt3.cpp`, trung bình 12 lần, pin 3S sụt áp, cánh lực đẩy cong, gạt ga hết cỡ):
  - **Bù điện áp pin** `BATT_COMP` (mặc định bật): ga + PID nhân 3,9 V/cell ÷ điện áp (lọc 0,5 Hz) → lực đẩy và cảm giác PID như nhau từ đầu tới cuối pin. Giữ độ cao 0,39 → 0,30 m RMS.
  - **Làm mượt lệnh leo** `ALT_CLIMB_ACC` (2 m/s²) và **giới hạn tốc độ hạ** `ALT_DESC_MAX` (1,2 m/s, tránh luồng xoáy của chính cánh quạt): độ giật ga giảm ~½, hạ hết cần không còn vượt 1,5 m/s.
  - **Học ga treo cả khi đang AltHold**: phần I được chuyển dần sang `ALT_HOVER` → lần bật sau, failsafe, RTH bắt đầu đúng ga.
  - **Hiệu ứng mặt đất**: dưới 1 m lúc vừa cất cánh (4 s) hoặc đang hạ tự động, bỏ phần baro báo "thấp hơn" (gió cánh dội đất làm áp tăng) → không nảy khi cất/hạ.
  - **Accel bão hòa do rung** (> 0,3% mẫu chạm ±16 g): 2 s tin baro gấp 3, vòng gia tốc giảm còn 30%, báo lên web.
  - `MOT_THST_EXPO` (mặc định 0): tính AltHold và bù nghiêng theo đường cong lực đẩy thật. Có vòng gia tốc thì hầu như không cần (mô phỏng không khác biệt), để dành cho ai tắt vòng gia tốc.
  - Tất cả cộng lại: giữ 0,39 → 0,29 m RMS, nhấp nhô 0,26 → 0,21 m, giật ga 12 → 3,5/s, tốc độ hạ tối đa 2,4 → 1,5 m/s.
- Bật AltHold không giật: giữ độ cao lúc bật, **vị trí cần ga lúc bật thành điểm giữa** (±`ALT_DEADBAND`), đẩy lên/kéo xuống = leo/xuống tới `ALT_CLIMB_MAX`.
- Tắt AltHold: ga chuyển dần về ga tay trong 0,8 s.
- Tự học ga treo khi bay ANGLE/HORIZON ổn định, lưu vào `ALT_HOVER` khi DISARM (`ALT_HOVER_LRN`).
- Bù ga khi nghiêng (`THR_TILT_COMP`) ở ANGLE/HORIZON/ALTHOLD: bay ngang không tụt độ cao.
- Cách bay: cất cánh bằng ga tay, treo 1,5–2 m, gạt sang ALTHOLD. Dán mút xốp che BMP280.
- **Chống trôi baro bằng độ cao GPS** khi bay: độ cao baro được cộng phần bù bám chậm theo (độ cao GPS − baro) với hằng số thời gian `ALT_GPS_TAU` (30 s; 0 = tắt), chỉ khi đã ARM, đủ `NAV_MIN_SATS` vệ tinh và sai số độ cao GPS ≤ `ALT_GPS_VACC`. Ngắn hạn vẫn theo baro (nhạy, mượt), dài hạn không trôi theo nhiệt/thời tiết. Mô phỏng 15 phút baro trôi 1,2 m/phút: không bù sai tới 18 m, có bù sai ~1,3 m RMS (≤ 3 m). Xem ở Tuning → AltHold (*Bù trôi baro theo GPS*) và Đồ thị → Độ cao.
- **Mốc 0 m đặt lại mỗi lần ARM** (độ cao tính từ điểm cất cánh). `ALT_MAX` (mặc định 50 m) chặn mục tiêu độ cao trong AltHold/failsafe.
- **Chống rung:** accel được lọc PT2 (`ACC_LPF_HZ`, 20 Hz) trên core 1 trước khi vào AHRS và ước lượng độ cao; FC đo rung RMS 3 trục (m/s²) và số mẫu accel bão hòa. Rung > 15 m/s² thì tự tăng độ tin baro. Mức rung hiện ở trang Cảm biến, Tuning → AltHold và Đồ thị → Rung: < 7 tốt, 7–15 được, 15–30 AltHold kém, > 30 cần sửa cơ khí (cánh, motor, giảm chấn FC).
- **Failsafe:** mất CRSF quá `FS_TIMEOUT` khi đang bay (hoặc gạt công tắc FAILSAFE) → giữ thăng bằng và **hạ có kiểm soát `FS_DESCENT` m/s bằng bộ giữ độ cao** (cần baro); chạm đất thì tự DISARM, quá `FS_DESC_MAXT` giây thì DISARM. Không có baro hoặc `FS_DESCENT = 0` → dùng ga cố định `FS_THR` trong `FS_LAND_TIME` giây. Chưa cất cánh thì DISARM ngay.
- **Phát hiện chạm đất:** đang yêu cầu hạ mà máy không hạ được nữa (vận tốc đứng ≈ 0, không xoay, ga đã giảm) liên tục 1 s → chạm đất. `LAND_DISARM`: 0 tắt, 1 tự DISARM khi đang AltHold/failsafe hạ (mặc định), 2 cả khi ga tay ở đáy 2 s. Sau khi tự DISARM phải gạt ARM về OFF rồi bật lại.
- Telemetry trên Pocket: điện áp pin, tư thế, GPS, chế độ (`ANGL`, `HOR`, `ACRO`, `ALTH`, `POSH`, `RTH`, `!FS!`; dấu `*` = đang disarm).

`test/sim_land.cpp` mô phỏng failsafe hạ từ 10 m, chạm đất và rung mạnh có/không lọc accel. `test/sim_alt.cpp` mô phỏng trục đứng (baro nhiễu + trôi, bias accel, motor trễ): `g++ -O2 -std=c++17 -Isrc test/sim_alt.cpp -o simalt && ./simalt`

## Kiến trúc firmware

```
core 1  rate (ưu tiên cao nhất, chỉ có task này)
        INT1 DRDY 3,2 kHz → đọc IMU → căn trục/bù bias → notch tĩnh → notch động (≤ 3/trục) → lọc gyro (PT1/PT2/biquad)
        → rate PID: P, I (relax, anti-gravity, anti-windup), D max/D min (lọc 2 tầng), FF, TPA
        → mixer quad X (airmode) → ESC → ghi blackbox (nén delta, PSRAM)
core 1  dynfft (ưu tiên thấp, chạy trong thời gian rảnh): FFT 128 điểm gyro ~1,6 kHz → đỉnh rung → tần số notch động
        watchdog: core 0 im lặng > 100 ms khi bay → rate 0 + ga FS_THR → tắt sau FS_LAND_TIME
core 0  attitude 500 Hz (ưu tiên trên mọi task khác)
        gyro/accel trung bình từ core 1 → Mahony AHRS (+ la bàn) → độ cao baro/accel
        → RC, chế độ bay, arming, failsafe → angle PID (P, I, FF) / Horizon / AltHold → setpoint rate
core 0  system (ưu tiên thấp)  CRSF + telemetry, GPS, BMP280, QMC5883P, pin, WiFi/Web/OTA
core 0  bbsave (ưu tiên thấp nhất) lưu blackbox RAM → flash sau khi DISARM
```

Hai core trao đổi qua 2 cấu trúc dữ liệu bảo vệ bằng spinlock (sao chép < 1 µs). Core 1 không in Serial và không chờ gì ngoài ngắt IMU.

### Bộ PID

| Thành phần | Tham số | Tác dụng |
|---|---|---|
| P, I, D | `RATE_*_P/I/D` | PID tốc độ góc từng trục, D tính trên giá trị đo |
| D min | `RATE_*_DMIN`, `D_MIN_FULL` | D thấp khi bay êm (bớt nóng motor), tăng lên D max khi đánh lái mạnh hoặc propwash |
| Feedforward | `RATE_*_F`, `FF_LPF_HZ` | Phản ứng theo tốc độ di chuyển cần, không đợi sai số |
| I-term relax | `ITERM_RELAX`, `ITERM_RLX_HZ/THR` | Ngừng tích I khi setpoint đổi nhanh → không nảy sau flip/roll |
| Anti-gravity | `ANTI_GRAV` | Tăng I khi ga đổi nhanh → mũi không chúc khi nhấp ga |
| TPA | `TPA_RATE`, `TPA_BP`, `TPA_MODE` | Giảm D (hoặc P+D) khi ga cao → bớt rung |
| Anti-windup | tự động | Từng trục: trục nào bị mixer cắt thì I trục đó không tích thêm theo hướng đẩy ra biên (yaw bão hòa không khóa I của roll/pitch) |
| Mixer ưu tiên | `MIX_YAW_MIN`, `THR_LIN_PID` | Bão hòa: roll/pitch được giữ trước, yaw dùng phần dư (tối thiểu `MIX_YAW_MIN` lệnh yaw), ga tổng tự dịch (airmode); biên tính trong miền lực đẩy, không kẹp ẩn |
| Angle | `ANG_P/I/FF`, `ANG_MAX`, `ANG_RATE_MAX` | Vòng góc: P kéo về góc mục tiêu, I bù lệch trọng tâm, FF theo cần |
| Horizon | `HZN_TRANS` | Tự cân bằng mạnh khi cần ở giữa, nhạt dần, tắt hẳn khi cần lệch quá `HZN_TRANS` (cho phép lật) |
| Bộ lọc | `GYRO_LPF_*`, `GYRO_NOTCH_*`, `DTERM_LPF*`, `RC_SMOOTH_HZ` | Đồ thị đáp ứng và độ trễ hiện trực tiếp ở trang Tuning |
| Notch động | `DYN_NOTCH_CNT/Q/MIN/MAX` | FFT gyro tìm tối đa 3 đỉnh rung trong dải MIN–MAX, notch bám theo (kiểu Betaflight) |

`test/sim_pid.cpp` mô phỏng một trục quad (động cơ trễ 20 ms, rung cánh 260 Hz) để kiểm tra PID trên PC:
`g++ -O2 -std=c++17 -Isrc test/sim_pid.cpp -o sim && ./sim`

| File | Nội dung |
|---|---|
| `src/config.h` | Sơ đồ chân, hằng số |
| `src/params.h/.cpp` | Bảng tham số (X-macro), lưu NVS |
| `src/imu_icm45686.cpp` | Driver ICM45686 |
| `src/i2c_sensors.cpp` | BMP280, QMC5883P, đo pin, quét I2C |
| `src/crsf.cpp`, `src/gps.cpp` | CRSF/ELRS, GPS NMEA |
| `src/motors.cpp` | PWM / OneShot125 (LEDC), DShot300/600 (RMT) |
| `src/flight_int.h` | Nội bộ lõi bay: dữ liệu dùng chung giữa các module + khai báo hàm |
| `src/flight.cpp` | Định nghĩa dữ liệu dùng chung 2 core, khởi động task (`begin`), `service`, `modeName` |
| `src/rate_loop.cpp` | **Core 1**: ngắt DRDY, vòng rate (IRAM): lọc gyro, rate PID, mixer, ESC, blackbox, chẩn đoán; task FFT notch động |
| `src/att_loop.cpp` | **Core 0**: AHRS Mahony, vòng attitude 500 Hz: RC, chế độ, arming, an toàn, độ cao, điều hướng, tự cất/hạ |
| `src/calibration.cpp` | Hiệu chuẩn gyro/accel/la bàn/compassmot, baro, ESC cal, thử motor, flow cal |
| `src/autotune_ctl.cpp` | AutoTune: điều phối theo công tắc, task nhận dạng/thiết kế, áp dụng/lưu, báo cáo |
| `src/dynnotch.h` | Bộ phân tích FFT + chọn tần số notch động |
| `src/blackbox.h/.cpp` | Ghi log PSRAM, lưu flash, tải về |
| `src/navctl.h` | Ước lượng vị trí, PosHold, RTH |
| `src/rangeflow.h` | Độ cao laser, bù xoay + hiệu chuẩn optical flow |
| `src/autofly.h` | Tự cất / hạ cánh |
| `src/autotune.h` | AutoTune: kích thích, nhận dạng mô hình, thiết kế PID |
| `src/mtf.cpp`, `src/mtf_proto.h` | Driver MTF-01P (MicoLink / MSP / MAVLink) |
| `src/led.h/.cpp` | Dải LED WS2812B qua SPI3 + DMA: màu tự đặt, hiệu ứng, trạng thái bay, cảnh báo |
| `src/webgcs.cpp` | WiFi, WebSocket, OTA |
| `src/telemetry_fields.h` | Bảng trường telemetry nhị phân (một dòng mỗi trường) |
| `src/cpuprof.h/.cpp` | Đo tải CPU: task FreeRTOS theo core, chặng vòng attitude, chặng task hệ thống |
| `test/sitl/` | SITL: chạy chính code bay trên PC với mô hình quad, gió, cảm biến nhiễu (`bash test/sitl/run.sh`) |
| `web/index.html` | Khung HTML các trang GCS |
| `web/style.css` | Giao diện (theme sáng/tối, bố cục điện thoại) |
| `web/js/core.js` | Tiện ích DOM, theme, điều hướng, kết nối WebSocket, nhận gói |
| `web/js/params.js`, `setup.js` | Trang tham số, lệnh cài đặt / hiệu chuẩn, chế độ, motor, nhiệm vụ, OTA |
| `web/js/draw.js`, `dom.js` | Vẽ canvas (HUD, đồ thị), cập nhật DOM ~10 Hz |
| `web/js/blackbox.js` | Blackbox: giải mã, FFT, đồ thị, phổ, đáp ứng bước, tải log |
| `web/js/led.js` | Trang Thiết lập → Đèn LED |
| `web/js/demo.js`, `boot.js` | Chế độ mô phỏng, khởi động |
| `web/bb_analyze.js` | Bộ phân tích blackbox tự động (chạy trong Web Worker) |

### Giữ vị trí GPS (POSHOLD)

**Điều kiện bật** (trang Bay → khung *Giữ vị trí GPS*): GPS fix 3D, ≥ `NAV_MIN_SATS` vệ tinh, sai số ≤ `NAV_MAX_HACC` m; la bàn đạt (không ngược chiều gyro); baro đạt; ước lượng vị trí hợp lệ; tất cả liên tục ≥ 2 s; máy đã cất cánh và AltHold đang chạy. Thiếu điều kiện nào thì công tắc POSHOLD chỉ cho ANGLE + ALTHOLD và báo lý do.

**Cách hoạt động**
- Ước lượng vị trí/vận tốc ngang 500 Hz: accel quy về hệ bắc thật/đông (dùng AHRS + la bàn + `MAG_DECL`) kết hợp UBX NAV-PVT 10 Hz (vị trí + vận tốc Doppler), bù trễ GPS `GPS_DELAY_MS` bằng bộ đệm lịch sử, tự học bias accel, loại mẫu nhảy > `NAV_GLITCH_M`. GPS được cấu hình chế độ động *airborne <4g*.
- Điều khiển: vị trí → vận tốc (`NAV_POS_P`, giới hạn để dừng kịp: v ≤ √(2·a·d)) → gia tốc (`NAV_VEL_P/I`, I bù gió tới `NAV_VEL_IMAX`) → góc nghiêng (≤ `NAV_MAX_BANK`, không vượt `ANG_MAX`) đưa vào vòng ANGLE. Setpoint vận tốc giới hạn gia tốc `NAV_ACCEL` nên vào/ra mượt.
- Góc nghiêng ra được lọc `NAV_OUT_HZ` (3 Hz): GPS 10 Hz sửa vận tốc ước lượng theo từng bước, không lọc thì góc nghiêng giật theo nhịp đó -> nhìn thấy máy rung / lắc lẹt xẹt khi bật giữ vị trí (SITL: 0,8° -> 0,3° ở dải 3–20 Hz, giữ vị trí còn chặt hơn chút). Bộ phân tích blackbox báo "Giữ vị trí làm góc nghiêng giật" và đề xuất hạ `NAV_OUT_HZ`.
- Gạt cần roll/pitch = bay theo hướng mũi với tốc độ tới `NAV_MAX_SPEED`; thả cần = phanh tới điểm dừng dự kiến rồi giữ ở đó. Yaw tự do. Ga = lên/xuống như AltHold.
- Mất GPS/la bàn/ước lượng khi đang giữ → tự chuyển ANGLE + ALTHOLD, báo đỏ; phi công bay tay.
- Failsafe khi có điều kiện giữ vị trí: vừa giữ vị trí vừa hạ `FS_DESCENT` m/s.
- Home lưu lúc ARM (nếu GPS đạt); web hiện khoảng cách/hướng về home, mục tiêu trên bản đồ, đồ thị *Vị trí ngang* / *Vận tốc ngang*.

**Mô phỏng** `test/sim_pos.cpp` (gió giật 5,4 m/s, GPS 10 Hz trễ 100 ms, accel lệch, mũi 0°/120°/250°): GPS lý tưởng → giữ 0,09 m RMS, gió lệch 0,34 m, thả cần sau 4 s bay 5 m/s dừng trong 1,7 s vượt 0,5 m, GPS nhảy 30 m bị loại (lệch 0,07 m), sai hướng < 1°. Với GPS trôi thực tế (~±1 m) sai số giữ ~0,5 m — giới hạn bởi GPS. Ổn định cả khi vòng góc chậm gấp 2,5 lần và GPS trễ thật 180 ms.

**Lần đầu dùng:** bay ANGLE + ALTHOLD ổn định ở 3–5 m, chỗ trống, xa nhà/cây (GPS tốt hơn), la bàn đã calib và kiểm tra chiều; xem khung *Giữ vị trí GPS* báo *Sẵn sàng*; gạt POSHOLD, tay sẵn ở công tắc. Nếu máy bay vòng tròn ngày càng rộng (*toilet bowl*) → la bàn lệch: gạt về ANGLE, calib lại la bàn / kiểm tra `MAG_DECL`, dời la bàn xa nguồn nhiễu.

### Notch động (dynamic notch)

- Gyro (đã bù bias, chưa lọc) được giảm mẫu còn ~1,6 kHz và đưa vào FFT 128 điểm (cửa sổ Hann, ~80 ms) trên một task ưu tiên thấp của core 1; mỗi trục phân tích lại mỗi ~3 ms.
- Tìm tối đa `DYN_NOTCH_CNT` đỉnh trong dải `DYN_NOTCH_MIN`–`DYN_NOTCH_MAX` (cao hơn nền nhiễu trung vị +7,8 dB, đỉnh phụ không yếu hơn đỉnh chính quá 17 dB), nội suy Gauss cho sai số ~1–2 Hz, gán đỉnh cho notch gần nhất để notch không nhảy qua lại, làm mượt 12 Hz.
- Notch biquad Q = `DYN_NOTCH_Q`, chỉ đổi hệ số (giữ trạng thái) nên không giật khi tần số trượt theo ga.
- Mô phỏng `test/sim_dyn.cpp` (rung motor 180 → 420 → 250 Hz có họa âm): sai số gyro sau lọc 7,35 dps (chỉ PT2 120 Hz) → **2,92 dps** (notch động + PT2), bám tần số sai trung bình 3 Hz.
- Trang Tuning → *Phổ gyro trực tiếp & notch động*: phổ gyro thô từ FC (5 Hz) + vạch tần số notch đang dùng; đồ thị *Đáp ứng bộ lọc* cũng tính cả notch động.

### Blackbox

- Khi ARM, core 1 ghi mỗi `BB_RATE` vòng (mặc định 2 → 1,6 kHz) một khung 44 trường: thời gian, gyro thô + lọc, setpoint, P/I/D/FF, 4 motor, ga, accel, tư thế, độ cao/vận tốc đứng/mục tiêu, tần số notch động, pin, cờ chế độ (AltHold/PosHold/RTH/failsafe/bão hòa), vị trí N/E, thời gian vòng.
- Nén: khung khóa mỗi 32 khung + khung dự đoán (trước đó / tuyến tính) mã zigzag-varint, ~40–60 byte/khung. Bộ đệm vòng ~6,5 MB PSRAM giữ phần mới nhất (~1,5–2 phút ở 1,6 kHz, ~4 phút ở 800 Hz); nhiều lần ARM nối tiếp nhau thành nhiều phiên.
- DISARM xong (`BB_SAVE` = 1) tự lưu sang phân vùng flash 8 MB trong vài giây (trong lúc đó chặn ARM; gạt ARM thì dừng lưu). Giữ được khi rút pin, tải lại sau khi bật nguồn.
- Trang **Blackbox**: *Tải log RAM* / *Tải log flash* (`http://192.168.4.1/bb?src=ram|flash`), lưu file `.bbl`, mở lại file sau. Kéo trên dải ga để chọn đoạn. Phổ gyro thô vs sau lọc (hiệu quả bộ lọc), phổ theo ga (vệt chéo = motor, vệt đứng = cộng hưởng khung), đáp ứng bước bằng giải chập Wiener (đỉnh > 1,15 vọt lố → giảm P/tăng D; < 0,95 chậm → tăng P/FF).
- Bộ mã hóa C++ và bộ giải mã JS được kiểm tra khớp 100% kể cả khi bộ đệm vòng đã ghi đè và bộ đếm micro giây tràn.

**Sửa ngày 18/10/2026 — log bị ghi đè, thiếu tham số:**
- **Flash giữ nhiều chuyến:** trước đây flash chỉ có 1 ô, mỗi lần DISARM xóa sạch rồi chép lại RAM, nên sau khi tắt nguồn chuyến mới xóa mất chuyến cũ. Bây giờ phân vùng ~8 MB là vòng các khối 64 KB; mỗi lần DISARM chỉ lưu **phần mới** thành một bản ghi riêng (lưu nhanh hơn), chuyến cũ nhất chỉ bị xóa khi hết chỗ. Header bản ghi ghi sau cùng: mất điện giữa chừng chỉ mất bản đang ghi. Log cũ (định dạng trước) vẫn đọc được. *Tải log flash* tải về **mọi chuyến** (cũ → mới), mỗi lần ARM là một phiên; trang Web hiện số chuyến và phần RAM chưa lưu.
- **Luôn có tham số:** phiên dài hơn bộ đệm RAM mất khung đầu chứa bảng tham số → trang Blackbox không tính được gợi ý. FC giữ tham số của 16 phiên gần nhất và tự chèn lại khung đầu phiên khi tải về / lưu flash.
- **Nén tốt hơn (khung 'Q'):** bitmap trường có thay đổi + chỉ ghi các trường đó. Trên log thật 14/10: 61 → 44 byte/khung → RAM 6,5 MB giữ ~90 s ở 1,6 kHz (trước ~65 s), flash ~8 MB giữ ~2 phút bay. Vẫn chạy trong IRAM.
- **Chọn phiên để phân tích:** nhãn phiên ghi rõ *không bay* (chỉ ARM trên đất) / *thiếu tham số*; mặc định mở phiên mới nhất có ≥ 4 s đang bay.
- Kiểm tra trên PC: `test/bb_codec_test.cpp` (flash NOR giả, RAM 400 KB, flash 1 MB) + `test/bb_codec_check.js` (giải mã bằng chính bbParse của web): chuyến dài hơn RAM, khởi động lại, hết chỗ quay vòng, nhiều lần ARM rồi lưu tay, log định dạng cũ — mọi phiên đều có tham số và khớp 100 % giá trị.

**Phân tích tự động** (khung *Phân tích tự động* đầu trang Blackbox): mở log hay chọn phiên / đoạn là tự chạy, chỉ tính phần **đang bay** (cờ airborne, bỏ lúc cất/hạ cánh). Chạy trong **Web Worker** (`web/bb_analyze.js`, nhúng vào trang lúc build) nên giao diện không khựng; FFT dùng bảng twiddle/cửa sổ lưu sẵn. FC không làm gì thêm — không tốn thời gian core. Log 58 s ≈ 0,35 s, đổi đoạn ≈ 30–90 ms.
- **Tự dao động**: đỉnh nhọn 30–150 Hz trên sai lệch bám (setpoint − gyro) → giảm D, P ~10–15 %. Được xét trước tiên: đỉnh rung do PID tự dao động không bị nhầm là cộng hưởng khung (không gợi ý notch ở đó), và đáp ứng bước được đánh dấu "chưa đo được".
- **Rung & lọc**: đỉnh phổ gyro thô, độ suy giảm sau lọc; đỉnh cố định theo ga = khung, chạy theo ga = motor → notch tĩnh / notch động / lọc gyro; phổ D-term → `DTERM_LPF_HZ` hoặc D; rung accel RMS và số lần accel chạm ±16 g.
- **Đáp ứng bước** (giải chập Wiener, cần ≥ 3 cú gạt cần > 20 °/s): vọt lố, lắc, chậm, lệch ổn định; kết quả ngoài khoảng hợp lý bị loại thay vì đưa gợi ý sai.
- **Mixer**: % thời gian bão hòa, I-term bão hòa. **Động cơ** khi treo: lệch trước/sau, trái/phải, cặp yaw, một motor yếu; ga treo → `ALT_HOVER`.
- **Pin**: thấp nhất V/cell, độ sụt khi tăng 50 % ga (nội trở). **CPU**: thời gian vòng rate so với ngân sách. **Độ cao**: sai số AltHold RMS.
- Bảng **gợi ý tham số** (giá trị trong log → đề xuất, lý do, cảnh báo nếu FC hiện đang khác): tích chọn rồi *Đưa vào danh sách chờ ghi*, xem lại và bấm Ghi. Phiên bị ghi đè đầu (không có bảng tham số) chỉ có chẩn đoán. Mỗi lần chỉ đổi bước nhỏ, bay lại, phân tích lại.
- Kiểm tra trên máy tính: `node test/bb_analyze_check.js <file.bbl>`.

**Thiết kế PID từ log (20/10/2026)** — trang Blackbox chạy **cùng thuật toán AutoTune** (`src/autotune.h`, đã chuyển sang JS và đối chiếu: sai khác ≤ 0,2 % với bản C++) trên dữ liệu bay thường:
- Nhận dạng mô hình từng trục ω' = A·m(t − d) − c·ω (m = lệnh PID qua motor bậc 1 τ) từ toàn bộ đoạn đang bay không bão hòa; lọc 20 Hz cả lệnh lẫn gyro (bỏ rung cơ khí khỏi hồi quy), trễ tìm tới 25 ms (ESC PWM). Chỉ dùng khi khớp r² ≥ 0,75.
- Thiết kế P/I/D/D min/FF theo giới hạn Ms / Mt (độ gắt `AT_AGGR`), đúng bộ lọc D-term và TPA lúc treo; **D bị chặn theo nhiễu D-term đo được** (rung càng lớn D càng thấp); I/P bất thường (> 3) được đặt lại 1,65; τ chưa tách được khỏi trễ thì giữ D. Mỗi lần tăng tối đa ×2,5 như AutoTune; báo cả "đích cuối".
- Báo trạng thái hiện tại và sau đề xuất: tần số cắt, dự trữ pha, Ms — ví dụ log 19/10: hiện tại cắt 1,3 Hz, pha 20°, Ms 2,9 (lắc chậm) → đề xuất cắt 1,9 Hz, pha 65°, Ms 1,25.
- Kiểm chứng `test/bb_model_check.js`: bay vòng kín mô phỏng (phi công gạt cần, gió, rung 72 Hz, lọc gyro như FC) cho 5 kiểu máy — A đo được trong ±5 %, P thiết kế từ log trong ±10 % so với thiết kế từ mô hình thật.
- Sửa lỗi đọc quá cuối mảng 1 mẫu trong `ATune::identify` (firmware) — cửa sổ cuối.

**Sửa chẩn đoán "tự dao động" (20/10/2026)** — blackbox 14/10 và 19/10: đỉnh ~70 Hz giữ nguyên khi P giảm 20 → 5 và D 35 → 9, nhưng bộ phân tích cũ vẫn kết luận "PID tự dao động → giảm P, D", khiến vòng rate yếu dần (cắt ~1,5 Hz) và máy lắc chậm 1–3 Hz, nặng nhất khi treo sát đất. Bây giờ:
- Đo **độ nhạy trục A** (°/s² trên một đơn vị lệnh PID) từ các cú gạt cần (phổ chéo lệnh PID → gyro ở 3–8 Hz, cần độ kết hợp ≥ 0,5) và **độ lợi bộ điều khiển |C(f)|** tại đỉnh; cận trên độ lợi vòng |L| = |C|·A/2πf. Chỉ khi |L| ≥ 0,7 mới là tự dao động (đề xuất giảm D/P); nhỏ hơn là **rung cơ khí** (motor / cánh / khung) — không đề xuất giảm P. Log thật: |L| ≤ 0,1–0,45 ở mọi phiên. Mô phỏng vòng kín (`test/bb_mode_check.js`): rung 72 Hz → |L| 0,48 "rung cơ khí"; D quá cao → |L| 1,78 "tự dao động"; A đo được 29 500–30 600 so với thật 30 000.
- **Vòng rate quá yếu**: tần số cắt fc ≈ P/20000 · A / 2π; fc < 4 Hz → đề xuất P để cắt ~6 Hz (mỗi lần tối đa ×2,5, ×1,5 nếu mixer bão hòa nhiều). **I lấn át P**: điểm không PI (I/P rad/s) > 0,3·fc → lắc chậm.
- Không dời notch tĩnh đang chặn đỉnh mạnh nhất (trước đây gợi ý đổi qua lại 147 → 103 → 69 → 106 → 225 Hz mỗi lần).

**Tải log không làm rớt kết nối** (19/10/2026): trước đây mỗi gói TCP đọc flash bằng `esp_partition_read` (khóa cache của cả hai core hàng nghìn lần cho 8 MB) trong khi telemetry WebSocket vẫn chạy 20 Hz → hàng đợi WebSocket đầy, FC đóng client sau 6 s và trình duyệt tự nối lại sau 3 s. Bây giờ: ánh xạ (mmap) phân vùng flash một lần khi bắt đầu tải, đọc bằng memcpy qua cache; trong lúc tải FC chỉ gửi gói "còn sống" 2 Hz kèm % đã tải, không đóng client chậm; trình duyệt nới ngưỡng mất kết nối lên 20 s khi đang tải. Bỏ ánh xạ khi xong / bỏ dở 5 s / trước khi lưu hoặc xóa flash.

**Trễ 50 % đến từ đâu** (19/10/2026): trang Blackbox tách độ trễ đáp ứng bước thành phần bộ lọc gyro (tính từ tham số và tần số notch thực trong log), ESC (PWM 400 Hz ~2,5 ms, DShot ~0,1 ms), vòng lặp, và phần còn lại (motor + cánh + P). Đo riêng đáp ứng ở **ga thấp và ga cao**: chậm ở ga thấp → `MOT_THST_EXPO` (mặc định 0 nên `THR_LIN_PID` chưa có tác dụng); chậm ở ga cao → TPA giảm cả P / motor gần bão hòa. Bộ lọc chiếm > 25 % trễ mà gyro đã sạch → nâng `GYRO_LPF_HZ`, bớt notch động. Cảnh báo ESC chạy PWM.

**Chẩn đoán theo chế độ bay** (19/10/2026) — trang Blackbox tự xét riêng từng chế độ đã bay trong phiên và gợi ý đúng nhóm tham số của chế độ đó:
- **Vòng góc** (ANGLE và mọi chế độ tự cân bằng, trừ ACRO/HORIZON): lắc 1,5–15 Hz trên sai lệch góc → giảm `ANG_P`; hằng số thời gian bám góc mục tiêu > 130 ms → tăng `ANG_P` / `ANG_FF`; tự cân bằng chạm `ANG_RATE_MAX`; I vòng góc gần `ANG_I_MAX` hoặc máy phải tự bù > 2° khi treo → lệch trọng tâm / hiệu chuẩn mặt phẳng.
- **AltHold**: nhấp nhô 0,25–3 Hz (≥ 0,8 Hz → `VEL_P`, chậm hơn → `ALT_P`); vận tốc đứng bám chậm → `VEL_P`; trôi khi giữ → `VEL_I`; ga chạm idle khi hạ → `ALT_DESC_MAX`; ga tối đa; baro nhiễu do gió cánh → che xốp, `ALT_EST_W`; laser mất tín hiệu.
- **Giữ vị trí / RTH / mission**: bay xoáy vòng (sai số quay tròn đều một chiều → la bàn); dao động (< 0,3 Hz → `NAV_POS_P`, nhanh hơn → `NAV_VEL_P`); bị gió đẩy lệch → `NAV_VEL_I`; vận tốc ngang bám chậm → `NAV_VEL_P`; chạm góc nghiêng tối đa → `NAV_MAX_BANK`; GPS yếu (số vệ tinh, hAcc); mũi không bám hướng khi tự quay mũi.
- FC ghi thêm 15 trường (góc mục tiêu, I vòng góc, vận tốc đứng mong muốn, vận tốc / điểm giữ / vận tốc mong muốn ngang, cờ điều hướng, vệ tinh, hAcc, hướng mục tiêu). Nhờ khung 'Q', trường đứng yên không tốn byte: thêm ~3 byte/khung (~7 %). Vòng rate chỉ chép thêm 15 giá trị đã có sẵn, vẫn trong IRAM.
- Kiểm tra: `node test/bb_mode_check.js` — 16 log tổng hợp có lỗi cài sẵn (lắc vòng góc, bám chậm, lệch trọng tâm, nhấp nhô nhanh/chậm, baro nhiễu, cắt ga, xoáy vòng la bàn, gió, dao động vị trí, GPS yếu, chạm góc nghiêng...) đều được nhận đúng và gợi ý đúng tham số; trường hợp bay tốt không báo nhầm.
- **Accel trong log là trung bình giữa 2 khung log** (từ 27/10/2026): log 1 trên N mẫu không còn làm rung tần số cao hiện thành dao động chậm giả; bão hòa accel ghi bằng cờ riêng (262144) thay vì nhìn giá trị đỉnh.
- **Chẩn đoán cảm biến phụ** (log firmware từ 26/10/2026 — blackbox thêm từ trường thân máy `mag[0..2]` và vận tốc GPS gốc `gpsVn/gpsVe`, NF = 72; log cũ vẫn đọc được, chỉ thiếu phần này):
  - *Rung lọt vào ước lượng*: phần accel trên 4 Hz còn sót sau bộ lọc `ACC_LPF_HZ` (chuyển động thật của máy chậm hơn) → đề xuất tần số lọc thấp nhất cần để còn < 0,3 m/s², hoặc báo cần sửa cơ khí nếu rung quá thấp / dải rộng. Log cũ (không có lọc chống chồng phổ trong chip) chỉ báo thông tin, không đề xuất.
  - *Laser*: nhiễu đo (bỏ các lần đổi bậc khi bay qua vật) → `RF_W`.
  - *Optical flow*: so vận tốc flow với vận tốc tích phân từ gia tốc kế (cùng dải lọc 0,05–2 Hz, tương quan chéo) → trễ thật (`FLOW_DELAY_MS`), sai tỉ lệ (nhân ma trận `FLOW_M**`), nhiễu (`FLOW_VEL_W`), và kiểm tra bù xoay gyro (flow không được đi theo tốc độ quay ở 3–15 Hz).
  - *GPS*: cùng cách với vận tốc GPS gốc → trễ thật (đã trừ nửa chu kỳ cập nhật) → `GPS_DELAY_MS`.
  - *La bàn*: độ lớn từ trường phải không đổi; đổi theo ga / giữa lúc nằm đất và lúc bay → nhiễu motor (gợi ý compassmot); dao động khi xoay → hiệu chuẩn chưa tốt.
  - Đồ thị blackbox có thêm nhóm **La bàn** và **Vận tốc** (ước lượng so với GPS).
  - Kiểm tra: `node test/bb_sensor_check.js` — log tổng hợp đúng vật lý (tư thế + accel suy từ quỹ đạo bay): flow trễ 60 ms + tỉ lệ 80 %, flow nhiễu, flow chưa bù xoay, GPS trễ 180 ms, motor nhiễu la bàn, rung 45 Hz, laser nhiễu — đều nhận đúng và đề xuất đúng khoảng; trường hợp mọi thứ đúng không báo nhầm.

### RTH (Return To Home)

Kích hoạt bằng công tắc RTH (tab Chế độ) hoặc tự động khi mất sóng nếu `FS_ACTION` = 1 (mặc định 0 = hạ tại chỗ; bật sau khi đã thử RTH bằng công tắc). Cần có home (ARM khi GPS đạt) và điều kiện điều hướng như PosHold.

1. **Leo** với `RTH_CLIMB_SPD` lên tối thiểu `RTH_ALT` (đang cao hơn thì giữ), giữ vị trí trong lúc leo (`RTH_CLIMB_FIRST` = 0: vừa leo vừa bay). Gần home hơn `RTH_MIN_DIST` thì bỏ qua, hạ luôn.
2. **Bay về** với `RTH_SPEED`, giảm tốc kịp dừng trên home, mũi quay về home (`RTH_YAW`). Được vượt `ALT_MAX`.
3. **Chờ** `RTH_LOIT_T` giây trên home, rồi **hạ** `RTH_LAND_SPD` tới `RTH_SLOW_ALT`, chậm `RTH_LAND_SLOW` đoạn cuối, chạm đất tự DISARM. Trong failsafe RTH không bị giới hạn thời gian `FS_DESC_MAXT`.

**An toàn**
- Không RTH được (chưa có home, GPS/la bàn kém): failsafe → hạ tại chỗ như trước; công tắc → báo đỏ, vẫn bay tay.
- Mất GPS/la bàn giữa đường, hoặc **chống bay mất**: càng bay càng xa home hơn khoảng cách gần nhất đã đạt + `RTH_ABORT_M`, hoặc 20 s không tiến về được 2 m (bay vòng do la bàn lệch, gió quá mạnh) → hủy RTH, hạ cánh tại chỗ (tắt điều hướng tới lần ARM sau nếu nghi la bàn sai). Với RTH công tắc bị hủy: tự hạ nhưng vẫn lái ngang được, tắt công tắc để thoát.
- RC có lại trong lúc RTH do failsafe: RTH **vẫn tiếp tục** cho tới khi phi công gạt roll/pitch/yaw > 30% (như GPS Rescue của Betaflight) — tránh máy rơi nếu cần ga đang ở đáy.
- Tắt RTH khi đang bật POSHOLD: giữ tại chỗ, không bay tiếp về home.
- Trang Bay: khung *Điều hướng GPS* hiện trạng thái RTH, bản đồ vẽ đường về home; Pocket hiện `RTH`.

**Mô phỏng** `test/sim_rth.cpp`: mất sóng cách home 134 m, cao 5 m, gió 4 m/s → leo 20 m, bay về, hạ cách home **0,6 m** sau 73 s, nghiêng tối đa 25°. La bàn lệch 90° (bay vòng) và 180° (bay ngược) đều bị phát hiện, hủy RTH và hạ tại chỗ; lệch 30° vẫn về được.

### Baro BMP388 / BMP390

FC tự nhận chip ở 0x76/0x77, ưu tiên BMP388/390 (ID 0x50/0x60), vẫn chạy với BMP280. Với BMP3xx:
- Cấu hình kiểu drone của Bosch: áp suất ×8, nhiệt ×1, **50 Hz** (BMP280 chỉ ~26 Hz); kiểm tra cờ dữ liệu mới mỗi 5 ms nên trễ đọc ≤ 5 ms.
- Bộ lọc IIR trong chip theo `BARO_IIR` (mặc định ×4 ≈ 80 ms). Công thức IIR của chip (cũ·c + mới)/(c+1) trùng mô hình bộ ước lượng nên phần bù trễ vẫn đúng.
- Bù nhiệt/áp theo công thức dấu phẩy động của Bosch (đối chiếu với thư viện Adafruit BMP3xx).

### Laser ToF + optical flow (MicoAir MTF-01P)

**Đấu dây:** UART0 — TX của cảm biến → **GPIO40**, RX của cảm biến ← GPIO41, 5 V, GND. UART0 được nối qua ma trận GPIO sang 40/41 — cố ý **không** dùng chân mặc định 43/44 của UART0 (ROM bootloader in log và nghe lệnh nạp ở đó; cảm biến phát dữ liệu vào GPIO44 lúc khởi động có thể làm hỏng việc nạp qua UART). Log của ESP-IDF được chuyển sang USB để không bị gửi nhầm vào cảm biến. Lưu ý chữ "TX/RX" in trên bo mạch là 43/44 — **không** cắm MTF-01P vào đó. Lắp nhìn thẳng xuống, ống kính không bị che, càng gần tâm máy càng tốt.

**Driver** (`src/mtf.cpp`, `src/mtf_proto.h`):
- Đọc cả 3 giao thức module có thể phát: **MicoLink** (msg 0x51, flow cm/s @1 m), **MSPv2** (0x1F01 / 0x1F02), **MAVLink 1/2** (DISTANCE_SENSOR, OPTICAL_FLOW kể cả flow_rate). Tự nhận giao thức theo gói.
- Tự dò baud 115200 → 921600 → 460800 → 230400 → 57600 → 38400 (`MTF_BAUD` = 0); khi chưa có dữ liệu gửi loạt heartbeat MicoLink (`MTF_HB`) để module đang ở AUTO chuyển sang MicoLink.
- Đồng bộ lại khi gặp rác / gói hỏng. `test/test_mtf.cpp` với luồng byte thật (MAVLink do pymavlink sinh, `test/gen_mtf_stream.py`), có rác và 50 gói hỏng: khớp **170/170** sự kiện.

**Độ cao sát đất** (`src/rangeflow.h` RfEst): accel + laser 100 Hz (tin `RF_W` = 3 rad/s), quy về phương thẳng đứng theo góc nghiêng (bỏ khi nghiêng > `RF_TILT_MAX`).
- Mẫu lỗi đơn lẻ (mất phản xạ, bụi, cỏ) bị bỏ; lệch kéo dài cùng mức = **bậc địa hình** (bay qua bàn, thềm) → dời mục tiêu AltHold cùng lượng nên máy **giữ nguyên độ cao thật**.
- AltHold dùng laser khi thấp hơn `RF_HOLD_ALT` (4 m), cao hơn hoặc mất laser thì dùng baro; đổi nguồn dời mục tiêu đúng bằng chênh lệch hai nguồn → không giật. RTH hạ chậm theo độ cao laser; phát hiện chạm đất kiểm thêm laser.
- **Không nâng dần độ cao khi đánh lái sát đất** (31/10/2026). Lỗi cũ: nghiêng làm laser mất mẫu (sàn tối / bóng, tia xiên không về) quá 0,3 s là chuyển sang baro. Khi bay ngang baro báo thấp (luồng gió), máy được đẩy lên; laser có lại thì độ cao mới bị giữ làm mục tiêu. Mỗi lần đánh lái máy cao thêm một chút. Bây giờ:
  - mất laser dưới 1,5 s: vẫn giữ theo laser, tích phân accel lấp khoảng trống; mẫu đầu sau khoảng mất sửa sai số tích phân về đúng laser, không bị coi là bậc địa hình;
  - mất lâu hơn mới chuyển baro. Laser có lại trong 8 s thì mục tiêu trả về đúng độ cao so với đất trước lúc mất, cộng phần phi công đã gạt ga;
  - chỉ nhận bậc địa hình khi máy nghiêng dưới 15°.
  - SITL `rf_maneuver` (AltHold 1 m, đánh lái 30 s, nghiêng > 12° mất laser, baro sai 0,06 m/(m/s)²): trôi **+0,48 m → −0,01 m**, lệch lớn nhất 0,63 → 0,14 m. `rf_long_gap` (mỗi lần mất 2 s, qua baro): trôi −0,01 m, lệch 0,29 m.
- Mô phỏng `test/sim_rf.cpp`: nhấp nhô khi treo 0,21 → **0,09 m**, lệch 0,71 → **0,09 m**; bước nhảy ga khi đổi nguồn 0,004–0,009 (nhỏ hơn dao động ga bình thường 0,011).

**Optical flow** → vận tốc ngang → **giữ vị trí không cần GPS/la bàn** (trong nhà):
- Flow của module không tự bù xoay. FC lấy đúng đoạn gyro ứng với từng mẫu flow (lịch sử 2 ms, trễ `FLOW_DELAY_MS`) để bù: vx = d·(flowQ − q), vy = d·(p − flowP), d = khoảng cách laser theo trục camera; quay sang bắc/đông theo hướng mũi; đưa vào bộ ước lượng vị trí (chỉ vận tốc, bù trễ, loại mẫu lệch > 2,5 m/s).
- **Tự hiệu chuẩn** (Thiết lập → Laser & Flow): cầm máy lắc roll/pitch tại chỗ ~15 s; bình phương tối thiểu tìm ma trận 2×2 (hướng lắp 0/90/180/270°, lật gương, hệ số — đúng với mọi đơn vị flow) và độ trễ 0–50 ms. Mô phỏng 5 kiểu lắp “bí ẩn”: tìm đúng cả 5, sai ma trận < 1%, đúng độ trễ.
- Dùng khi đã hiệu chuẩn (đơn vị flow khớp `FLOW_CAL_UNIT`), chất lượng ≥ `FLOW_QMIN`, cao 0,08–`FLOW_MAX_ALT` m, nghiêng < 30°. Có GPS thì dùng cả hai.
- **Cờ trạng thái flow** (31/10/2026): flow chỉ được coi là hợp lệ khi cảm biến gửi cờ trạng thái = 1. Có cảm biến báo chất lượng 255 mà cờ vẫn 0; khi đó, nếu "Flow thô X / Y" vẫn đổi theo chuyển động, đặt `FLOW_IGN_ST` = 1 để chỉ xét chất lượng ≥ `FLOW_QMIN`. Tab Laser hiện cả cờ gốc của cảm biến (`fl.13`). Ở chế độ MAVLink, MTF-01P có thể chỉ gửi DISTANCE_SENSOR (≈ 1100 byte/s, flow 0 Hz): chuyển sang MicoLink trong MicoAssistant.
- Mô phỏng `test/sim_flow.cpp` (1,2 m, gió 1,7 m/s, xoay mũi, đánh lái): giữ **0,24 m RMS**, xa nhất 0,34 m; không bù xoay gyro thì lệch 4,5 m.

**Kiểm tra tín hiệu** (Thiết lập → Laser & Flow và trang Cảm biến): giao thức, baud, byte/s, gói/s, lỗi CRC, tần số laser/flow, cường độ, chất lượng, kèm dòng chẩn đoán tự động (sai dây, sai baud/giao thức, quá gần/xa, thiếu sáng, chưa hiệu chuẩn). Đồ thị laser vs baro, mũi tên vận tốc flow; Đồ thị → *Laser*, *Flow*; blackbox thêm 4 trường (laser, độ cao AltHold dùng, vận tốc flow).

**Lần đầu lắp:**
1. Cắm, mở Thiết lập → Laser & Flow: dòng chẩn đoán phải báo *hoạt động tốt*, laser ~100 Hz. Đưa tay lại gần/xa: khoảng cách đổi đúng.
2. Hiệu chuẩn flow (tháo cánh). Sau đó cầm máy đẩy tiến: mũi tên chỉ lên; sang phải: chỉ sang phải; chỉ xoay: mũi tên gần đứng yên.
3. Bay ANGLE + ALTHOLD thấp (~1 m): AltHold → *Nguồn độ cao* = Laser. Rồi thử POSHOLD trong phòng sáng, sàn có hoa văn.

### Đèn LED WS2812B (Thiết lập → Đèn LED)

**Đấu dây:** DATA → chân `LED_PIN` (mặc định **GPIO2**) qua điện trở 220–470 Ω; nguồn 5 V riêng (BEC, không lấy từ chân 5 V của ESP32 khi nhiều LED), GND chung, tụ 470–1000 µF ở đầu dải. Mức 3,3 V của ESP32 thường đủ cho WS2812B; dải dài hoặc chạy chập chờn thì thêm IC nâng mức (74AHCT125). Đặt `LED_COUNT` = số LED, rồi Ghi + Lưu. Đổi `LED_PIN` thì phải khởi động lại.

**Không tốn tài nguyên bay:**
- ESP32-S3 chỉ có 4 kênh RMT phát, cả 4 đã dành cho ESC (DShot / PWM đồng bộ), nên LED phát qua **SPI3 + DMA**: mỗi bit WS2812 = 3 bit SPI ở 2,5 MHz (0 → 100, 1 → 110), bảng mã sẵn 256 × 3 byte.
- Chạy trong task hệ thống ở core 0, tối đa 50 Hz. Mỗi khung chỉ tra bảng và chép vào bộ đệm DMA rồi trả quyền ngay; DMA tự phát (64 LED ≈ 2,6 ms, CPU không chờ). Khung giống khung trước thì không phát (màu tĩnh chỉ làm tươi 2 Hz). `LED_COUNT` = 0 thì không khởi tạo SPI, không tốn gì. Core 1 (vòng rate) không liên quan.
- Bảng gamma 2,2 × độ sáng chỉ tính lại khi đổi `LED_BRIGHT`. **Giới hạn dòng** `LED_MAX_MA` (ước ~20 mA mỗi kênh màu): vượt thì cả dải tự giảm sáng.
- Màu tự đặt (64 pixel) lưu NVS khi DISARM, 1 s sau lần đổi cuối; đang bay không ghi flash.

**Chế độ** `LED_MODE`: 0 tắt · 1 màu tự đặt + cảnh báo · 2 màu theo trạng thái bay · 3 chỉ màu tự đặt. Hiệu ứng `LED_FX` cho màu tự đặt: tĩnh, thở, chạy, cầu vồng (`LED_FX_SPD` lần/giây).
- Trạng thái bay: chưa ARM thì xanh lá thở (sẵn sàng) / hổ phách (bị chặn ARM). ARM: ANGLE xanh lá, HORIZON xanh ngọc, ALTHOLD xanh lam, POSHOLD tím, ACRO trắng, RTH hồng chớp, nhiệm vụ / orbit / follow tím chạy.
- Cảnh báo (chế độ 1 và 2), chớp đè lên cả dải: tìm máy trắng chớp đôi; mất sóng đỏ chớp nhanh; pin nguy hiểm đỏ chớp; hiệu chuẩn / thử motor xanh lam chớp; pin yếu cam chớp đôi.

**Web:** dải pixel bấm để chọn (Shift = chọn một đoạn), ô chọn màu, nút tô, mẫu màu (trước xanh / sau đỏ, trái đỏ / phải xanh, trắng, cầu vồng, tắt). FC áp dụng ngay khi tô.

Kiểm tra trên PC: `test/led_test.cpp` (SPI giả) giải mã ngược luồng bit thành màu và kiểm tra: mã 3 bit, reset > 280 µs, thứ tự GRB, gamma, độ sáng, giới hạn dòng, khung tĩnh chỉ phát 2 lần/giây, giảm `LED_COUNT` thì tắt LED thừa, màu trạng thái, cảnh báo, chỉ lưu flash khi DISARM.

### Tự cất / hạ cánh (công tắc AUTO CẤT/HẠ)

`src/autofly.h`. Dùng laser khi có (chính xác vài cm), không có thì baro.

- **Cất cánh** (ARM ở ANGLE, máy phẳng, gạt AUTO **lên**):
  - Ga tăng êm tới 85% ga treo trong `TKOF_SPOOL`, rồi tăng chậm cho tới khi máy **nhấc thật**: laser thấy cao thêm 4 cm và đang lên; không có laser thì vận tốc/độ cao/gia tốc rõ ràng, và chỉ xét khi ga ≥ 65% ga treo.
  - Không nhấc được trong 4 s (ga treo `ALT_HOVER` sai nhiều, pin yếu) thì hủy và DISARM.
  - Lúc nhấc, AltHold nhận quyền với đúng mức ga đang dùng (không giật). Mục tiêu leo theo biên dạng tăng tốc – `TKOF_SPD` – giảm tốc, dừng đúng `TKOF_ALT` so với mặt đất.
- **Treo:** giữ độ cao; giữ vị trí nếu có GPS + la bàn hoặc flow. Cần ga phải về **giữa** thì mới nhận lệnh leo/hạ (cần ga đang ở đáy không làm máy rơi). Roll/pitch/yaw lái bình thường.
- **Hạ cánh** (gạt AUTO **xuống**):
  - `LAND_SPD` → dưới `LAND_SLOW_ALT` chậm dần về `LAND_SLOW` → dưới `LAND_FIN_ALT` (laser) chỉ còn `LAND_FIN_SPD` = 0,2 m/s.
  - Chạm đất được xác nhận khi đang ra lệnh hạ mà không còn hạ, ga đã giảm và laser sát đất. Sau đó ga về không tải trong 0,4 s và DISARM.
  - Nếu lúc giảm ga thấy máy đang rơi (chưa chạm đất thật) thì quay lại hạ có kiểm soát.
  - Đẩy ga > 70% hoặc gạt AUTO lên lại = hủy hạ.
- **Ưu tiên:** failsafe / RTH luôn ưu tiên hơn AUTO. ARM khi công tắc AUTO đang bật thì không tự cất cánh (phải gạt xuống rồi lên).
- **Ước lượng độ cao khi đứng yên:** lúc chưa ARM (hoặc đang tăng ga chưa đủ nhấc), FC biết chắc vận tốc đứng = 0 nên học bias accel nhanh. Lúc cất cánh vận tốc và độ cao không bị trôi. Bias đã học cũng được giữ lại khi đặt lại mốc 0 m lúc ARM.

**Mô phỏng** `test/sim_takeoff.cpp` (vật lý có càng đáp đàn hồi, hiệu ứng mặt đất làm baro báo sai, nhiễu luồng gió, accel lệch bias):

```
Cất cánh lên 1.0 m, treo, gạt cần về giữa, rồi tự hạ (t = 20 s):
Trường hợp                      | nhấc  | đạt 95% | vọt lố | nhấp nhô | chạm đất | nảy    | tắt máy sau
Laser + baro, ga treo đúng         | 1.88s |  3.54s  |    6 cm |   4.0 cm | 0.22 m/s |  0.0 cm |  0.60s
Laser + baro, ALT_HOVER thấp 0,35  | 2.86s |  4.37s  |    8 cm |   3.6 cm | 0.20 m/s |  0.0 cm |  1.23s
Laser + baro, ALT_HOVER cao 0,55     | 1.27s |  3.15s  |   11 cm |   4.3 cm | 0.19 m/s |  0.0 cm |  0.56s
Chỉ baro (chưa lắp laser)       | 1.88s |  8.31s  |   43 cm |  16.7 cm | 0.58 m/s |  0.0 cm |  0.93s
Chỉ baro, ALT_HOVER thấp 0,35    | 2.81s |  8.40s  |   44 cm |  17.5 cm | 0.55 m/s |  0.0 cm |  1.06s
```

Với laser: lên 1 m vọt lố 6–11 cm, treo nhấp nhô 4 cm, chạm đất 0,2 m/s, không nảy, kể cả khi `ALT_HOVER` sai ±20%. Chỉ có baro thì dùng được nhưng kém chính xác (baro sát đất bị luồng gió cánh làm sai): vọt lố ~45 cm, chạm đất ~0,55 m/s.

### AutoTune PID (công tắc AUTOTUNE)

`src/autotune.h`. Khác cách dò thử–sai: FC **đo mô hình thật** của từng trục rồi **tính** PID.

1. **Kích thích:**
   - Khi treo ở ANGLE (nên bật ALTHOLD/POSHOLD), FC cộng một chuỗi xung vuông ngẫu nhiên (6–36 ms, đổi dấu liên tục) vào đầu ra PID của một trục.
   - Biên độ tự chỉnh để tốc độ quay ≈ `AT_RATE` RMS (đo trên tín hiệu đã lọc 30 Hz nên rung cánh không làm sai). Máy chỉ lắc ±2–4°.
   - Ghi 4 s ở 1,6 kHz: lệnh thật tới motor (có tính bù pin và co mixer khi bão hòa) và gyro.
2. **Nhận dạng:**
   - Mô hình: gia tốc góc = A·m(t−d) − c·ω + b, trong đó m là lệnh qua trễ motor bậc 1 τ.
   - Cả hai tín hiệu được lọc 70 Hz giống nhau để bỏ rung mà không đổi quan hệ giữa chúng.
   - Thử 24 giá trị τ × 25 độ trễ d, mỗi cặp giải bình phương tối thiểu trên các đoạn 5 ms, và chọn cặp sai số nhỏ nhất.
   - Độ khớp r² < 75% thì từ chối, đo lại một lần, vẫn sai thì giữ PID cũ.
3. **Thiết kế:**
   - Từ mô hình + đúng bộ lọc D-term đang dùng, tìm P lớn nhất (với D = r·τ·P, thử 15 tỉ lệ r) sao cho đỉnh độ nhạy Ms và đỉnh đáp ứng Mt dưới ngưỡng `AT_AGGR`, cả khi D đang ở D_min.
   - Mặc định Ms ≤ 1,65 và Mt ≤ 1,10: dự trữ pha ~50°, vọt lố nhỏ.
   - I giữ tỉ lệ I/P hiện tại, D_min giữ tỉ lệ D_min/D, FF = `AT_FF` × 1/A.
   - Mỗi lần chỉ cho **tăng tối đa ×2,5** (giảm thì không giới hạn); cần tăng thêm thì chạy lần nữa.
4. **Áp dụng:** xong 3 trục, máy chuyển ngay sang PID mới để bạn bay thử.
   - Giữ công tắc rồi hạ cánh + DISARM = **lưu**.
   - Gạt tắt = trả PID cũ. Kết quả vẫn xem được ở trang Tuning và có nút *Áp dụng & lưu* khi đã DISARM.

Phân tích chạy trong task riêng ưu tiên thấp ở core 0, dùng float (S3 không có FPU double). Vòng bay không bị ảnh hưởng. Gạt cần, nghiêng > 25°, failsafe, RTH… thì tạm dừng và đo lại trục đó.

**Mô phỏng** `test/sim_autotune.cpp`:
- 6 kiểu máy khác nhau (5" nhẹ → cánh 10" chậm, trục yaw), có rung cánh, nhiễu gyro, gió.
- Nhận dạng đúng A trong ±15% và τ trong vài ms.
- Đáp ứng bậc sau tune:
  - 5" chuẩn: vọt 0%, lên 43 ms.
  - 7": vọt 13% (mặc định ổn định sau 0,9 s, tune còn 0,3 s).
  - Yaw: lên 53 ms thay vì 670 ms.
- **Độ bền:** gió giật ×3 / ×6, rung ×3 / ×5 — không lần nào ra PID xấu. Hoặc đạt (vọt lố lớn nhất 22%), hoặc từ chối và giữ PID cũ.

### Bảo vệ rút ra từ blackbox bay thật (14/10/2026)

Log có ba vấn đề: dao động ~75 Hz trên roll/pitch, ESC chạy PWM 400 Hz và ước lượng độ cao sai ~11 m do rung. Firmware sửa như sau:

- **D_min không còn tự khuếch đại rung.**
  - Trước đây D tăng từ D_min lên D max theo đạo hàm gyro băng rộng. Dao động 75 Hz (~9400 °/s²) vì thế đẩy D lên max, D lớn lại làm dao động mạnh hơn.
  - Giờ độ "hoạt động" lấy từ đạo hàm setpoint và đạo hàm gyro đã lọc 20 Hz.
  - Kiểm tra: với dao động 75 Hz ±20 °/s, D hiệu dụng 22 thay vì 35; khi gạt cần, D vẫn lên 31.
- **Máy nằm trên đất nhưng AltHold vẫn tăng ga** (ước lượng độ cao sai):
  - Phát hiện bằng vật lý, không dựa vào ước lượng: ga tăng ≥ 20% ga treo mà gia tốc đứng < 25% mức phải có, máy không xoay, liên tục 0,4 s.
  - Khi đó FC bỏ AltHold, về ga tay, xóa I, và DISARM nếu đang hạ.
  - Chạy lại trên log: phát hiện ở 56,99 s, đúng lúc máy vừa nằm đất với ga 0,77. Không báo nhầm khi bay, kể cả lúc pin sụt phải bay ga cao.
  - Không dùng tiêu chí "ga > k × ga treo" vì trên log cách đó báo nhầm 1,6 s khi đang bay.
- **Xóa I khi còn trên đất** (chưa cất cánh và ga < 80% ga treo).
- **Cảm biến & lọc (15/10/2026)**:
  - Accel đo **±32 g** (trước ±16 g): blackbox 14/10 có 13–23 lần accel chạm ±16 g vì rung. Độ phân giải 1/1024 g vẫn dư cho AHRS và độ cao. Accel bão hòa vẫn được phát hiện (giờ ở ±32 g) và AltHold tạm dựa baro.
  - **Gyro chạm ±2000 °/s** được đếm, báo trên web khi đang bay, và ghi cờ `131072` vào blackbox; trang Blackbox báo số mẫu bị bão hòa.
  - Notch động: giảm mẫu 3,2 → 1,6 kHz cho FFT bằng **FIR nửa băng 39 nhịp** (phẳng tới 720 Hz, chặn ≥ 40 dB từ 880 Hz) thay vì trung bình 2 mẫu. Họa âm motor 880–1500 Hz trước đây gập xuống thành đỉnh giả ở 1600 − f trong dải notch. Mô phỏng `test/sim_alias.cpp`: FFT thấy đỉnh giả **98–99 % → 0 %** thời gian. Tốn ~0,3 µs/vòng; gyro dùng cho PID không đi qua bộ lọc này.
- **Mixer ưu tiên roll/pitch** (`src/mixer.h`, 15/10/2026). Trước đây khi bão hòa, mixer co đều cả 3 trục nên lệnh yaw (máy lệch yaw 12–20 % trong log 14/10) lấy chỗ của roll/pitch; biên lại tính trong miền ga trước khi tuyến tính hóa lực đẩy nên motor có thể bị kẹp ở idle mà không báo bão hòa; anti-windup dùng một cờ chung cho 3 trục. Bây giờ roll/pitch được giữ trước, yaw lấy phần dư (giữ tối thiểu `MIX_YAW_MIN`), mọi biên tính trong miền lực đẩy, cờ bão hòa từng trục. Mô phỏng `test/sim_mixer.cpp` (cánh e = 0,5): kẹp ẩn 10,8 % → 0 % số lệnh; roll/pitch văng khi xoay yaw + vọt ga 13,6 → 2,8 °/s; pitch văng khi lật roll 8,4 → 3,0 °/s; đổi lại yaw giữ hướng khi treo kém đi chút ít (6,0 → 6,3 °/s RMS). Vẫn chạy trong IRAM.
- **Đo thời gian vòng rate** theo từng bước (đọc IMU, lọc, PID + mixer, xuất motor, blackbox) và số mẫu IMU bị bỏ, hiện ở trang Tuning.
  - Log cho thấy vòng chỉ chạy ~2,75 kHz thay vì 3,2 kHz, mỗi vòng mất 100–570 µs.
  - Có cảnh báo khi vòng chậm hơn 92% thiết kế.
- **Cảnh báo dao động do D:** khi bay, nếu phần D > 0,06 và lớn hơn 2 lần phần P trong 2 s liên tiếp thì báo. Trang Tuning hiện D/P và % mixer bão hòa.
- **Cảnh báo lúc khởi động** khi ESC dùng PWM 400 Hz.
- **ESC_PROTO = 4: PWM đồng bộ** cho ESC chỉ nhận PWM (ESC của máy này không chạy DShot / OneShot125).
  - PWM thường (LEDC 400 Hz) chạy theo đồng hồ riêng: lệnh mới phải chờ tới đầu chu kỳ sau, trung bình 1,25 ms, tối đa 2,5 ms.
  - Chế độ 4 phát xung PWM chuẩn 1000–2000 µs qua RMT ngay khi vòng PID có giá trị mới, cách nhau tối thiểu 1/`PWM_RATE` và luôn > `PWM_MAX` + 100 µs. Nhờ vậy bớt khoảng 1,25 ms trễ, mà ESC vẫn thấy tín hiệu PWM bình thường.
  - Hiệu chuẩn ESC vẫn dùng được.
- **Ngắt phần cứng không còn chen vào vòng rate.** Trên ESP32, ngắt gắn vào core đã khởi tạo thiết bị. Trước đây `setup()` chạy trên core 1 nên ngắt của UART (CRSF/GPS/MTF), I2C, USB-Serial và ESC đều nằm trên core 1. Giờ chúng được khởi tạo từ task ở core 0; core 1 chỉ còn IMU (SPI + DRDY) và vòng rate.
- **Vòng gia tốc AltHold tự giảm khi rung lớn** (10 → 30 m/s²) và tắt khi accel bão hòa. Rung làm gia tốc đo nhiễu, khiến ga bị bơm lên xuống.
- **Blackbox thêm 4 trường:** độ cao baro thô, nhiệt độ baro, độ cao GPS (cùng mốc với ước lượng; cờ bit 16 = hợp lệ) và cần ga.
  - Xem ở *Blackbox → Độ cao* và *Baro & nhiệt*: so baro với GPS để biết baro trôi theo nhiệt, theo ga hay theo gió.
- `config/de_xuat_sau_log_20261014.param`: bộ tham số đề xuất (DShot300, giảm D), nạp ở trang Tham số.

### La bàn quay ngược chiều gyro

Nếu la bàn bị "soi gương" (sai `MAG_FLIP`/`MAG_ALIGN`), hướng la bàn vẫn đúng ở Bắc/Nam nhưng Đông/Tây bị đảo, và khi xoay máy nó đổi ngược chiều gyro. FC so sánh hai chiều quay mỗi 0,5 s; ngược chiều 2 lần liên tiếp thì tạm bỏ la bàn (hướng chỉ theo gyro), báo đỏ ở trang La bàn, Cảm biến và ô Hướng. Sửa: đảo `MAG_FLIP`, kiểm tra lại Bắc/Nam/Đông/Tây, calib lại.

### Kết nối web ổn định

- FC gửi telemetry **riêng cho từng trình duyệt**: một tab cũ/điện thoại tắt màn hình không làm dừng dữ liệu của tab khác. Client kẹt quá 4 s bị đóng để giải phóng bộ nhớ.
- Ping WebSocket mỗi 2 s phát hiện client chết; AsyncTCP chạy trên core 0.
- Khi kết nối, FC chỉ gửi **giá trị** tham số (~1 KB); tên và mô tả có sẵn trong trang web.
- Trình duyệt tự nối lại (0,5–3 s), coi kết nối là đứt nếu 3 s không có dữ liệu, tạm dừng telemetry khi tab bị ẩn. Ô trạng thái hiện độ trễ (ms), số gói/giây và KB/s.
- **Telemetry nhị phân** (từ 27/10/2026): bảng trường nằm ở `src/telemetry_fields.h` (một dòng `X(đường dẫn, kiểu, số lẻ, biểu thức)` mỗi trường). Lúc kết nối FC gửi bảng này một lần; sau đó mỗi khung chỉ là các số float32/int32 liền nhau, trình duyệt dựng lại đúng đối tượng như JSON trước đây. Khung đầy đủ 970 byte (JSON cũ ~3–4 KB), khung nhanh 294 byte (cũ ~0,8–1,8 KB), phổ gyro 390 byte (cũ ~0,9 KB): băng thông ở 20 Hz giảm từ ~45 KB/s xuống ~11 KB/s, và core 0 không còn định dạng ~300 số thực bằng `snprintf` mỗi khung đầy đủ (ước tính vài ms CPU mỗi khung). RAM tĩnh giảm 6 KB. Thêm trường: thêm một dòng vào bảng, không sửa bộ giải mã. Kiểm tra: `node test/tlm_check.js` (mã hóa / giải mã khớp từng trường, mọi trường giao diện đọc đều có trong bảng).
- Telemetry gồm **khung nhanh** (tư thế, gyro, motor, RC, độ cao, laser…) và **khung đầy đủ** mỗi lần thứ 4. Trình duyệt gộp hai loại khung, nên băng thông giảm khoảng 40%.
- **Tự giảm tốc theo từng trình duyệt:** khi một client không nhận kịp (WiFi yếu, ở xa), FC chỉ gửi 1/2 … 1/6 số khung cho client đó (còn ≥ 3 Hz) thay vì để hàng đợi đầy rồi rớt. Khi ổn định, FC tự tăng lại. Client kẹt 6 s mới bị đóng.
- WiFi dùng kênh 20 MHz (ít nhiễu, xa hơn).
- Nếu vẫn hay rớt: đổi `WIFI_CH` sang 1 hoặc 11, giảm `WIFI_TX_DBM` (mạch nguồn yếu hay sụt áp khi phát WiFi), đứng gần hơn hoặc giảm `TLM_RATE`.

### An toàn (src/safety.h — test/sim_safety.cpp)

**Nằm nghiêng/ngửa trên đất** (17/10/2026): trước đây máy đổ nhẹ sang một bên (30–110°, không va mạnh) thì không bị ngắt — chưa tới ngưỡng lật ngửa, chưa đủ 4 g, còn "mất bám lệnh" không bao giờ kích hoạt ở ANGLE vì `ANG_RATE_MAX` (300) < 350 °/s. Bây giờ:
- Khi bay, gia tốc kế chỉ đo lực đẩy (dọc trục Z thân) + lực cản nhỏ, ở mọi góc nghiêng, kể cả ACRO. Nằm trên đất thì mặt đất đỡ máy: vectơ ~1 g lệch hẳn khỏi trục Z thân. Lọc 2 Hz (bỏ rung, cánh đập đất), |a| ≈ 1 g, lệch > 60°, không xoay (< 40 °/s), vận tốc đứng ~0, liên tục 0,6 s (ACRO 1 s) → DISARM (`CRASH_DISARM`). Chạy cả khi chưa cất cánh.
- Ngưỡng "mất bám lệnh" ở ANGLE/AltHold = min(350, 0,8 × `ANG_RATE_MAX`).
- Mô phỏng: đổ 75° lúc hạ cánh / mắc cỏ 65° / úp ngửa → ngắt sau ~0,8 s; nghiêng 50° không ngắt; treo rung 1,5 g, ACRO quay vòng 2,9 g, flip liên tục, rơi tự do, lao thẳng đứng, bay nhanh cản 0,35 g → không ngắt. Chạy lại blackbox thật 14/10 (82 s đang ARM, rung 3–4 g): không ngắt nhầm lần nào. Chạy ở vòng tư thế core 0, vài phép nhân — vòng rate core 1 không đổi.

| Bảo vệ | Điều kiện | Hành động | Tham số |
|---|---|---|---|
| Va chạm | gia tốc > `CRASH_G` rồi nằm im 0,3 s; lật ngửa > 1 s (ACRO: 2 s và không đang flip); lệnh quay > 350 °/s mà máy gần như không quay 0,6 s | DISARM (gạt ARM về OFF rồi bật lại) | `CRASH_DISARM`, `CRASH_G` |
| Xoáy yaw | \|yaw rate\| > `YAW_SPIN_THR` | bỏ lệnh roll/pitch/yaw, toàn lực dừng xoay, tắt khi < 1/2 ngưỡng | `YAW_SPIN_THR` (0 = tắt) |
| Motor/ESC hỏng | một motor ≥ 95% suốt 1,5 s, các motor khác < 75%, máy lệch > 15° | báo motor nghi hỏng (chéo đối diện), hạ cánh | `MOT_FAIL_ACT` |
| Pin nguy hiểm | cell < `BATT_CRIT` liên tục 3 s (không tính sụt áp thoáng qua) | RTH (không được thì hạ) | `BATT_FS_ACT` |
| Pin dự phòng về nhà | hồi quy điện áp theo thời gian → thời gian còn tới `BATT_CRIT`; nếu < 1,2 × thời gian bay về | RTH sớm | `BATT_RTH_RES` |
| Hàng rào ảo | xa home > `FENCE_RADIUS` hoặc cao > `FENCE_ALT` | báo / RTH / hạ | `FENCE_*` |

Phi công luôn lấy lại được quyền: gạt cần > 30% hủy RTH tự động, ga > 85% trong 1 s hủy hạ cánh tự động. Kiểm chứng trên blackbox bay thật 14/10 (rung 3–4 g): không báo nhầm lần nào; mô phỏng phát hiện va chạm sau 0,33 s, lật 1 s, gãy cánh 0,6 s, motor hỏng 1,5 s.

**Còi** (`BEEP_PIN`, mặc định GPIO21, còi chủ động qua transistor): ARM, DISARM, GPS fix, va chạm, pin yếu/nguy hiểm, failsafe. **Tìm máy**: công tắc CÒI TÌM MÁY, hoặc tự kêu khi đã DISARM sau chuyến bay mà mất sóng quá 5 s.

### Bay mượt hơn

- **Notch theo ga** (`THR_NOTCH`): FC học quan hệ tần số rung ↔ ga (f = c0 + c1·motor) từ bộ phân tích FFT, rồi đặt thêm notch theo ga ngay tức thì — FFT cần ~50 ms mới bắt kịp khi đẩy ga gấp. Mô phỏng: sai số gyro lúc đẩy ga 1,99 → 1,43 dps.
- **Tuyến tính hoá lực đẩy cho PID** (`THR_LIN_PID`, dùng `MOT_THST_EXPO`): cùng một lệnh PID cho cùng mô-men ở mọi mức ga → bớt dao động ga thấp, bớt ì ga cao.
- **La bàn ellipsoid**: Hoàn tất hiệu chuẩn khớp ellipsoid đầy đủ (tâm + ma trận 3×3, `MAG_SI_*`); không đạt thì lùi về min/max. **Compassmot** (Thiết lập → La bàn): đo nhiễu từ dây nguồn theo ga và bù (`MAG_MOT_*`).
- **Bù nhiệt** (`TC_LEARN`): FC tự học trôi gyro (khi đứng yên trên đất, cần dải ≥ 4 °C) và trôi baro theo nhiệt độ chip, rồi bù; lưu khi DISARM.
- **AHRS dùng GPS** (`AHRS_GPS_ACC`): trừ gia tốc chuyển động (từ vận tốc GPS) khỏi accel trước khi sửa tư thế — đường chân trời không bị kéo lệch khi tăng tốc / bay vòng dài.
- **Ước lượng gió**: từ góc nghiêng và vận tốc khi bay qua lại vài hướng (trang Bay, ô Gió).

### Dẫn đường tự động (src/mission.h — test/sim_mission.cpp)

Gán công tắc ở Thiết lập → Chế độ. Tất cả chạy trên nền POSHOLD + ALTHOLD, chỉ bật khi đã cất cánh; ưu tiên RTH / failsafe / hạ khẩn > MISSION > FOLLOW > ORBIT > CRUISE. Bị chen ngang thì phải gạt tắt rồi bật lại mới chạy tiếp.

- **MISSION**: tối đa 32 điểm (vĩ độ, kinh độ, độ cao so với home, thời gian chờ, hạ cánh). Soạn ở trang **Nhiệm vụ** (bấm bản đồ để thêm, kéo để sửa) hoặc nạp từ QGroundControl; lưu trong flash. Chênh độ cao > 4 m thì leo/hạ trước rồi mới bay ngang. Hết điểm: `MIS_END` = treo / RTH / hạ. Gạt tắt rồi bật lại giữa chừng: bay tiếp điểm đang dở. Mô phỏng 5 điểm, gió 3 m/s: hạ cánh cách điểm 0,05 m.
- **ORBIT**: bay vòng quanh điểm trước mũi (`ORBIT_RADIUS`, `ORBIT_SPEED`), mũi luôn hướng vào tâm — quay video. Cần roll đổi tốc độ / chiều, cần pitch đổi bán kính. Mô phỏng: sai số bán kính 0,07 m RMS.
- **CRUISE**: đẩy cần pitch đặt tốc độ rồi thả vẫn giữ, yaw đổi hướng, roll trượt ngang. Lệch khỏi đường thẳng 0,02 m.
- **FOLLOW**: đứng sau người `FOLLOW_DIST` m, cao `FOLLOW_ALT` m, mũi hướng vào người. Vị trí người lấy từ MAVLink `FOLLOW_TARGET` hoặc lệnh `follow_pos` qua WebSocket; mất quá 3 s thì dừng giữ vị trí. Mô phỏng với GPS điện thoại 1 Hz nhiễu ±1,5 m: lệch khoảng cách 0,95 m RMS.
- **HEADLESS**: lái theo hướng mũi lúc ARM (cần la bàn).
- **RTH thông minh**: `RTH_ALT_MODE` = 1 → độ cao bay về = khoảng cách × `RTH_ALT_K` (kẹp `RTH_ALT_MIN`..`RTH_ALT`): ở gần không phải leo cao. Về bằng optical flow (trong nhà, không GPS) thì không leo.

**Thoát chế độ tự động bằng công tắc** (MISSION / ORBIT / CRUISE / FOLLOW) khi POSHOLD đang tắt: máy **giữ vị trí và độ cao** chứ không trả ga về cần ngay (cần ga có thể đang ở thấp → rơi). Gạt cần roll/pitch > 30% để lái ngang (vẫn giữ độ cao); di cần ga > 10% để trả ga về tay.

### MAVLink — QGroundControl / Mission Planner (src/mavlink.cpp)

Kết nối máy tính / điện thoại vào WiFi của FC rồi mở QGroundControl: FC tự xuất hiện qua UDP 14550 (`MAV_ENABLE`, `MAV_RATE`). Có: tư thế, bản đồ, GPS, pin (cả thời gian còn lại), kênh RC, thông báo (đã bỏ dấu tiếng Việt), đọc/ghi toàn bộ 258 tham số (khi ARM chỉ nhóm PID/Angle/Rates, lưu flash 1,5 s sau lần ghi cuối và chỉ khi DISARM), nạp/tải mission (độ cao **Relative**; Takeoff và DO_* được bỏ qua), Follow Me (`FOLLOW_TARGET`). **ARM từ QGC bị từ chối** — chỉ ARM bằng công tắc.

Kiểm chứng: `test/mav_check.py` (pymavlink giải mã đúng 19 loại gói do FC tạo, FC giải mã đúng gói v1 và v2 do pymavlink tạo) và `test/mav_sitl.cpp` + `mav_sitl.py` (chạy chính mã `mavlink.cpp` trên PC với UDP thật: tải 257 tham số trong 0,66 s, ghi bị kẹp đúng min/max, nạp mission có mất gói vẫn hoàn tất, tải về đúng, ACK lệnh, luồng dữ liệu đúng tần số).

### Tay điều khiển (CRSF)

- **Chỉnh PID / rates từ Pocket** (`CRSF_PARAMS`): FC trả lời giao thức "device parameters" của CRSF — thư mục PID (Roll/Pitch/Yaw P-I-D, TPA, Angle P), Rates (rate, expo, góc tối đa), dòng pin, trạng thái và nút Save (chỉ khi DISARM). Mở bằng script ExpressLRS/Device trên EdgeTX.
- **Telemetry thêm**: vario (0x07) và độ cao baro (0x09) — Pocket có thể báo âm thanh lên/xuống; tên chế độ MISN / ORBT / CRUS / FOLW / LAND, thêm "H" khi headless.

- **Telemetry về tay mở rộng** (02/11/2026):
  - `CRSF_CELL_V` (mặc định 1): `RxBt` là điện áp trung bình mỗi cell (3,3–4,2 V) thay vì cả pin, cách đặt cảnh báo giống nhau với mọi loại pin. CRSF chỉ có độ phân giải 0,1 V. Muốn mịn hơn thì đặt 0 (gửi cả pin) và tạo cảm biến tính toán `RxBt ÷ số cell` trên EdgeTX.
  - `CRSF_FM_INFO` (mặc định 2): chuỗi `FM` kèm khoảng cách và hướng về home theo kiểu kim đồng hồ so với mũi máy. Ví dụ `POSH 57m@4`: home cách 57 m, ở hướng 4 giờ; `@12` là thẳng trước mặt, `@6` là sau lưng; > 1 km thì ghi `1.2k`. Chế độ 2 xen kẽ mỗi 2,5 s với thời gian bay còn lại tới `BATT_CRIT`, ví dụ `POSH 3:20`. Chuỗi ≤ 14 ký tự (giới hạn của EdgeTX); chưa ARM thì chỉ có tên chế độ + `*`. Bộ định dạng ở `src/crsf_fm.h`, kiểm bằng `test/crsf_fm_test.cpp`.

- **Giám sát realtime trên tay điều khiển** (02/11/2026):
  - Khung telemetry dựng ở `src/crsf_tlm.h` (kiểm bằng `test/crsf_tlm_test.cpp`: giải mã lại như EdgeTX, đúng CRC, đơn vị, kẹp giá trị). FC gửi 20 khung/s theo mức ưu tiên: tư thế 8 Hz, vario 4 Hz; pin, chế độ, GPS, độ cao mỗi loại 2 Hz. Trước đây mọi loại đều 3,3 Hz. Không có GPS thì ô GPS dùng để gửi thêm tư thế. Bộ đệm UART đầy thì bỏ khung, không chờ.
  - Tốc độ cập nhật thật trên tay còn tùy **Telem Ratio** của ELRS. Để xem realtime nên đặt 1:4 – 1:8 (ở 250 Hz hoặc 500 Hz); 1:64 / 1:128 chỉ được vài khung mỗi giây.
  - Màn hình telemetry cho tay đen trắng 128×64 (Pocket): `tools/edgetx/SCRIPTS/TELEMETRY/esp32.lua`, chép vào thẻ SD cùng đường dẫn. Hiện chế độ bay, LQ / RSSI, V mỗi cell (nhấp nháy < 3,5 V), %, thời gian pin còn lại, độ cao, vario, đường chân trời nhỏ, khoảng cách + mũi tên về home, số vệ tinh (nhấp nháy < 6), tốc độ, công suất phát. Đã chạy thử với API EdgeTX giả (Lua) để bắt lỗi, chưa thử trên tay thật.

### Sơ đồ motor (Thiết lập → Động cơ & ESC)

Trình hướng dẫn quay lần lượt từng **cổng** ESC (đã tháo cánh), bạn bấm vị trí motor đang quay và cho biết chiều quay. FC lưu `MOT_MAP1..4` (vị trí M1–M4 lấy từ cổng nào) — không cần hàn lại. Cả 4 motor đều ngược chiều → đặt `MOT_YAW_REV` = 1 (kiểu props-out). Chỉ vài motor sai chiều → đổi 2 dây motor đó hoặc đảo trong BLHeli/Bluejay.

### Phân chia core

- **Core 1** chỉ còn IMU (SPI + ngắt DRDY) và vòng rate. Mọi thiết bị có ngắt khác (UART CRSF/GPS/MTF, I2C, USB, RMT/LEDC của ESC, WiFi, AsyncTCP) được khởi tạo từ task trên core 0 để ngắt của chúng không chen vào vòng PID (blackbox 14/10 cho thấy vòng chỉ ~2,75 kHz và giật 100–570 µs khi chúng nằm trên core 1).
- **Core 0**: vòng góc 500 Hz (an toàn, dẫn đường, AltHold) ưu tiên cao; task hệ thống (cảm biến I2C, web, MAVLink, CRSF, còi, lưu tham số) ưu tiên thấp hơn. Ghi flash (tham số, mission) chỉ xảy ra khi DISARM hoặc ở task hệ thống, không chặn vòng bay.
- Trang Tuning có bảng thời gian từng chặng của vòng rate (đọc IMU, lọc, PID, mixer, chẩn đoán) để thấy chặng nào tốn CPU.

### Tối ưu vòng rate (15/10/2026)

Thông báo "vòng rate chậm hơn thiết kế" có nguyên nhân chính ở bộ nhớ, không phải ở tính toán: Arduino-ESP32 cấu hình **ICache chỉ 16 KB, dùng chung cho cả 2 core**, trong khi đường xử lý mỗi mẫu IMU là **~20 KB code chạy từ flash**. Chỉ riêng vòng rate đã không vừa cache; WiFi/web/attitude trên core 0 còn liên tục đẩy nó ra, mỗi lần trượt phải đọc flash ~1 µs. Đó là lý do blackbox 14/10 thấy ~2,75 kHz và giật 100–570 µs.

| Thay đổi | Trước | Sau |
|---|---|---|
| Code của đường xử lý mỗi mẫu nằm trên flash (đo bằng đồ thị gọi hàm trong file ELF) | 20,2 KB | 0 KB ở đường chính (còn 2,5 KB ở nhánh hiếm: hiệu chuẩn, mở phiên blackbox, hiệu chuẩn ESC) |
| `rateLoop`, PID, bộ lọc, mixer, đọc IMU, xuất motor, ghi blackbox | flash | IRAM (+21 KB IRAM, còn trống nhiều) |
| `sqrtf`, `lrintf`, `fmaxf`, `sinf/cosf` (newlib, trên flash; `sqrtf` là bản phần mềm) | mỗi vòng | bản inline (`src/fastmath.h`), sai số < 4e-7 |
| Hệ số bộ lọc PT1 (2 phép chia mỗi bộ, ~100 phép chia / vòng) | tính lại mỗi mẫu | chỉ khi tần số / dt đổi (kết quả giống hệt) |
| `dt` của PID | thời điểm task thức dậy (rung ±vài chục µs → nhiễu D) | số mẫu IMU thật × chu kỳ mẫu |
| Đọc IMU | SPIClass: mutex + `digitalWrite` + 2 lần truyền, 10 MHz | 1 giao dịch 15 byte ở mức thanh ghi, 20 MHz (tự kiểm tra lúc khởi động, lỗi thì về 10 MHz) |
| PWM / OneShot (LEDC) | `ledcWrite` ×4 (tra bảng, spinlock, flash) | ghi thẳng thanh ghi duty (tự kiểm tra bằng cách đọc lại; lỗi thì dùng `ledcWrite`) |
| PWM đồng bộ / DShot (RMT) | `rmtWriteAsync` ×4 chạy trên core 1 | vòng rate chỉ chép giá trị + đánh thức task `esc` trên core 0 (nơi driver RMT đã cài ngắt) |
| Học notch theo ga (`double` + `exp`, phần mềm) | trong vòng rate | trong task FFT ưu tiên thấp |
| Ghi flash khi đang ARM (nút Lưu trên web, nạp mission) | dừng cả 2 core hàng chục ms | hoãn tới khi DISARM |

Kiểm chứng: build sạch; `test/sim_fastmath.cpp` (sai số toán nhanh, PT1 cache cho kết quả giống hệt); mọi mô phỏng khác cho kết quả không đổi. **Chưa đo trên mạch thật** — sau khi nạp, xem trang Tuning: bảng thời gian vòng rate, dòng "SPI IMU · ghi LEDC nhanh"; khi đang bay, vòng rate phải giữ ≈ 3200 Hz và "Mẫu IMU bị bỏ" ≈ 0. Nếu vẫn báo chậm, thông báo giờ ghi rõ chặng tốn nhất.

### Chia module + tối ưu (26/10/2026)

- `flight.cpp` (2 270 dòng) tách thành `rate_loop.cpp` (core 1), `att_loop.cpp` (core 0), `calibration.cpp`, `autotune_ctl.cpp`; dữ liệu dùng chung 2 core khai báo một chỗ trong `flight_int.h`, biến chỉ một module dùng thì để `static` trong module đó. Chuyển nguyên văn: firmware build ra cùng kích thước RAM, đường nóng vòng rate vẫn 100 % IRAM (kiểm bằng đồ thị gọi hàm trong ELF). Khối điều phối AutoTune trong vòng attitude thành `atuneStep()` / `atuneOnDisarm()` / `atuneBusy()`.
- `web/index.html` (2 820 dòng) tách thành `style.css` + 8 file `web/js/*.js`. `embed_web.py` ghép lại thành **một** `<script>` theo đúng thứ tự (phạm vi toàn cục như cũ) — đã so chuỗi token JS trước/sau: giống hệt. Bỏ dòng chú thích lúc ghép: trang nén 108 KB → 102 KB.
- AutoTune (`Exciter::step`, chạy 3,2 kHz trong vòng rate khi đang đo): bỏ 2 phép chia mỗi mẫu (hằng số theo `fs` tính sẵn), `fmaxf` (newlib, trên flash) → `FM::fmx`. Kết quả số giống hệt.
- Vòng attitude (core 0): `sqrtf` (phần mềm) → `FM::sqrt_`, `1/sqrtf` trong Mahony → `FM::rsqrt` (chỉ nhân/cộng, sai số < 1e-7).
- `clampf` có 8 bản giống nhau trong 8 header → một bản `FC_INLINE` trong `fastmath.h`.
- **Lọc chống chồng phổ trong chip ICM45686** (trước đây để mặc định lúc bật nguồn, không kiểm soát): tham số mới `GYRO_HW_LPF` (mặc định 1 = ODR/4: 800 Hz ở 3,2 kHz, trễ ~0,2 ms) và `ACC_HW_LPF` (mặc định 2 = ODR/8: 400 Hz). Không có lọc này, rung motor/cánh trên ODR/2 gập xuống dải PID và dải ước lượng độ cao, phần mềm không lọc lại được. Ghi qua thanh ghi gián tiếp IPREG_SYS1_REG_172 / IPREG_SYS2_REG_131 theo trình điều khiển chính hãng TDK, đọc lại xác nhận; lúc khởi động FC báo giá trị trước/sau trong thông báo "ICM45686 lọc trong chip". Mô hình trễ lọc của bộ phân tích đã tính thêm lọc này. Cần khởi động lại sau khi đổi.
- Kiểm chứng: build sạch (0 cảnh báo), mọi `test/sim_*.cpp`, `bb_codec_test` + `bb_codec_check`, `bb_mode_check`, `bb_model_check`, `bb_analyze_check` trên 2 log thật, mọi trang web trong Chromium (không lỗi script).

### Giao diện web (15/10/2026)


- **Màu theo quy ước buồng lái:** xanh lá = bình thường, hổ phách = chú ý, đỏ = cảnh báo, **tím = tự động / mục tiêu autopilot** (chế độ tự động, đường bay mission), xanh lam = thao tác của phi công.
- **Dải đèn báo** trên cùng: kết nối, động cơ, chế độ, pin, GPS, sóng RC, vòng lặp — vạch màu bên trái mỗi ô là trạng thái.
- **Trang Bay**: HUD + dải số đo trong một khối; kiểm tra trước khi ARM, điều hướng, động cơ ở cột phải. **Tuning** chia 5 tab (PID, Bộ lọc, Rates, Độ cao & vị trí, Tự động), nút Ghi / Lưu dính ở trên khi cuộn.
- **Điện thoại:** thanh điều hướng ở đáy màn hình, dải đèn báo cuộn ngang, HUD co giãn theo bề rộng.
- **Không tải font từ Internet** (ngoài sân dùng WiFi của FC, không có Internet: trước đây trình duyệt chờ font hết hạn mới hiện chữ).
- **Nhẹ hơn:** chỉ cập nhật phần đang nhìn thấy, chỉ ghi DOM khi giá trị đổi, canvas chỉ vẽ khi có dữ liệu mới, không đọc lại bố cục / style mỗi khung hình. Đo bằng Chrome (5 s ở trang Bay, telemetry 20 Hz): luồng chính bận 1,23 s → 0,53 s, script 0,28 s → 0,09 s, tính bố cục 0,18 s → 0,08 s.

### Đo tải CPU, SITL, tối ưu theo số đo (27/10/2026)

- **Hệ thống → Tải CPU**: % tải từng core và từng task FreeRTOS (vòng rate, attitude, WiFi, web, FFT…, kèm stack còn trống), thời gian từng chặng vòng attitude (µs/vòng so với ngân sách 2 000 µs), từng chặng task hệ thống (CRSF, GPS + flow, I2C, blackbox, web, MAVLink) và vòng rate. Bảng task chỉ lấy khi DISARM và chỉ khi trang đang mở (lấy bảng phải khóa nhân FreeRTOS vài chục µs); chặng đo bằng bộ đếm chu kỳ CPU nên luôn có, kể cả khi bay. `attUs` giờ là trung bình (trước là vòng cuối).
- **SITL** (`test/sitl/`): biên dịch nguyên `rate_loop.cpp`, `att_loop.cpp`, `flight.cpp`, `calibration.cpp`, `autotune_ctl.cpp`, `params.cpp` cho PC; task FreeRTOS chạy lần lượt theo đồng hồ ảo (IMU 3,2 kHz -> ngắt -> vòng rate; attitude 2 ms), mô hình quad 6 bậc tự do (lực đẩy cong, motor trễ 30 ms, cản gió, mặt đất), IMU/baro/la bàn/GPS 10 Hz trễ 100 ms có nhiễu, phi công ảo. 14 kịch bản (≈ 40 s chạy tất cả; thêm `gps_poor`; `SITL_SEED=n` đổi chuỗi nhiễu; thêm `core0_hang`, `core1_hang`; thêm `batt_rth`, `batt_land`; thêm `rf_maneuver`, `rf_long_gap` có laser 50 Hz trễ 20 ms): `poshold_rth` (AltHold, POSHOLD gió 3 m/s, bay tới rồi thả cần, RTH về hạ, tự DISARM), `failsafe_land`, `angle_steps`, `auto_takeoff`, `gps_glitch`, `wind_strong` (8 m/s), `stuck_ground`. Kết quả: giữ độ cao 0,04 m RMS, giữ vị trí 0,22 m RMS (gió 3 m/s) / 0,19 m (8 m/s), phanh dừng sau 0,7 m, RTH hạ cách home 0,12 m. `SITL_TRACE=a SITL_TRACE2=b` in chi tiết 10 Hz; `SITL_PROF=1` in tỉ lệ thời gian các chặng vòng attitude.
- **Lỗi SITL tìm ra và đã sửa:**
  - *Hạ cánh tự động/failsafe lâu mới DISARM (8 s)*: khi chân đã chạm đất, I của vòng rate/vòng góc + giữ vị trí vẫn tích lũy -> motor lệch nhau, máy giật trên đất, không "đứng yên" đủ 1 s. Nay: đang hạ tự động mà vận tốc đứng ≈ 0 và ga ở đáy 0,15 s là xóa I; điều kiện đứng yên dùng gyro lọc 3 Hz. DISARM sau ~1,7 s.
  - *Bộ phát hiện "kẹt trên đất" báo nhầm giữa trời* (nguy hiểm: bỏ AltHold, về ga idle, rơi 1,7 m/s): so ga tức thời với đáy tức thời nên nhiễu ga khi gió giật thành "ga tăng mà không tăng tốc". Nay so ga lọc 3 Hz, và bộ giữ độ cao phải đang đòi đi lên. Kịch bản `stuck_ground` (accel lệch -0,25 g khi nằm đất) xác nhận vẫn nhận ra trường hợp thật.
  - *GPS nhảy 30 m trong 4 s làm máy trôi 17 m*: mẫu GPS bị loại vẫn không cập nhật gì nên sau 1,5 s ước lượng mất hiệu lực -> bỏ giữ vị trí. Nay khi vị trí nhảy nhưng vận tốc Doppler còn khớp thì vẫn dùng vận tốc; khi phải đặt lại vị trí theo GPS, điểm giữ vị trí dời cùng độ dời (máy không lao theo). Lệch còn 0,36 m.
  - *Đích AltHold chìm dưới mặt đất* (tới −3 m) khi còn kéo cần xuống sau chạm đất -> đẩy ga cất lại phải chờ vài giây. Nay kẹp đích ≥ độ cao − 0,3 m khi đã chạm đất.
- **Vòng attitude:** theo dõi pin (hồi quy dùng `double` + `exp`, phần mềm trên ESP32-S3) chạy 10 Hz thay vì 500 Hz; cos/sin độ từ thiên chỉ tính lại khi `MAG_DECL` đổi (trước: 2–3 cặp `cosf/sinf` mỗi vòng).
- **Blackbox ra khỏi vòng rate:** vòng rate chỉ chép khung (288 byte) vào hàng đợi 24 khung; task `bbenc` (core 1, ưu tiên 2) nén + ghi PSRAM trong thời gian rảnh. Mở/đóng phiên (hàm trên flash) cũng chuyển sang task này. Hàng đợi đầy thì bỏ khung (hiện số khung bỏ ở trang Blackbox), không chặn vòng bay.
- **Web:** *So sánh 2 lần bay* (Blackbox → "Ghim làm mốc so sánh", mở phiên / log khác: bảng chỉ số trước–sau tô xanh/đỏ, tham số khác nhau, đáp ứng bước của mốc vẽ nét đứt; mốc lưu trong trình duyệt). *Bản đồ nền* ở trang Nhiệm vụ (bản đồ OSM hoặc ảnh vệ tinh Esri; ô đã xem + nút "Lưu vùng" được lưu trong trình duyệt để ra sân không có mạng vẫn xem được — mở trang bằng cùng địa chỉ, vd http://192.168.4.1). *Ghi CSV* ở trang Đồ thị: ghi mọi số liệu telemetry ~20 Hz rồi tải file CSV.

### Rà soát bộ lọc + thuật toán, giảm tải CPU (01/11/2026)

- **Bỏ phép chia float khỏi đường nóng vòng rate.** Trên ESP32-S3 phép chia float là lời gọi `__divsf3` (phần mềm, hàng chục chu kỳ). Trước đây mỗi vòng có khoảng 15 phép chia: đổi đơn vị IMU ×6, PID (1/dt, D_min, I-relax, TPA, anti-gravity), mixer (đổi lực đẩy → ga ×4). Giờ dùng nhân với nghịch đảo, và nghịch đảo chỉ tính lại khi dt hoặc tham số đổi. Hệ số notch động: 4 → 2 phép chia mỗi lần đặt. Kết quả số không đổi: `sim_pid`, `sim_mixer`, `sim_dyn`, `sim_thrnotch` và SITL ra giống hệt từng dòng. Đường nóng vẫn 100 % IRAM (kiểm bằng disassembly).
- **Lọc gyro / D-term động theo ga** (`GYRO_LPF_DYN`, `DTERM_LPF_DYN`; 0 = tắt, mặc định tắt). `GYRO_LPF_HZ` / `DTERM_LPF_HZ` là tần số cắt ở idle, tham số `_DYN` là tần số cắt ở ga tối đa, đường cong giống Betaflight (expo 5). Cập nhật mỗi 8 vòng, làm tròn 1 Hz, nên hệ số chỉ tính lại khi tần số thật sự đổi. Mô phỏng `test/sim_dynlpf.cpp` (rung motor theo ga, có notch động):

  | Cấu hình | ga | nhiễu gyro | nhiễu D | trễ gyro (30 Hz) | trễ D |
  |---|---|---|---|---|---|
  | Cố định 120 / 75 Hz | 0,5 | 0,75 dps | 155 dps/s | 2,20 ms | 6,05 ms |
  | Động 120→250 / 75→140 Hz | 0,5 | 0,88 dps | 231 dps/s | 1,53 ms | 4,48 ms |
  | Động 120→250 / 75→140 Hz | 0,75 | 1,43 dps | 261 dps/s | 1,38 ms | 4,13 ms |

  Bớt 0,7–0,8 ms trễ gyro và 1,6–1,9 ms trễ D-term, đổi lại nhiễu tăng 20–70 %. Không có lọc RPM (cần DShot hai chiều) thì đây là đánh đổi, không phải lợi thuần, nên mặc định tắt. Nên thử khi blackbox cho thấy gyro sạch (bộ phân tích báo "gyro sạch") mà vẫn muốn bám lệnh nhanh hơn. Trang Tuning → Bộ lọc vẽ đáp ứng theo tần số cắt FC đang dùng.
- **Làm mượt RC tự động** (`RC_SMOOTH_HZ` = 0, mặc định mới): FC đếm số gói CRSF mỗi giây và đặt tần số làm mượt setpoint ≈ 1/5 tốc độ gói (ELRS 150 Hz → 30 Hz, 250 Hz → 50 Hz, 500 Hz+ → 80 Hz; mất sóng → 40 Hz). Link nhanh bớt trễ (40 → 80 Hz ở 500 Hz: PT2 bớt ~2 ms); link chậm thì mượt hơn để không thấy bậc thang. Đặt số > 0 để cố định như cũ. Web hiện tần số đang dùng và số gói/giây.
- **I-term rotation** (`ITERM_ROT`, mặc định tắt, như `iterm_rotation` của Betaflight): xoay phần I roll/pitch ngược chiều khi máy quay yaw, để phần bù gió giữ đúng hướng thế giới khi xoay yaw nhanh. Phần I bù lệch trọng tâm thì gắn với thân máy, nên khi treo xoay mũi chậm không nên bật. Kiểm tra: thân quay 90°, vector I đi đúng từ roll sang −pitch.
- SITL có thêm `SITL_P="TÊN=giá trị,…"` để đổi tham số khi so sánh, ví dụ `SITL_P="GYRO_LPF_DYN=250,DTERM_LPF_DYN=140,ITERM_ROT=1"`. Cả 9 kịch bản vẫn ĐẠT, kể cả khi bật các tính năng mới.

### Pin cạn khi đang bay có GPS (02/11/2026)

Không cần gán công tắc RTH, FC vẫn tự xử lý pin cạn:
- **Pin chỉ còn đủ bay về** (`BATT_RTH_RES`): FC dự báo thời gian còn lại theo độ dốc điện áp. Khi còn ít hơn 1,2 × thời gian cần (leo + bay về + hạ + 15 s), FC tự RTH. Trước đây phần dự báo bỏ qua thời gian leo; giờ đã tính cả leo.
- **Pin nguy hiểm** (`BATT_FS_ACT`, cell < `BATT_CRIT` liên tục 3 s): 1 = RTH, hoặc hạ tại chỗ nếu không RTH được / đang gần home; 2 = luôn hạ tại chỗ.
- **RTH vì pin chỉ leo tới `RTH_BATT_ALT`** (mặc định 10 m; đang cao hơn thì giữ; 0 = leo như RTH thường tới `RTH_ALT`). Leo cao tốn điện nhất, mà lúc này pin đang yếu nhất. RTH bằng công tắc hoặc do mất sóng vẫn dùng `RTH_ALT`.
- **Hạ khẩn giữ vị trí GPS**: trước đây khi FC tự hạ (pin nguy hiểm, motor hỏng, vượt hàng rào) mà công tắc POSHOLD đang tắt, máy không giữ vị trí và bị gió đẩy trôi suốt lúc hạ. Giờ có GPS + la bàn đạt thì máy tự giữ vị trí. Phi công vẫn gạt cần để dời điểm hạ; giữ ga > 85 % trong 1 s để hủy.
- SITL (kịch bản mới):
  - `batt_rth`: bay ra 57 m trong gió 3 m/s, pin tụt dần. FC tự RTH lúc pin còn ~50 s, chỉ leo tới 11 m (trước sửa: 21 m), hạ cách home 0,10 m, xong sớm hơn 20 s.
  - `batt_land`: gió 4 m/s, không bật POSHOLD, pin nguy hiểm. Từ lúc bắt đầu hạ tới khi chạm đất, máy trôi 21,3 m trước sửa và 2,8 m sau sửa; 2,8 m này gần như là quãng phanh, vì lúc đó máy đang bị gió đẩy ~5 m/s.

### Chịu lỗi khi một core treo (03/11/2026)

Sau một lần motor tắt giữa trời khi bay mission (log có "CORE 0 không phản hồi"):
- **Trước đây:** core 0 không gửi lệnh quá 100 ms thì core 1 giữ tốc độ quay = 0 với ga cố định `FS_THR`, rồi **tắt motor sau `FS_LAND_TIME` (6 s) bất kể độ cao**. Với `ESC_PROTO` = 4 (PWM đồng bộ) hoặc DShot, xung ra ESC do task trên core 0 phát, nên core 0 khựng là ESC mất tín hiệu ngay.
- **Core 0 treo → core 1 tự giữ máy:** ước lượng nghiêng dự phòng trên core 1 (vector trọng lực quay theo gyro, kéo về accel, ~30 phép nhân / vòng) để **tự cân bằng**. Vận tốc đứng tích phân accel; lúc core 0 còn sống, nó bám vận tốc đứng của core 0 (đã trộn baro) và học luôn sai lệch accel. Máy hạ 0,6 m/s quanh ga treo (PI). Chỉ **tắt motor khi nhận ra chạm đất**: đòi hạ mạnh mà máy không hề tăng tốc xuống. Quá thời gian dự kiến tới đất (tính từ độ cao cuối), FC giảm ga dần để thăm dò: còn trên không thì máy rơi nhanh hơn, FC bỏ thăm dò và chờ thêm. Có cả giới hạn `FS_DESC_MAXT`. Core 0 chạy lại thì trả quyền ngay. **Nên dùng `ESC_PROTO = 0`** (PWM 400 Hz phần cứng): khi đó core 1 ghi thẳng ra ESC, không phụ thuộc core 0.
- **Core 1 treo → core 0 tiếp quản:** vòng attitude không nhận mẫu IMU quá 30 ms khi đang bay thì core 0 tự đọc IMU, chạy bộ ổn định dự phòng 500 Hz (cùng PID và mixer), **hạ cánh khẩn cấp giữ vị trí GPS** và DISARM khi chạm đất. Giữ quyền tới khi DISARM; vòng rate nếu chạy lại cũng không đụng SPI / motor.
- **Cả hai hỏng → khởi động lại:** bộ giám sát phần cứng (Task WDT) có 2 "người dùng": vòng rate (hoặc core 0 đang thay nó) và vòng attitude (hoặc core 1 đang thay nó). Khi ARM: 1,5 s không được nuôi thì khởi động lại chip, motor dừng hẳn thay vì quay không kiểm soát. Khi DISARM chỉ cảnh báo (30 s), để ghi flash / OTA không làm khởi động lại. Khởi động lại giữa trời đồng nghĩa với rơi (cần 2–5 s để chạy lại và ESC phải arm lại), nên đây chỉ là phương án cuối.
- **Bỏ chỗ có thể treo:**
  - `wrap180` / `wrap360` không còn dùng vòng lặp `while` (trước đây giá trị vô cực / rất lớn làm vòng attitude chạy mãi); NaN / vô cực → 0. So với bản cũ trên 400 000 góc: lệch < 2e-5°.
  - Chờ cờ SPI của IMU có giới hạn (~0,2–0,4 ms): quá thì bỏ mẫu, không treo vòng bay.
  - AsyncTCP không đăng ký watchdog.
- **SITL** (kịch bản mới, dừng hẳn một task giữa trời):
  - `core0_hang`: POSHOLD 3 m, gió 2 m/s. Nghiêng tối đa 6,3°, chạm đất 0,72 m/s, tắt motor 4,4 s sau khi chạm đất. Trôi theo gió 11 m (core 1 không có GPS).
  - Thử thêm từ 15 m: chạm đất 0,82 m/s, tắt motor ~10 s sau khi chạm đất.
  - `core1_hang`: core 0 tiếp quản. Nghiêng tối đa 8,5°, chạm đất 0,80 m/s, trôi 0,1 m, DISARM 1,6 s sau khi chạm đất.

### Bộ lọc Kalman cho ước lượng vị trí + độ cao (03/11/2026)

`EKF_ENABLE = 1` (mặc định; 0 = bộ lọc bù cũ). Tư thế vẫn lấy từ AHRS Mahony, nên khi đã biết tư thế thì mô hình là tuyến tính và EKF rút về đúng bộ lọc Kalman thường: tính chính xác, rẻ. Mỗi trục (bắc, đông, đứng) có một bộ 3 trạng thái `[vị trí, vận tốc, bias accel]` (`src/kf3.h`). Hiệp phương sai trục ngang cập nhật mỗi 10 ms, trục đứng mỗi vòng 2 ms, vài chục phép nhân. Các phép đo được bù trễ bằng lịch sử trạng thái như trước.
- **Độ tin theo sai số cảm biến:**
  - GPS: vị trí σ = `hAcc`, vận tốc σ = `sAcc` (do module tự báo; NMEA không có `sAcc` thì vận tốc σ = 1 m/s).
  - Baro: σ = độ lệch chuẩn sai lệch đo được khi bay, sàn 0,3 m vì sai số baro có tương quan (áp động khi bay ngang, trôi nhiệt).
  - Vận tốc đứng GPS: σ = `sAcc`.
  - Optical flow: σ ≈ 0,4 / (`FLOW_VEL_W` × chất lượng).
  - Đứng yên trên đất: vận tốc = 0 (σ 5 cm/s).
- **Hệ số sửa tự co giãn** theo độ bất định hiện tại: vừa mất GPS rồi có lại thì tin GPS nhiều hơn; đang chắc chắn thì một mẫu nhiễu ít tác dụng.
- **Loại mẫu theo thống kê:** GPS / flow lệch quá `EKF_GATE` σ (5) thì loại. Vẫn giữ ngưỡng `NAV_GLITCH_M`, nhánh "vị trí nhảy nhưng Doppler khớp thì vẫn dùng vận tốc", và đặt lại sau 2 s lệch liên tục. Baro lệch quá cổng thì bị cắt bớt, không loại.
- **Báo độ tin của chính ước lượng:** trang Bay → *Độ tin ước lượng*: σ vị trí, vận tốc, độ cao, và độ khớp (NIS) của GPS / baro. NIS ~1 là bình thường; lớn kéo dài nghĩa là cảm biến lệch so với chuyển động đo bằng accel.
- Tham số:
  - `EKF_ACC_SD` (0,5 m/s²): nhiễu gia tốc; trục đứng dùng 0,4 × giá trị này.
  - `EKF_BIAS_SD` (0,03 m/s³): bias accel học nhanh khi đổi đột ngột.
  - `EKF_GATE` (5).
- **Kiểm chứng:**
  - `test/sim_kf.cpp`: khớp bộ Kalman ma trận đầy đủ (sai < 1e-4); nhất quán: sai số thật / σ báo ra (NEES) 0,93, NIS 0,99, học đúng bias.
  - SITL: 14 kịch bản (thêm `gps_poor`: GPS nhiễu + trôi ~2 m trong 20 s), mỗi kịch bản 6 chuỗi nhiễu khác nhau, cả 2 bộ lọc đều đạt hết:

  | Kịch bản (trung bình 6 lần) | Bộ lọc bù | Kalman |
  |---|---|---|
  | Giữ vị trí gió 3 m/s, RMS | 0,138 m | **0,112 m** |
  | Giật góc mục tiêu khi giữ vị trí | 0,39° | **0,21°** |
  | Giữ vị trí gió 8 m/s, RMS | 0,137 m | **0,110 m** |
  | GPS kém 20 s, RMS / giật góc | 0,72 m / 1,85° | **0,27 m / 0,33°** |
  | GPS nhảy 30 m, lệch | 0,38 m | **0,32 m** |
  | Laser mất 2 s khi đánh lái, lệch độ cao | 0,335 m | **0,32 m** |
  | Accel lệch −0,25 g khi nằm đất, nhấc lên | 0,42 m | **0,02 m** (học bias trước khi kịp nhấc) |
  | Hạ RTH vì pin, cách home | 0,235 m | **0,198 m** |

  Lưu ý: so sánh trên 1 chuỗi nhiễu có thể lệch nhiều. Trước khi chạy nhiều chuỗi (`SITL_SEED`), có lúc thấy Kalman tốt hơn hoặc kém hơn tùy may rủi.
- Chưa có: ước lượng tư thế trong cùng bộ lọc (AHRS vẫn riêng), trạng thái gió, độ lệch baro theo GPS (vẫn dùng `ALT_GPS_TAU` bên ngoài), độ cao địa hình cho laser.

### Blackbox không mất khi rút pin / FC khởi động lại giữa trời (04/11/2026)

Lần bay 04/11 máy tắt motor (hoặc rơi đột ngột) cuối chuyến nhưng **không còn log nào**. Có hai lý do:
- **Lưu chậm, header ghi sau cùng.** Bản cũ xóa trước toàn bộ vùng flash cần dùng rồi mới ghi; chuyến ~90 s (~6 MB) mất ~30 s. Rút pin trước đó là mất trắng.
- **FC khởi động lại khi đang bay thì mất cả RAM.** Nguyên nhân có thể là sụt áp (brownout), treo hoặc lỗi; motor tắt, máy rơi, log trong PSRAM mất theo.

Đã sửa:
- **Blackbox lưu theo từng khối (bản ghi BBR4).**
  - Header ghi đầu tiên; mỗi khối 64 KB chỉ được xóa ngay trước khi ghi vào nó; mỗi khối có 1 byte tiến độ. Mất điện lúc nào thì phần đã ghi tới lúc đó vẫn đọc được: web báo "bản lưu dở", giải mã từng bản ghi riêng.
  - **12 s cuối chuyến** (đoạn có sự cố) ghi **trước**, thành bản ghi riêng, mất ~3–4 s; phần đầu ghi sau. Trang Blackbox tự nối hai phần thành một phiên.
- **Báo trạng thái lưu.**
  - LED chớp xanh ngọc và còi tích mỗi giây: đang lưu, **chưa rút pin**.
  - 3 tiếng còi: lưu xong, rút pin được.
- **Bản ghi chuyến bay nhẹ** (`src/flightrec.cpp`).
  - Ghi 10 Hz, giữ 20 s cuối mỗi chuyến: pin V/cell, 4 motor, ga, tư thế, độ cao, vận tốc đứng, chế độ, 16 cờ an toàn, cùng 8 thông báo cuối.
  - Nằm trong **RTC RAM** (4,8 KB): còn nguyên khi CPU khởi động lại (panic, watchdog, phần mềm; brownout còn nếu nguồn không tụt hẳn về 0), chỉ mất khi mất điện hẳn.
  - DISARM thì lưu ngay vào flash (khối 64 KB cuối phân vùng blackbox, 8 ô, ~30 ms), **trước** khi blackbox lưu.
  - Khởi động lại mà RTC còn bản ghi đang ARM: FC lưu flash kèm **lý do khởi động lại** (Brownout / Panic / WDT…) và tóm tắt core dump (task + địa chỉ lỗi). Web báo đỏ "FC KHỞI ĐỘNG LẠI KHI ĐANG BAY", kèm điện áp, motor và độ cao ngay trước lúc đó.
  - Xem ở trang Blackbox → *Bản ghi chuyến bay nhẹ*: đồ thị pin, motor, độ cao, nghiêng; thông báo; gợi ý; nút lưu CSV. API: `/frec`, `/frec?seq=n`.
  - Mất điện hẳn (RTC mất) thì vẫn báo lý do khởi động lại nếu là Brownout / Panic / WDT.
- **Lịch sử thông báo.** FC giữ 40 thông báo cuối. Trang web kết nối sau (ví dụ sau khi hạ cánh) vẫn thấy được thông báo lúc bay: lý do DISARM, cảnh báo pin, va chạm…
- **Ghi lý do DISARM** (`disarmWhy`): công tắc, failsafe, va chạm, chạm đất. Gạt công tắc DISARM khi đang bay thì có cảnh báo đỏ.
- **Không tự tắt motor nhầm khi pin kiệt.** Bộ phát hiện "mất bám lệnh" (gãy cánh / kẹt cành) bỏ qua khi trung bình 4 motor > 80 %: lúc đó máy thiếu lực đẩy, tắt motor là rơi tự do. Gãy cánh thật (một motor 100 %, các motor khác thấp) vẫn phát hiện được.
- **Kiểm chứng:**
  - `test/bb_codec_test.cpp`: tách phần cuối; rút pin khi đang ghi phần cuối, rồi khi đang ghi phần đầu. Giải mã bằng chính trang web, khớp 100 %.
  - `test/frec_test.cpp`: lưu khi DISARM, khởi động lại giữa trời, quay vòng 8 ô, rút pin khi đang lưu, JSON.
  - `test/sim_safety.cpp`: kịch bản pin kiệt không bị tắt motor.
  - SITL 14 kịch bản đạt.

## Quy trình trước chuyến bay đầu tiên

Làm **không lắp cánh quạt** cho tới bước 9.

1. Trang **Thiết lập → Cảm biến**: cả 5 thiết bị xanh, vòng rate ≈ 3200 Hz, vòng góc ≈ 500 Hz, dòng IMU ghi "OK, ngắt DRDY". Nếu ghi "không có INT", kiểm tra dây GPIO14 (vòng lặp sẽ tự chạy ~500 Hz, không nên bay).
2. Nghiêng máy và so với mô hình 3D: nghiêng phải → roll dương, ngóc mũi → pitch dương. Sai thì chỉnh `IMU_ALIGN` / `IMU_FLIP`.
3. Đặt máy đứng yên, kiểm tra `|a|` ≈ 1,000 g (trang Accel). Làm hiệu chuẩn accel 6 mặt, sau đó Level.
4. Hiệu chuẩn la bàn ngoài trời, xa kim loại. Quay mũi về Bắc theo la bàn điện thoại: hướng la bàn ≈ 0°, quay sang Đông ≈ 90°. Sai thì chỉnh `MAG_ALIGN` / `MAG_FLIP` rồi hiệu chuẩn lại.
5. Trang **Bộ thu RC**: gạt từng cần, kiểm tra đúng kênh. Đẩy cần roll sang phải → CH1 tăng; đẩy cần pitch lên trước → CH2 tăng. Ngược thì bật `RC_REV_*`.
6. Đo điện áp pin bằng đồng hồ, nhập vào **Pin & Failsafe → Hiệu chuẩn**.
7. **Động cơ & ESC**: chạy **Trình hướng dẫn sơ đồ motor** (hoặc test từng M1–M4 ở 5–8%), kiểm tra **đúng vị trí và đúng chiều quay** theo hình. Sai chiều thì đảo 2 dây động cơ hoặc đảo chiều trong ESC (BLHeli/Bluejay configurator).
8. Tắt RC (tắt Pocket) khi đang ARM trên bàn (không cánh): FC phải báo FAILSAFE và disarm.
9. Lắp cánh (đúng chiều), giảm `RATE_*_P` và `RATE_*_D` khoảng 30%, bay thử ở Angle, ga thấp, nơi trống. Xem trang **Đồ thị → Rate SP** để chỉnh PID.

## Những điểm cần xác minh trên phần cứng

Các driver viết theo datasheet nhưng chưa được chạy trên mạch thật của bạn. Firmware build sạch với Arduino-ESP32 3.x (pioarduino), không có cảnh báo.

- **ICM45686:** firmware tự nhận thứ tự byte của dữ liệu (little/big-endian) khi khởi động bằng cách chọn kiểu cho `|a| ≈ 1 g`, nên máy phải đứng yên lúc bật nguồn. Giá trị cấu hình INT1 (`INT1_CONFIG2 = 0x01`: active-high, pulse, push-pull) nên đối chiếu với datasheet bản bạn có; nếu LOOP < 1500 Hz và trạng thái "không có INT" thì kiểm tra thanh ghi này.
- **QMC5883P:** dùng chuỗi khởi tạo `0x29=0x06`, `0x0B=0x08`, `0x0A=0xCB`. Nếu `|B|` dao động bất thường, đối chiếu thanh ghi CONTROL1 với datasheet.
- **Thang PID** gần giống cảm giác số Betaflight nhưng không tương đương 1:1; giá trị mặc định là điểm bắt đầu, không phải giá trị đã tune.
- **Không hỗ trợ:** bidirectional DShot / RPM filter, dòng điện (không có cảm biến dòng), hàng rào đa giác / điểm tập kết của QGC, đổi waypoint hiện tại từ QGC.
- **Các tính năng 15/10 (an toàn, mission, orbit, cruise, follow, MAVLink, CRSF params, sơ đồ motor, compassmot, bù nhiệt) chỉ mới kiểm chứng bằng mô phỏng và chạy mã trên PC**, chưa bay thật. Thử MISSION lần đầu với 2–3 điểm gần, độ cao thấp, tay sẵn sàng gạt về POSHOLD/ANGLE.
- **CRSF params qua ELRS**: phụ thuộc phiên bản ELRS có chuyển tiếp khung "device parameters" xuống FC hay không; nếu menu không hiện FC thì chỉnh qua web như cũ.
- **Follow-me**: trình duyệt chỉ cho đọc GPS trên trang HTTPS, mà FC phục vụ qua http, nên nút "Gửi GPS điện thoại" thường bị chặn — dùng QGroundControl (hoặc ứng dụng gửi `FOLLOW_TARGET`). QGC chỉ gửi Follow Me cho một số loại firmware; nếu không thấy, cần ứng dụng/script khác.
- **Còi** ở GPIO21: kiểm tra chân này trống trên mạch của bạn, nếu không đổi `BEEP_PIN` (hoặc 0 để tắt).
- **MTF-01P / BMP388 chưa thử trên phần cứng:** driver viết theo tài liệu hãng + kiểm tra bằng gói thật; hướng trục flow không được hãng công bố nên bắt buộc hiệu chuẩn.
- **Tự cất/hạ cánh và AutoTune chưa thử trên phần cứng:** lần đầu thử AUTO ở chỗ trống, cánh tay sẵn sàng tắt ARM; AutoTune ở độ cao 2–3 m, trời lặng gió, có ALTHOLD.
- **Lưu blackbox vào flash** tạm dừng cả hai core khoảng 0,1–0,3 s mỗi khối 64 KB (chỉ khi DISARM): web có thể giật nhẹ, Pocket có thể báo mất link thoáng qua trong vài giây đó. Đã chặn ARM trong lúc lưu.
- **RTH chưa bay thật:** thử lần đầu bằng công tắc ở 30–50 m, độ cao vừa phải, sẵn sàng gạt về ANGLE; chỉ để `FS_ACTION` = 1 sau khi PosHold và RTH bằng công tắc đã ổn.
- WiFi bật trong khi bay: chạy trên core 0 nên không ảnh hưởng vòng lặp bay, nhưng nên dùng chủ yếu khi ở mặt đất.

## Firmware build sẵn

Thư mục `prebuilt/` có sẵn bản build từ mã nguồn này:

- `firmware.factory.bin`: ảnh đầy đủ (bootloader + bảng phân vùng + app), nạp ở địa chỉ `0x0` cho chip mới:
  `esptool.py --chip esp32s3 write_flash 0x0 prebuilt/firmware.factory.bin`
  (hoặc dùng trang web ESP Web Flasher / Espressif Flash Download Tool).
- `firmware.bin`: chỉ phần app, dùng cho OTA qua trang Hệ thống.
