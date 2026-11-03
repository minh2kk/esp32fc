#pragma once
#include <Arduino.h>

// X(name, default, min, max, group, reboot, description)
// Tên tối đa 15 ký tự (giới hạn khóa NVS).
#define PARAM_LIST(X) \
  /* ---- ESC / động cơ ---- */ \
  X(ESC_PROTO,     2,      0, 4,     "Motor",   1, "Giao thức ESC: 0=PWM 400Hz, 1=OneShot125, 2=DShot300, 3=DShot600, 4=PWM đồng bộ (ESC chỉ nhận PWM: phát xung ngay khi có lệnh mới, bớt ~1,25 ms trễ)") \
  X(PWM_RATE,      400,    50, 490,  "Motor",   0, "Tần số xung tối đa cho ESC_PROTO=4 (Hz); luôn giữ khoảng cách > PWM_MAX + 100 µs. ESC máy bay cánh bằng cũ: thử 50–200") \
  X(MOT_IDLE,      0.055,  0, 0.2,   "Motor",   0, "Ga không tải khi đã arm (0..1)") \
  X(MOT_MAX,       1.0,    0.5, 1,   "Motor",   0, "Giới hạn ga tối đa (0..1)") \
  X(PWM_MIN,       1000,   900, 1200,"Motor",   0, "Độ rộng xung tối thiểu (us) cho PWM/OneShot") \
  X(PWM_MAX,       2000,   1800,2100,"Motor",   0, "Độ rộng xung tối đa (us) cho PWM/OneShot") \
  X(MOT_THST_EXPO, 0,      0, 1,     "Motor",   0, "Độ cong lực đẩy theo ga (0 = tuyến tính, cánh thật ~0,5–0,7). Chỉ ảnh hưởng AltHold/bù nghiêng") \
  /* ---- PID rate (vòng trong, core 1) — thang gần giống Betaflight ---- */ \
  X(RATE_RLL_P,    42,     0, 200,   "PID",     0, "Rate Roll P") \
  X(RATE_RLL_I,    70,     0, 200,   "PID",     0, "Rate Roll I") \
  X(RATE_RLL_D,    28,     0, 100,   "PID",     0, "Rate Roll D (D max)") \
  X(RATE_RLL_DMIN, 20,     0, 100,   "PID",     0, "Rate Roll D min (D khi bay êm; >= D để tắt D_min)") \
  X(RATE_RLL_F,    60,     0, 500,   "PID",     0, "Rate Roll feedforward") \
  X(RATE_PIT_P,    46,     0, 200,   "PID",     0, "Rate Pitch P") \
  X(RATE_PIT_I,    75,     0, 200,   "PID",     0, "Rate Pitch I") \
  X(RATE_PIT_D,    32,     0, 100,   "PID",     0, "Rate Pitch D (D max)") \
  X(RATE_PIT_DMIN, 23,     0, 100,   "PID",     0, "Rate Pitch D min") \
  X(RATE_PIT_F,    65,     0, 500,   "PID",     0, "Rate Pitch feedforward") \
  X(RATE_YAW_P,    45,     0, 200,   "PID",     0, "Rate Yaw P") \
  X(RATE_YAW_I,    80,     0, 200,   "PID",     0, "Rate Yaw I") \
  X(RATE_YAW_D,    0,      0, 100,   "PID",     0, "Rate Yaw D") \
  X(RATE_YAW_F,    50,     0, 500,   "PID",     0, "Rate Yaw feedforward") \
  X(PID_I_MAX,     0.3,    0, 0.6,   "PID",     0, "Giới hạn tích phân I (đơn vị ga)") \
  X(PID_MAX,       0.6,    0.1, 1,   "PID",     0, "Giới hạn tổng đầu ra PID mỗi trục") \
  X(ITERM_ROT,     0,      0, 1,     "PID",     0, "Xoay I roll/pitch theo góc yaw đã quay (bay acro xoay yaw nhanh trong gió); treo xoay mũi chậm thì để 0") \
  X(D_MIN_FULL,    4000,   500, 20000,"PID",    0, "Gia tốc góc (deg/s²) để D tăng từ D min lên D max") \
  X(FF_LPF_HZ,     25,     5, 100,   "PID",     0, "Lọc feedforward (Hz)") \
  X(ITERM_RELAX,   1,      0, 1,     "PID",     0, "I-term relax roll/pitch (1 = bật)") \
  X(ITERM_RLX_HZ,  15,     5, 50,    "PID",     0, "I-term relax: tần số cắt (Hz)") \
  X(ITERM_RLX_THR, 40,     10, 200,  "PID",     0, "I-term relax: ngưỡng thay đổi setpoint (deg/s)") \
  X(ANTI_GRAV,     3.5,    0, 10,    "PID",     0, "Anti-gravity: hệ số tăng I khi đổi ga nhanh") \
  X(TPA_RATE,      0.65,   0, 1,     "PID",     0, "TPA: mức giảm PID ở ga tối đa (0..1)") \
  X(TPA_BP,        0.35,   0, 1,     "PID",     0, "TPA: điểm ga bắt đầu giảm (0..1)") \
  X(TPA_MODE,      1,      0, 1,     "PID",     0, "TPA áp dụng cho: 0 = P và D, 1 = chỉ D") \
  /* ---- PID góc (vòng ngoài, core 0) ---- */ \
  X(ANG_P,         6.0,    0, 20,    "Angle",   0, "Angle P: deg/s trên mỗi độ sai lệch") \
  X(ANG_I,         0.5,    0, 5,     "Angle",   0, "Angle I: bù lệch trọng tâm/trim (1/s)") \
  X(ANG_I_MAX,     20,     0, 100,   "Angle",   0, "Giới hạn Angle I (deg/s)") \
  X(ANG_FF,        1.0,    0, 2,     "Angle",   0, "Angle feedforward theo tốc độ thay đổi góc mục tiêu") \
  X(ANG_MAX,       35,     10, 70,   "Angle",   0, "Góc nghiêng tối đa ở Angle/AltHold (độ)") \
  X(ANG_RATE_MAX,  300,    50, 1000, "Angle",   0, "Tốc độ quay tối đa khi tự cân bằng (deg/s)") \
  X(HZN_TRANS,     0.75,   0.1, 1,   "Angle",   0, "Horizon: độ lệch cần (0..1) mà tự cân bằng tắt hẳn") \
  /* ---- Rates cần điều khiển ---- */ \
  X(RC_RATE_RP,    500,    90, 1200, "Rates",   0, "Tốc độ quay roll/pitch tối đa (deg/s)") \
  X(RC_RATE_Y,     350,    90, 1000, "Rates",   0, "Tốc độ quay yaw tối đa (deg/s)") \
  X(RC_EXPO_RP,    0.30,   0, 1,     "Rates",   0, "Expo roll/pitch") \
  X(RC_EXPO_Y,     0.20,   0, 1,     "Rates",   0, "Expo yaw") \
  X(RC_DEADBAND,   5,      0, 50,    "Rates",   0, "Vùng chết cần (us)") \
  /* ---- Bộ lọc / AHRS ---- */ \
  X(IMU_ODR,       1,      0, 1,     "Filter",  1, "Tần số vòng rate: 0 = 1,6 kHz, 1 = 3,2 kHz") \
  X(GYRO_LPF_TYPE, 1,      0, 2,     "Filter",  0, "Kiểu lọc gyro: 0 = PT1, 1 = PT2, 2 = biquad") \
  X(GYRO_LPF_HZ,   120,    20, 500,  "Filter",  0, "Tần số cắt lọc gyro (Hz)") \
  X(GYRO_NOTCH_HZ, 0,      0, 800,   "Filter",  0, "Notch gyro: tần số tâm (Hz), 0 = tắt") \
  X(GYRO_NOTCH_CUT,0,      0, 800,   "Filter",  0, "Notch gyro: tần số cắt dưới (Hz), phải < tâm") \
  X(DYN_NOTCH_CNT, 3,      0, 3,     "Filter",  0, "Notch động (FFT gyro): số notch mỗi trục, 0 = tắt") \
  X(DYN_NOTCH_Q,   3.0,    1, 10,    "Filter",  0, "Notch động: Q (lớn = hẹp, ít trễ hơn nhưng lọc hẹp hơn)") \
  X(DYN_NOTCH_MIN, 100,    40, 300,  "Filter",  0, "Notch động: tần số thấp nhất (Hz)") \
  X(DYN_NOTCH_MAX, 600,    150, 720, "Filter",  0, "Notch động: tần số cao nhất (Hz)") \
  X(DTERM_LPF_TYPE,1,      0, 2,     "Filter",  0, "Kiểu lọc D-term tầng 1: 0 = PT1, 1 = PT2, 2 = biquad") \
  X(DTERM_LPF_HZ,  75,     20, 300,  "Filter",  0, "Lọc D-term tầng 1 (Hz)") \
  X(DTERM_LPF2_HZ, 150,    0, 500,   "Filter",  0, "Lọc D-term tầng 2 PT1 (Hz), 0 = tắt") \
  X(GYRO_LPF_DYN,  0,      0, 500,   "Filter",  0, "Lọc gyro động: tần số cắt ở ga tối đa (Hz); GYRO_LPF_HZ là mức ở idle. 0 = tắt (cố định)") \
  X(DTERM_LPF_DYN, 0,      0, 300,   "Filter",  0, "Lọc D-term động: tần số cắt ở ga tối đa (Hz); DTERM_LPF_HZ là mức ở idle. 0 = tắt") \
  X(ACC_LPF_HZ,    20,     5, 80,    "Filter",  0, "Lọc accel (PT2, Hz) cho AHRS và ước lượng độ cao; giảm nếu rung lớn") \
  X(GYRO_HW_LPF,   1,      0, 3,     "Filter",  1, "Lọc chống chồng phổ trong chip ICM45686 cho gyro: 0 tắt, 1 = ODR/4 (800 Hz ở 3,2 kHz, trễ ~0,2 ms), 2 = ODR/8, 3 = ODR/16") \
  X(ACC_HW_LPF,    2,      0, 3,     "Filter",  1, "Lọc chống chồng phổ trong chip cho accel: 0 tắt, 1 = ODR/4, 2 = ODR/8 (400 Hz ở 3,2 kHz), 3 = ODR/16") \
  X(RC_SMOOTH_HZ,  0,      0, 150,   "Filter",  0, "Làm mượt setpoint từ tay điều khiển (Hz); 0 = tự động theo số gói RC/giây (150 Hz -> 30, 250 -> 50, 500 -> 80)") \
  X(AHRS_KP,       0.8,    0, 10,    "Filter",  0, "Mahony Kp (độ tin accel/mag)") \
  X(AHRS_KI,       0.02,   0, 1,     "Filter",  0, "Mahony Ki") \
  X(AHRS_MAG_KP,   2.0,    0, 10,    "Filter",  0, "Hệ số kéo hướng AHRS về la bàn") \
  /* ---- IMU / hiệu chuẩn ---- */ \
  X(IMU_ALIGN,     0,      0, 3,     "IMU",     0, "Xoay IMU quanh Z: 0=0°, 1=90°, 2=180°, 3=270°") \
  X(IMU_FLIP,      0,      0, 1,     "IMU",     0, "IMU lắp úp ngược (1)") \
  X(ACC_OFS_X,     0,      -1, 1,    "IMU",     0, "Offset accel X (g)") \
  X(ACC_OFS_Y,     0,      -1, 1,    "IMU",     0, "Offset accel Y (g)") \
  X(ACC_OFS_Z,     0,      -1, 1,    "IMU",     0, "Offset accel Z (g)") \
  X(ACC_SCL_X,     1,      0.8, 1.2, "IMU",     0, "Scale accel X") \
  X(ACC_SCL_Y,     1,      0.8, 1.2, "IMU",     0, "Scale accel Y") \
  X(ACC_SCL_Z,     1,      0.8, 1.2, "IMU",     0, "Scale accel Z") \
  X(TRIM_ROLL,     0,      -10, 10,  "IMU",     0, "Trim mặt phẳng roll (độ)") \
  X(TRIM_PITCH,    0,      -10, 10,  "IMU",     0, "Trim mặt phẳng pitch (độ)") \
  /* ---- La bàn ---- */ \
  X(MAG_ENABLE,    1,      0, 1,     "Compass", 0, "Dùng la bàn để hiệu chỉnh hướng") \
  X(MAG_ALIGN,     0,      0, 3,     "Compass", 0, "Xoay la bàn quanh Z: 0..3 x 90°") \
  X(MAG_FLIP,      0,      0, 1,     "Compass", 0, "La bàn lắp úp ngược") \
  X(MAG_OFS_X,     0,      -2, 2,    "Compass", 0, "Hard-iron X (Gauss)") \
  X(MAG_OFS_Y,     0,      -2, 2,    "Compass", 0, "Hard-iron Y (Gauss)") \
  X(MAG_OFS_Z,     0,      -2, 2,    "Compass", 0, "Hard-iron Z (Gauss)") \
  X(MAG_SCL_X,     1,      0.5, 2,   "Compass", 0, "Soft-iron scale X") \
  X(MAG_SCL_Y,     1,      0.5, 2,   "Compass", 0, "Soft-iron scale Y") \
  X(MAG_SCL_Z,     1,      0.5, 2,   "Compass", 0, "Soft-iron scale Z") \
  X(MAG_DECL,      -0.6,   -30, 30,  "Compass", 0, "Độ từ thiên (độ), VN ≈ -0.5..-1, Đức ≈ +4") \
  /* ---- RC ---- */ \
  X(RC_MAP_ROLL,   1,      1, 16,    "RC",      0, "Kênh Roll (AETR: 1)") \
  X(RC_MAP_PITCH,  2,      1, 16,    "RC",      0, "Kênh Pitch (AETR: 2)") \
  X(RC_MAP_THR,    3,      1, 16,    "RC",      0, "Kênh Throttle (AETR: 3)") \
  X(RC_MAP_YAW,    4,      1, 16,    "RC",      0, "Kênh Yaw (AETR: 4)") \
  X(RC_REV_ROLL,   0,      0, 1,     "RC",      0, "Đảo chiều roll") \
  X(RC_REV_PITCH,  0,      0, 1,     "RC",      0, "Đảo chiều pitch") \
  X(RC_REV_YAW,    0,      0, 1,     "RC",      0, "Đảo chiều yaw") \
  /* ---- Chế độ theo dải kênh (kiểu INAV): 0=tắt 1=ARM 2=ANGLE 3=HORIZON 4=ALTHOLD 5=AIRMODE 6=FAILSAFE 7=POSHOLD 8=RTH ---- */ \
  X(MR1_MODE,      1,      0, 16,     "Modes",   0, "Dải 1: chế độ") \
  X(MR1_CH,        5,      1, 16,    "Modes",   0, "Dải 1: kênh RC") \
  X(MR1_LO,        1700,   900, 2100,"Modes",   0, "Dải 1: giới hạn dưới (us)") \
  X(MR1_HI,        2100,   900, 2100,"Modes",   0, "Dải 1: giới hạn trên (us)") \
  X(MR2_MODE,      2,      0, 16,     "Modes",   0, "Dải 2: chế độ") \
  X(MR2_CH,        6,      1, 16,    "Modes",   0, "Dải 2: kênh RC") \
  X(MR2_LO,        900,   900, 2100,"Modes",   0, "Dải 2: giới hạn dưới (us)") \
  X(MR2_HI,        1700,   900, 2100,"Modes",   0, "Dải 2: giới hạn trên (us)") \
  X(MR3_MODE,      4,      0, 16,     "Modes",   0, "Dải 3: chế độ") \
  X(MR3_CH,        6,      1, 16,    "Modes",   0, "Dải 3: kênh RC") \
  X(MR3_LO,        1300,   900, 2100,"Modes",   0, "Dải 3: giới hạn dưới (us)") \
  X(MR3_HI,        1700,   900, 2100,"Modes",   0, "Dải 3: giới hạn trên (us)") \
  X(MR4_MODE,      0,      0, 16,     "Modes",   0, "Dải 4: chế độ") \
  X(MR4_CH,        7,      1, 16,    "Modes",   0, "Dải 4: kênh RC") \
  X(MR4_LO,        1700,   900, 2100,"Modes",   0, "Dải 4: giới hạn dưới (us)") \
  X(MR4_HI,        2100,   900, 2100,"Modes",   0, "Dải 4: giới hạn trên (us)") \
  X(MR5_MODE,      0,      0, 16,     "Modes",   0, "Dải 5: chế độ") \
  X(MR5_CH,        7,      1, 16,    "Modes",   0, "Dải 5: kênh RC") \
  X(MR5_LO,        1700,   900, 2100,"Modes",   0, "Dải 5: giới hạn dưới (us)") \
  X(MR5_HI,        2100,   900, 2100,"Modes",   0, "Dải 5: giới hạn trên (us)") \
  X(MR6_MODE,      0,      0, 16,     "Modes",   0, "Dải 6: chế độ") \
  X(MR6_CH,        8,      1, 16,    "Modes",   0, "Dải 6: kênh RC") \
  X(MR6_LO,        1700,   900, 2100,"Modes",   0, "Dải 6: giới hạn dưới (us)") \
  X(MR6_HI,        2100,   900, 2100,"Modes",   0, "Dải 6: giới hạn trên (us)") \
  X(MR7_MODE,      0,      0, 16,     "Modes",   0, "Dải 7: chế độ") \
  X(MR7_CH,        8,      1, 16,    "Modes",   0, "Dải 7: kênh RC") \
  X(MR7_LO,        1700,   900, 2100,"Modes",   0, "Dải 7: giới hạn dưới (us)") \
  X(MR7_HI,        2100,   900, 2100,"Modes",   0, "Dải 7: giới hạn trên (us)") \
  X(MR8_MODE,      0,      0, 16,     "Modes",   0, "Dải 8: chế độ") \
  X(MR8_CH,        9,      1, 16,    "Modes",   0, "Dải 8: kênh RC") \
  X(MR8_LO,        1700,   900, 2100,"Modes",   0, "Dải 8: giới hạn dưới (us)") \
  X(MR8_HI,        2100,   900, 2100,"Modes",   0, "Dải 8: giới hạn trên (us)") \
  /* ---- Failsafe / arming ---- */ \
  X(FS_TIMEOUT,    500,    100, 3000,"Failsafe",0, "Mất tín hiệu sau (ms)") \
  X(FS_THR,        0.35,   0, 0.8,   "Failsafe",0, "Ga khi hạ cánh failsafe (0..1)") \
  X(FS_LAND_TIME,  6,      0, 30,    "Failsafe",0, "Thời gian hạ cánh failsafe trước khi disarm (s)") \
  X(FS_DESCENT,    0.7,    0, 3,     "Failsafe",0, "Tốc độ hạ khi failsafe có baro (m/s); 0 = dùng ga cố định FS_THR") \
  X(FS_DESC_MAXT,  90,     10, 300,  "Failsafe",0, "Thời gian hạ tối đa khi failsafe có baro (s), hết giờ thì DISARM") \
  X(FS_ACTION,     0,      0, 1,     "Failsafe",0, "Hành động khi mất sóng: 0 = hạ tại chỗ, 1 = RTH (nếu GPS + home + la bàn đạt, không thì hạ tại chỗ)") \
  X(LAND_DISARM,   1,      0, 2,     "Failsafe",0, "Tự DISARM khi chạm đất: 0 tắt, 1 khi AltHold/failsafe hạ, 2 cả khi ga tay ở đáy") \
  X(ARM_MAX_ANG,   25,     5, 180,   "Failsafe",0, "Góc nghiêng tối đa cho phép arm (độ)") \
  X(ARM_THR_MAX,   1050,   1000,1200,"Failsafe",0, "Ga tối đa khi arm (us)") \
  /* ---- Pin ---- */ \
  X(BATT_SCALE,    4.3,    1, 20,    "Battery", 0, "Hệ số cầu chia áp (3,3k/1k = 4,3)") \
  X(BATT_CELLS,    0,      0, 6,     "Battery", 0, "Số cell (0 = tự nhận)") \
  X(BATT_WARN,     3.5,    3.0, 4.0, "Battery", 0, "Ngưỡng cảnh báo mỗi cell (V)") \
  X(BATT_CRIT,     3.3,    2.8, 3.8, "Battery", 0, "Ngưỡng nguy hiểm mỗi cell (V)") \
  X(BATT_COMP,     1,      0, 1,     "Battery", 0, "Bù điện áp pin: nhân ga + PID theo 3,9 V/cell ÷ điện áp (lọc 0,5 Hz) -> lực đẩy, cảm giác PID như nhau từ đầu tới cuối pin") \
  /* ---- AltHold ---- */ \
  X(ALT_HOVER,     0.40,   0.15, 0.8,"AltHold", 0, "Ga treo (0..1); tự cập nhật nếu ALT_HOVER_LRN = 1") \
  X(ALT_HOVER_LRN, 1,      0, 1,     "AltHold", 0, "Tự học ga treo khi bay Angle ổn định, lưu khi DISARM") \
  X(THR_TILT_COMP, 1,      0, 1,     "AltHold", 0, "Bù ga khi nghiêng (Angle/Horizon/AltHold) để không tụt độ cao") \
  X(ALT_P,         1.2,    0, 5,     "AltHold", 0, "P độ cao -> vận tốc (1/s)") \
  X(VEL_P,         0.12,   0, 1,     "AltHold", 0, "P vận tốc -> ga") \
  X(VEL_I,         0.06,   0, 1,     "AltHold", 0, "I vận tốc -> ga") \
  X(ALT_CLIMB_MAX, 2.0,    0.5, 5,   "AltHold", 0, "Tốc độ leo tối đa (m/s)") \
  X(ALT_DESC_MAX,  1.2,    0.3, 3,   "AltHold", 0, "Tốc độ hạ tối đa (m/s); hạ nhanh hơn ~1,5 m/s rơi vào luồng xoáy của chính cánh quạt -> lắc, nhấp nhô") \
  X(ALT_CLIMB_ACC, 2.0,    0, 6,     "AltHold", 0, "Gia tốc tối đa khi đổi tốc độ leo/hạ (m/s²): gạt cần ga không làm giật ga; 0 = tắt") \
  X(ALT_DEADBAND,  0.07,   0.02, 0.2,"AltHold", 0, "Vùng giữ độ cao quanh vị trí cần ga lúc bật (0..1)") \
  X(BARO_LPF_HZ,   4,      0.5, 20,  "AltHold", 0, "Lọc baro chỉ để HIỂN THỊ (Hz); bộ ước lượng dùng baro gốc và tự bù trễ") \
  X(BARO_IIR,      4,      1, 16,    "AltHold", 1, "Bộ lọc IIR trong BMP280: 1 tắt, 2, 4, 8, 16. Lớn = ít nhiễu nhưng trễ (x16 ≈ 0,6 s); FC tự bù trễ theo giá trị này") \
  X(ALT_MAX,       50,     0, 500,   "AltHold", 0, "Trần độ cao so với điểm ARM (m) trong AltHold/failsafe; 0 = tắt") \
  X(ALT_EST_W,     0.5,    0.2, 3,   "AltHold", 0, "Độ tin baro trong ước lượng độ cao (rad/s): nhỏ = accel lo nhiều hơn, ít nhấp nhô, sửa trôi chậm hơn") \
  X(ALT_ACC_P,     0.04,   0, 0.2,   "AltHold", 0, "Vòng gia tốc đứng (ga trên m/s²): phản ứng ngay khi lực đẩy đổi (gió, pin, ga treo lệch); 0 = tắt") \
  X(ALT_ACC_I,     0,      0, 1,     "AltHold", 0, "I vòng gia tốc đứng (thường để 0, VEL_I đã bù ga treo)") \
  X(ALT_GPS_TAU,   30,     0, 300,   "AltHold", 0, "Chống trôi baro bằng độ cao GPS: hằng số thời gian (s); 0 = tắt") \
  X(ALT_GPS_VACC,  4.0,    1, 15,    "AltHold", 0, "Chỉ dùng độ cao GPS khi sai số độ cao GPS <= (m)") \
  X(ALT_GPS_VZ,    1.5,    0, 5,     "AltHold", 0, "Độ tin vận tốc đứng GPS Doppler (1/s), 0 = tắt; dùng khi >= 8 vệ tinh, bù trễ GPS_DELAY_MS") \
  /* ---- Giữ vị trí GPS ---- */ \
  X(NAV_POS_P,     1.0,    0.2, 3,   "Nav",     0, "P vị trí -> vận tốc (1/s)") \
  X(NAV_VEL_P,     3.0,    0.5, 8,   "Nav",     0, "P vận tốc -> gia tốc (1/s)") \
  X(NAV_VEL_I,     1.0,    0, 4,     "Nav",     0, "I vận tốc (bù gió)") \
  X(NAV_VEL_IMAX,  2.0,    0, 5,     "Nav",     0, "Giới hạn I vận tốc (m/s²) — đủ bù gió khoảng 10 m/s") \
  X(NAV_MAX_SPEED, 5.0,    1, 15,    "Nav",     0, "Tốc độ ngang tối đa khi gạt cần (m/s)") \
  X(NAV_ACCEL,     3.0,    0.5, 6,   "Nav",     0, "Gia tốc / phanh tối đa (m/s²)") \
  X(NAV_MAX_BANK,  25,     10, 45,   "Nav",     0, "Góc nghiêng tối đa khi giữ vị trí (độ), không vượt ANG_MAX") \
  X(NAV_STICK_DB,  0.10,   0.02, 0.3,"Nav",     0, "Vùng chết cần roll/pitch khi giữ vị trí (0..1)") \
  X(NAV_OUT_HZ,    3,      0, 20,    "Nav",     0, "Lọc góc nghiêng do giữ vị trí ra (Hz): chống giật / rung theo nhịp GPS 10 Hz; 0 = tắt") \
  X(NAV_MIN_SATS,  7,      5, 15,    "Nav",     0, "Số vệ tinh tối thiểu để giữ vị trí") \
  X(NAV_MAX_HACC,  3.0,    1, 10,    "Nav",     0, "Sai số vị trí GPS tối đa (m) để giữ vị trí") \
  X(GPS_DELAY_MS,  100,    0, 300,   "Nav",     0, "Trễ GPS (ms) để bù trong ước lượng") \
  X(NAV_EST_POS_W, 1.0,    0.1, 5,   "Nav",     0, "Ước lượng: độ tin vị trí GPS (1/s)") \
  X(NAV_EST_VEL_W, 3.0,    0.2, 10,  "Nav",     0, "Ước lượng: độ tin vận tốc GPS (1/s)") \
  X(NAV_GLITCH_M,  20,     5, 100,   "Nav",     0, "Bước nhảy GPS lớn hơn (m) bị loại") \
  X(EKF_ENABLE,    1,      0, 1,     "Nav",     0, "Ước lượng vị trí / độ cao: 1 = bộ lọc Kalman (độ tin theo sai số cảm biến, loại mẫu theo thống kê), 0 = bộ lọc bù cũ") \
  X(EKF_ACC_SD,    0.5,    0.05, 5,  "Nav",     0, "Kalman: nhiễu gia tốc (m/s²) — lớn = tin cảm biến ngoài (GPS, baro) hơn, nhỏ = tin accel hơn") \
  X(EKF_BIAS_SD,   0.03,   0.001, 0.5,"Nav",    0, "Kalman: tốc độ trôi bias accel (m/s³); lớn = học nhanh khi bias đổi đột ngột (rung, nhiệt)") \
  X(EKF_GATE,      5,      2, 20,    "Nav",     0, "Kalman: loại mẫu GPS / flow lệch quá bao nhiêu σ (baro: cắt bớt thay vì loại)") \
  /* ---- Cảm biến khoảng cách ToF + optical flow (MTF-01P) ---- */ \
  X(MTF_BAUD,      0,      0, 921600,"Range",   1, "Baud UART MTF-01P: 0 = tự dò (115200, 921600, 460800, 230400, 57600, 38400)") \
  X(MTF_HB,        1,      0, 1,     "Range",   0, "Gửi heartbeat MicoLink khi chưa có dữ liệu (module ở chế độ AUTO tự chuyển sang MicoLink)") \
  X(RF_ENABLE,     1,      0, 1,     "Range",   0, "Dùng cảm biến khoảng cách ToF cho độ cao sát đất") \
  X(RF_MAX,        6,      1, 12,    "Range",   0, "Khoảng cách ToF tối đa còn tin (m); mặt tối / nắng gắt nên giảm") \
  X(RF_HOLD_ALT,   4,      0.5, 10,  "Range",   0, "AltHold dùng ToF khi thấp hơn độ cao này (m), cao hơn thì dùng baro; chuyển không giật") \
  X(RF_W,          3,      0.5, 8,   "Range",   0, "Độ tin ToF trong ước lượng độ cao (rad/s); lớn = bám ToF chặt hơn") \
  X(RF_TILT_MAX,   35,     10, 60,   "Range",   0, "Bỏ mẫu ToF khi nghiêng hơn (độ)") \
  X(FLOW_ENABLE,   1,      0, 1,     "Range",   0, "Dùng optical flow cho vận tốc ngang (giữ vị trí không cần GPS, trong nhà)") \
  X(FLOW_QMIN,     20,     0, 255,   "Range",   0, "Chất lượng flow tối thiểu (0..255)") \
  X(FLOW_IGN_ST,   0,      0, 1,     "Range",   0, "Bỏ qua cờ trạng thái flow của cảm biến, chỉ xét chất lượng >= FLOW_QMIN (khi cảm biến luôn báo trạng thái 0 dù flow tốt)") \
  X(FLOW_MAX_ALT,  4,      0.5, 10,  "Range",   0, "Dùng flow khi thấp hơn (m, theo ToF)") \
  X(FLOW_VEL_W,    4,      0.5, 15,  "Range",   0, "Độ tin vận tốc flow trong ước lượng vị trí (1/s)") \
  X(FLOW_MXX,      0,      -500, 500,"Range",   0, "Hiệu chuẩn flow: roll <- X (tự tính khi hiệu chuẩn)") \
  X(FLOW_MXY,      0,      -500, 500,"Range",   0, "Hiệu chuẩn flow: roll <- Y") \
  X(FLOW_MYX,      0,      -500, 500,"Range",   0, "Hiệu chuẩn flow: pitch <- X") \
  X(FLOW_MYY,      0,      -500, 500,"Range",   0, "Hiệu chuẩn flow: pitch <- Y") \
  X(FLOW_DELAY_MS, 10,     0, 60,    "Range",   0, "Trễ flow so với gyro (ms, tự đo khi hiệu chuẩn)") \
  X(FLOW_CAL_UNIT, 0,      0, 9,     "Range",   0, "Đơn vị flow lúc hiệu chuẩn (0 = chưa hiệu chuẩn; tự đặt)") \
  /* ---- Tự cất / hạ cánh (công tắc AUTO) ---- */ \
  X(TKOF_ALT,      1.0,    0.3, 10,  "Auto",    0, "Độ cao tự cất cánh so với mặt đất (m)") \
  X(TKOF_SPD,      0.6,    0.2, 2,   "Auto",    0, "Tốc độ leo tối đa khi tự cất cánh (m/s)") \
  X(TKOF_SPOOL,    1.0,    0.3, 3,   "Auto",    0, "Thời gian tăng ga từ không tải tới gần ga treo (s)") \
  X(LAND_SPD,      0.8,    0.2, 2,   "Auto",    0, "Tốc độ tự hạ khi còn cao (m/s)") \
  X(LAND_SLOW,     0.3,    0.1, 1,   "Auto",    0, "Tốc độ tự hạ đoạn gần đất (m/s)") \
  X(LAND_SLOW_ALT, 1.5,    0.5, 5,   "Auto",    0, "Bắt đầu hạ chậm dưới độ cao này (m; laser, không có thì baro + 1 m)") \
  X(LAND_FIN_SPD,  0.2,    0.05, 0.5,"Auto",    0, "Tốc độ chạm đất (m/s, chỉ khi có laser)") \
  X(LAND_FIN_ALT,  0.35,   0.1, 1,   "Auto",    0, "Độ cao bắt đầu chạm đất chậm (m, theo laser)") \
  /* ---- AutoTune PID (công tắc AUTOTUNE) ---- */ \
  X(AT_AGGR,       0.5,    0, 1,     "AutoTune",0, "Độ gắt: 0 = êm, ít vọt lố, dự trữ ổn định lớn; 1 = nhanh, bám lệnh gắt") \
  X(AT_RATE,       60,     20, 150,  "AutoTune",0, "Tốc độ quay RMS khi kích thích (deg/s); yaw dùng một nửa. Gió mạnh/nhiễu: tăng") \
  X(AT_FF,         0.6,    0, 1.2,   "AutoTune",0, "Feedforward = AT_FF × mức lý tưởng (1/A); 0 = giữ FF hiện tại") \
  X(AT_DMAX,       60,     10, 100,  "AutoTune",0, "D tối đa AutoTune được đặt (motor nóng / rung: giảm)") \
  /* ---- An toàn ---- */ \
  X(CRASH_DISARM,  1,      0, 1,     "Safety",  0, "Tự DISARM khi phát hiện va chạm (va mạnh rồi nằm im), lật ngửa > 1 s, hoặc mất bám lệnh (gãy cánh)") \
  X(CRASH_G,       4,      2, 16,    "Safety",  0, "Ngưỡng gia tốc (đã lọc) coi là va chạm (g)") \
  X(YAW_SPIN_THR,  1200,   0, 1900,  "Safety",  0, "Xoáy yaw: quá tốc độ này (deg/s) thì bỏ lệnh, dồn lực dừng xoay; 0 = tắt") \
  X(MOT_FAIL_ACT,  1,      0, 1,     "Safety",  0, "Nghi motor/ESC/cánh hỏng (1 motor chạy 100% mà máy vẫn lệch): 0 = chỉ báo, 1 = hạ cánh") \
  X(BATT_FS_ACT,   1,      0, 2,     "Safety",  0, "Pin dưới BATT_CRIT liên tục 3 s khi bay: 0 = chỉ báo, 1 = RTH (không được thì hạ), 2 = hạ tại chỗ") \
  X(BATT_RTH_RES,  1,      0, 1,     "Safety",  0, "RTH sớm khi ước lượng pin chỉ còn đủ bay về (theo độ dốc điện áp và khoảng cách)") \
  X(FENCE_RADIUS,  0,      0, 5000,  "Safety",  0, "Hàng rào ảo: bán kính tối đa từ home (m), 0 = tắt") \
  X(FENCE_ALT,     0,      0, 500,   "Safety",  0, "Hàng rào ảo: độ cao tối đa (m), 0 = tắt") \
  X(FENCE_ACT,     1,      0, 2,     "Safety",  0, "Vượt hàng rào: 0 = chỉ báo, 1 = RTH, 2 = hạ tại chỗ") \
  X(BEEP_EN,       1,      0, 1,     "Safety",  0, "Còi báo: ARM/DISARM, pin yếu, mất sóng, tìm máy") \
  X(BEEP_PIN,      21,     0, 48,    "Safety",  1, "Chân còi (còi chủ động qua transistor, mức cao = kêu); 0 = không dùng") \
  X(LED_PIN,       2,      0, 48,    "LED",     1, "Chân DATA dải LED WS2812B (qua SPI3 + DMA, không dùng RMT của ESC); 0 = không dùng") \
  X(LED_COUNT,     0,      0, 64,    "LED",     0, "Số LED trên dải (0 = tắt hẳn, không tốn CPU)") \
  X(LED_BRIGHT,    30,     0, 100,   "LED",     0, "Độ sáng (%), đã hiệu chỉnh gamma") \
  X(LED_MODE,      1,      0, 3,     "LED",     0, "0 tắt, 1 màu tự đặt + cảnh báo, 2 màu theo trạng thái bay, 3 chỉ màu tự đặt") \
  X(LED_FX,        0,      0, 3,     "LED",     0, "Hiệu ứng cho màu tự đặt: 0 tĩnh, 1 thở, 2 chạy, 3 cầu vồng") \
  X(LED_FX_SPD,    1,      0.1, 5,   "LED",     0, "Tốc độ hiệu ứng (lần/giây)") \
  X(LED_MAX_MA,    1500,   100, 5000,"LED",     0, "Giới hạn dòng ước tính của dải LED (mA): vượt thì tự giảm sáng") \
  /* ---- Lọc / mixer bổ sung ---- */ \
  X(THR_NOTCH,     1,      0, 1,     "Filter",  0, "Notch theo ga: học quan hệ tần số rung motor ~ ga từ FFT, bám tức thì khi đổi ga") \
  X(THR_NOTCH_Q,   4,      1, 10,    "Filter",  0, "Q của notch theo ga") \
  X(THR_LIN_PID,   1,      0, 1,     "PID",     0, "Tuyến tính hóa lực đẩy cho PID theo MOT_THST_EXPO: độ nhạy như nhau ở ga thấp/cao") \
  X(MIX_YAW_MIN,   0.2,    0, 0.5,   "PID",     0, "Mixer bão hòa: roll/pitch được ưu tiên, yaw dùng phần dư nhưng luôn giữ ít nhất tỉ lệ này của lệnh yaw (0 = roll/pitch tuyệt đối, 0,5 = yaw được nhiều hơn)") \
  /* ---- La bàn bổ sung ---- */ \
  X(MAG_SI_XY,     0,      -1, 1,    "Compass", 0, "Soft-iron (ellipsoid) XY — tự tính khi hiệu chuẩn") \
  X(MAG_SI_XZ,     0,      -1, 1,    "Compass", 0, "Soft-iron XZ") \
  X(MAG_SI_YZ,     0,      -1, 1,    "Compass", 0, "Soft-iron YZ") \
  X(MAG_MOT_X,     0,      -2, 2,    "Compass", 0, "Nhiễu motor lên la bàn X (Gauss ở ga 100%) — đo bằng compassmot") \
  X(MAG_MOT_Y,     0,      -2, 2,    "Compass", 0, "Nhiễu motor lên la bàn Y") \
  X(MAG_MOT_Z,     0,      -2, 2,    "Compass", 0, "Nhiễu motor lên la bàn Z") \
  /* ---- Bù nhiệt ---- */ \
  X(TC_LEARN,      1,      0, 1,     "IMU",     0, "Tự học hệ số nhiệt gyro/baro khi máy nằm yên chưa ARM (lưu khi đủ dải nhiệt >= 4 °C)") \
  X(GYRO_TC_X,     0,      -0.5, 0.5,"IMU",     0, "Trôi gyro X theo nhiệt (dps/°C)") \
  X(GYRO_TC_Y,     0,      -0.5, 0.5,"IMU",     0, "Trôi gyro Y theo nhiệt (dps/°C)") \
  X(GYRO_TC_Z,     0,      -0.5, 0.5,"IMU",     0, "Trôi gyro Z theo nhiệt (dps/°C)") \
  X(BARO_TC,       0,      -2, 2,    "AltHold", 0, "Trôi baro theo nhiệt baro (m/°C), tự học khi nằm yên") \
  X(AHRS_GPS_ACC,  1,      0, 1,     "AHRS",    0, "Trừ gia tốc chuyển động (tính từ vận tốc GPS) khỏi accel trước khi AHRS dùng: góc không lệch khi tăng tốc / rẽ") \
  /* ---- Mission / orbit / follow ---- */ \
  X(WP_RADIUS,     2,      0.5, 20,  "Mission", 0, "Coi là tới waypoint khi cách < (m)") \
  X(WP_SPEED,      4,      0.5, 12,  "Mission", 0, "Tốc độ bay giữa các waypoint (m/s)") \
  X(MIS_END,       1,      0, 2,     "Mission", 0, "Hết mission: 0 = treo tại waypoint cuối, 1 = RTH, 2 = hạ cánh") \
  X(ORBIT_RADIUS,  5,      2, 100,   "Mission", 0, "Bán kính bay vòng (m); tâm = điểm trước mũi lúc bật") \
  X(ORBIT_SPEED,   2,      0.5, 10,  "Mission", 0, "Tốc độ bay vòng (m/s); cần roll đổi tốc độ, cần pitch đổi bán kính") \
  X(CRUISE_SPD,    5,      1, 15,    "Mission", 0, "Tốc độ tối đa chế độ CRUISE (m/s), cần pitch đặt tốc độ, thả cần vẫn giữ") \
  X(FOLLOW_DIST,   6,      2, 50,    "Mission", 0, "Follow-me: khoảng cách sau người (m)") \
  X(FOLLOW_ALT,    5,      2, 50,    "Mission", 0, "Follow-me: độ cao (m so với home)") \
  X(RTH_ALT_MODE,  0,      0, 1,     "RTH",     0, "Độ cao bay về: 0 = cố định RTH_ALT, 1 = theo khoảng cách (RTH_ALT_K × m, kẹp RTH_ALT_MIN..RTH_ALT)") \
  X(RTH_ALT_K,     0.3,    0.05, 2,  "RTH",     0, "Độ cao bay về theo khoảng cách (m độ cao mỗi m khoảng cách)") \
  X(RTH_BATT_ALT,  10,     0, 100,   "RTH",     0, "RTH vì pin yếu: chỉ leo tới độ cao này (m), đang cao hơn thì giữ; 0 = leo như RTH thường") \
  X(RTH_ALT_MIN,   8,      2, 100,   "RTH",     0, "Độ cao bay về tối thiểu khi RTH_ALT_MODE = 1 (m)") \
  /* ---- Kết nối ---- */ \
  X(MAV_ENABLE,    1,      0, 1,     "System",  0, "MAVLink qua WiFi UDP 14550 (QGroundControl / Mission Planner)") \
  X(MAV_RATE,      10,     1, 25,    "System",  0, "Tần số gửi tư thế MAVLink (Hz)") \
  X(CRSF_CELL_V,   1,      0, 1,     "System",  0, "Telemetry pin về tay điều khiển: 0 = điện áp cả pin, 1 = điện áp trung bình mỗi cell (RxBt ~3,7–4,2 V)") \
  X(CRSF_FM_INFO,  2,      0, 2,     "System",  0, "Chuỗi chế độ bay (FM) gửi về tay: 0 chỉ chế độ, 1 + khoảng cách / hướng về home, 2 + xen kẽ thời gian pin còn lại") \
  X(CRSF_PARAMS,   1,      0, 1,     "System",  0, "Cho chỉnh PID/rates từ tay điều khiển (CRSF device parameters)") \
  X(MOT_MAP1,      1,      1, 4,     "Motor",   0, "Vị trí trước-trái (M1) lấy từ cổng ESC số") \
  X(MOT_MAP2,      2,      1, 4,     "Motor",   0, "Vị trí trước-phải (M2) lấy từ cổng ESC số") \
  X(MOT_MAP3,      3,      1, 4,     "Motor",   0, "Vị trí sau-phải (M3) lấy từ cổng ESC số") \
  X(MOT_YAW_REV,   0,      0, 1,     "Motor",   0, "1 = cánh quay ngược chiều mặc định (props-out: M1 CW, M2 CCW, M3 CW, M4 CCW) — đảo lệnh yaw") \
  X(MOT_MAP4,      4,      1, 4,     "Motor",   0, "Vị trí sau-trái (M4) lấy từ cổng ESC số") \
  /* ---- RTH (bay về home) ---- */ \
  X(RTH_ALT,       20,     2, 120,   "RTH",     0, "Độ cao bay về tối thiểu (m so với điểm ARM); đang cao hơn thì giữ nguyên") \
  X(RTH_CLIMB_SPD, 2.0,    0.5, 5,   "RTH",     0, "Tốc độ leo khi RTH (m/s)") \
  X(RTH_CLIMB_FIRST,1,     0, 1,     "RTH",     0, "Leo đủ RTH_ALT rồi mới bay về (1) hay vừa leo vừa bay (0)") \
  X(RTH_SPEED,     5,      1, 15,    "RTH",     0, "Tốc độ bay về (m/s)") \
  X(RTH_MIN_DIST,  5,      1, 50,    "RTH",     0, "Gần home hơn (m) thì hạ cánh luôn, không leo") \
  X(RTH_LOIT_T,    3,      0, 30,    "RTH",     0, "Thời gian chờ trên home trước khi hạ (s)") \
  X(RTH_LAND_SPD,  0.8,    0.2, 3,   "RTH",     0, "Tốc độ hạ khi còn cao (m/s)") \
  X(RTH_LAND_SLOW, 0.4,    0.1, 1.5, "RTH",     0, "Tốc độ hạ đoạn cuối (m/s)") \
  X(RTH_SLOW_ALT,  4,      1, 20,    "RTH",     0, "Độ cao bắt đầu hạ chậm (m)") \
  X(RTH_YAW,       1,      0, 1,     "RTH",     0, "Quay mũi về hướng home khi bay về (1)") \
  X(RTH_ABORT_M,   25,     10, 200,  "RTH",     0, "Hủy RTH nếu xa home hơn khoảng cách gần nhất đã đạt + (m) — chống bay mất do la bàn sai") \
  /* ---- Blackbox ---- */ \
  X(BB_RATE,       2,      0, 16,    "Blackbox",0, "Ghi blackbox mỗi N vòng rate: 0 tắt, 1 = 3,2 kHz, 2 = 1,6 kHz, 4 = 800 Hz, 8 = 400 Hz") \
  X(BB_SAVE,       1,      0, 1,     "Blackbox",0, "Tự lưu log vào flash sau khi DISARM (giữ được khi rút pin)") \
  /* ---- Hệ thống ---- */ \
  X(TLM_RATE,      20,     2, 50,    "System",  0, "Tần số gửi telemetry lên web (Hz)") \
  X(WIFI_CH,       6,      1, 13,    "System",  1, "Kênh WiFi khi phát AP (1, 6, 11 ít chồng lấn nhất)") \
  X(WIFI_TX_DBM,   15,     8, 20,    "System",  1, "Công suất phát WiFi (dBm); thấp hơn giúp mạch nguồn yếu ổn định") \
  X(GPS_ENABLE,    1,      0, 1,     "System",  1, "Bật GPS")

enum ParamId : uint16_t {
#define X(n, d, mn, mx, g, rb, desc) PRM_##n,
  PARAM_LIST(X)
#undef X
  PARAM_COUNT
};

struct ParamDef { const char* name; float def, min, max; const char* group; uint8_t reboot; const char* desc; };

extern const ParamDef PARAM_DEFS[PARAM_COUNT];
extern float P[PARAM_COUNT];

#define PRM(n) (P[PRM_##n])

void paramsBegin();
void paramsSave();
// Lưu an toàn: đang ARM thì HOÃN tới khi DISARM. Ghi flash (NVS) khiến IDF dừng cả 2 core hàng chục ms
// (cache tắt trong lúc ghi) -> PID đứng, motor giữ giá trị cũ. Trả về true nếu đã lưu ngay.
bool paramsSaveSafe();
void paramsService();               // gọi định kỳ ở task hệ thống: thực hiện lần lưu đã hoãn
void paramsResetDefaults();
int  paramFind(const char* name);
bool paramSet(int idx, float v);   // clamp min/max, trả về true nếu hợp lệ

// Cấu hình WiFi (chuỗi)
struct WifiCfg { uint8_t mode; char ssid[33]; char pass[65]; char apSsid[33]; char apPass[65]; };
extern WifiCfg gWifi;
void wifiCfgSave();
