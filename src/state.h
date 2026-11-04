#pragma once
#include <Arduino.h>

struct Vec3 { float x = 0, y = 0, z = 0; };

enum FlightMode : uint8_t { MODE_ACRO = 0, MODE_ANGLE = 1, MODE_ALTHOLD = 2, MODE_HORIZON = 3, MODE_POSHOLD = 4, MODE_RTH = 5, MODE_AUTO = 6, MODE_MISSION = 7 };

// Chế độ kích hoạt theo dải kênh (kiểu INAV) — số thứ tự khớp tham số MRx_MODE
enum BoxId : uint8_t { BOX_NONE = 0, BOX_ARM = 1, BOX_ANGLE = 2, BOX_HORIZON = 3, BOX_ALTHOLD = 4, BOX_AIRMODE = 5, BOX_FAILSAFE = 6, BOX_POSHOLD = 7, BOX_RTH = 8, BOX_AUTO = 9, BOX_ATUNE = 10, BOX_MISSION = 11, BOX_ORBIT = 12,
                     BOX_CRUISE = 13, BOX_HEADLESS = 14, BOX_FOLLOW = 15, BOX_BEEPER = 16, BOX_COUNT };
#define BOXBIT(b) (1u << (b))

// Lý do chặn arm (bitmask) — hiển thị trên web như Betaflight
enum ArmBlock : uint32_t {
  AB_NO_RC        = 1u << 0,
  AB_THROTTLE     = 1u << 1,
  AB_ANGLE        = 1u << 2,
  AB_GYRO_CAL     = 1u << 3,
  AB_IMU          = 1u << 4,
  AB_FAILSAFE     = 1u << 5,
  AB_BATT_CRIT    = 1u << 6,
  AB_MOTOR_TEST   = 1u << 7,
  AB_CALIBRATING  = 1u << 8,
  AB_ARM_SWITCH   = 1u << 9,   // công tắc đang bật lúc khởi động/sau failsafe
  AB_BOOT         = 1u << 10,
  AB_BLACKBOX     = 1u << 11,  // đang lưu blackbox vào flash
};

enum CalMode : uint8_t { CAL_NONE = 0, CAL_GYRO, CAL_LEVEL, CAL_ACC6, CAL_MAG, CAL_ESC, CAL_COMPMOT };

struct ImuData {
  bool ok = false;
  Vec3 gyro;        // deg/s, thân FLU sau căn trục + bù bias, đã lọc
  Vec3 acc;         // g, thân FLU sau hiệu chuẩn
  Vec3 accRaw;      // g, sau căn trục, chưa hiệu chuẩn (dùng cho cal 6 mặt)
  float tempC = 0;
  uint32_t samples = 0;
  bool littleEndian = true;
};

struct AttData { float roll = 0, pitch = 0, yaw = 0, heading = 0; }; // độ, quy ước hàng không

struct BaroData { bool ok = false; float pressPa = 0, tempC = 0, altRaw = 0, alt = 0; float groundAlt = 0; uint32_t updates = 0;
                  float altFast = 0;     // độ cao so với mốc 0, CHƯA lọc thêm (đầu ra IIR của chip) — cho bộ ước lượng
                  float dtAvg = 0.04f; };  // chu kỳ mẫu baro trung bình (s)

struct MagData {
  bool ok = false; Vec3 raw; Vec3 cal; float heading = 0; uint32_t updates = 0;
  volatile bool mismatch = false;   // la bàn quay ngược chiều gyro
  float yawRatio = 0;               // (độ đổi hướng la bàn) / (độ quay theo gyro) ở lần xoay gần nhất; ≈ +1 là đúng
};

struct GpsData {
  bool ok = false; bool fix = false; uint8_t sats = 0;
  double lat = 0, lon = 0; float alt = 0, speed = 0, course = 0, hdop = 99;
  uint32_t baud = 0; uint8_t fixType = 0;
  float velD = 0, vAcc = 99; uint32_t pvtMs = 0;   // vận tốc đứng (m/s, dương = xuống) từ UBX NAV-PVT
  float velN = 0, velE = 0, hAcc = 99, sAcc = 99;  // vận tốc ngang (m/s), sai số vị trí/vận tốc ước lượng (m, m/s)
  bool velValid = false;                           // có vận tốc Doppler thật (UBX) hay suy ra từ NMEA
  uint32_t seq = 0;                                // tăng mỗi mẫu vị trí mới
  // chẩn đoán
  uint32_t bytes = 0, bytesPerSec = 0, nmeaOk = 0, nmeaFail = 0, ubxOk = 0, ackOk = 0;
};

// Cảm biến khoảng cách (ToF) + optical flow — ghi ở task hệ thống, đọc ở vòng attitude (khóa gRfMux)
struct RangeFlowData {
  bool present = false, link = false;          // đã từng có gói hợp lệ / có gói trong 0,5 s
  uint8_t proto = 0;                           // 1 MicoLink, 2 MSP, 3 MAVLink
  uint32_t baud = 0, bytes = 0, bps = 0, frames = 0, fps = 0, crcErr = 0;
  bool scanning = false, hb = false;           // đang dò baud / đang gửi heartbeat
  uint32_t distSeq = 0, distUs = 0; float distM = 0; bool distOk = false;
  uint8_t strength = 0, precision = 0, distStatus = 0;
  uint32_t flowSeq = 0, flowUs = 0; float flowX = 0, flowY = 0; bool flowOk = false;
  uint8_t flowQ = 0, flowStatus = 0, flowUnit = 0;
  float distHz = 0, flowHz = 0;
};

struct RcData {
  bool link = false; uint16_t ch[16];
  uint32_t lastMs = 0; uint32_t frames = 0;
  int16_t rssi = 0; uint8_t lq = 0; int8_t snr = 0; uint8_t txPower = 0;
};

struct BattData { float voltage = 0; uint8_t cells = 0; float cellV = 0; float pct = 0; bool warn = false, crit = false; };

struct FcData {
  bool armed = false; uint8_t mode = MODE_ANGLE; bool failsafe = false;
  uint32_t armBlock = AB_BOOT;
  float motor[4] = {0, 0, 0, 0};     // 0..1
  float throttle = 0;
  float loopHz = 0; uint32_t loopUs = 0; uint32_t loopMaxUs = 0;   // core 1 (rate)
  float attHz = 0; uint32_t attUs = 0; uint32_t attMaxUs = 0;     // core 0 (attitude)
  float ffOut[3] = {0, 0, 0};
  float dGain[3] = {0, 0, 0};   // D hiệu dụng (sau D_min, TPA)
  float tpa = 1, antiGrav = 1;
  bool pidOn = false;           // PID đang tác động lên motor (tắt khi chưa cất cánh + ga < 5%)
  uint32_t boxMask = 0;         // chế độ đang được công tắc yêu cầu (bit BOX_*)
  uint32_t activeMask = 0;      // chế độ thực sự đang chạy (vd ALTHOLD chỉ chạy khi đã cất cánh)
  float hoverEst = 0.4f;        // ga treo đang dùng (tự học)
  bool hoverLearned = false;
  float altEst = 0;             // độ cao ước lượng (baro+accel+GPS)
  float accBias = 0;            // bias accel trục đứng ước lượng (m/s²)
  float baroCorr = 0;           // phần bù baro theo độ cao GPS (m), chống trôi khi bay lâu
  float altInnovSd = 0;         // nhiễu baro khi bay (độ lệch chuẩn sai lệch baro so với ước lượng, m)
  float accZ = 0, accZSp = 0;   // gia tốc đứng đo / mong muốn (m/s²) của vòng gia tốc AltHold
  float angTgt[2] = {0, 0}, angI[2] = {0, 0};   // vòng góc: góc mục tiêu (deg), I (deg/s) — cho blackbox
  float vzSp = 0, velSpN = 0, velSpE = 0, yawSp = -1;   // AltHold / giữ vị trí: vận tốc mong muốn; hướng mục tiêu (-1 = không)
  float battComp = 1;           // hệ số bù điện áp pin đang dùng
  bool vibClip = false;         // accel bão hòa do rung -> giảm vòng gia tốc, tin baro hơn
  bool gndEffect = false;       // đang bỏ sai lệch baro do hiệu ứng mặt đất
  // ---- ToF + optical flow ----
  bool rfOk = false;            // ước lượng độ cao ToF hợp lệ
  bool surface = false;         // AltHold đang dùng ToF (bám mặt đất)
  float rfAgl = 0, rfVz = 0;    // độ cao so với mặt đất, vận tốc đứng theo ToF
  float altCtrl = 0;            // độ cao bộ giữ độ cao đang dùng (ToF hoặc baro)
  uint32_t rfSteps = 0, rfSpikes = 0;
  bool flowGood = false;        // vận tốc flow đang được dùng
  float flowVx = 0, flowVy = 0; // vận tốc thân máy theo flow (m/s, tiến / phải)
  uint32_t flowRejects = 0;
  bool flowCal = false; uint32_t flowCalN = 0; float flowCalRate = 0;   // đang hiệu chuẩn flow
  bool gpsAltOk = false;        // đang dùng độ cao GPS để chống trôi
  float vib[3] = {0, 0, 0};     // rung RMS 3 trục (m/s², phần tần số cao của accel)
  uint32_t accClip = 0;         // số mẫu accel chạm giới hạn ±32 g
  uint32_t gyroClip = 0;        // số mẫu gyro chạm giới hạn ±2000 °/s
  bool landed = false;          // đang ở trạng thái chạm đất (phát hiện)
  bool fsCtrlDescent = false;   // failsafe đang hạ có kiểm soát bằng baro
  // ---- điều hướng ----
  uint32_t navFlags = 0;        // bit: 1 ước lượng hợp lệ, 2 GPS đạt, 4 la bàn đạt, 8 baro đạt, 16 sẵn sàng, 32 đang giữ, 64 có home, 128 đang phanh/gạt cần
  float posN = 0, posE = 0, velN = 0, velE = 0, tgtN = 0, tgtE = 0;
  float homeDist = 0, homeBrg = 0;   // khoảng cách (m), hướng (độ) từ home tới máy
  uint32_t navGlitch = 0;
  double homeLat = 0, homeLon = 0;
  uint8_t rthState = 0;         // 0 tắt, 1 leo, 2 bay về, 3 chờ trên home, 4 hạ cánh, 5 đã hủy
  uint8_t rthWhy = 0;           // lý do hủy: 1 càng bay càng xa, 2 không tiến về được, 3 mất GPS/la bàn
  float rthTgtAlt = 0;
  bool rthByFs = false;         // RTH do failsafe
  uint8_t afState = 0;          // tự cất/hạ cánh: 0 tắt, 1 tăng ga, 2 leo, 3 treo, 4 hạ, 5 chạm đất
  float afTgt = 0;              // độ cao cất cánh mục tiêu (hệ độ cao bộ giữ)
  uint8_t atState = 0;          // AutoTune: 0 tắt, 1 chờ ổn định, 2 kích thích, 3 phân tích, 4 xong (đang dùng PID mới), 5 lỗi
  uint8_t atAxis = 0; uint8_t atProg = 0; float atAmp = 0;
  float dynHz[3][3] = {};       // tần số notch động [trục][notch]
  bool airborne = false;
  float vz = 0; float altTarget = 0;
  uint32_t armTimeMs = 0;
  float pidOut[3] = {0, 0, 0};
  float loopStage[5] = {};      // µs trung bình: đọc IMU, lọc, PID, mixer+xuất motor, chẩn đoán+blackbox
  float loopCpuMax = 0;         // µs lớn nhất của cả vòng trong 1 s
  uint32_t imuMiss = 0;         // số mẫu IMU bị bỏ mỗi giây (vòng chậm hơn tốc độ IMU)
  float dRms[2] = {}, pRms[2] = {};   // RMS phần D / phần P (roll, pitch) khi bay — phát hiện dao động do D
  float satPct = 0;             // % thời gian mixer bão hòa khi bay
  float gpsAltRel = 0; bool gpsAltValid = false;   // độ cao GPS cùng mốc với ước lượng (cho blackbox)
  float thrStick = 0;           // cần ga 0..1 (cho blackbox)
  uint8_t disarmWhy = 0; bool disarmAir = false;   // DISARM gần nhất: 1 công tắc, 2 failsafe hết giờ, 3 failsafe trên đất, 4 va chạm, 5 chạm đất; lúc đó đang bay?
  uint8_t crashWhy = 0; uint32_t crashCount = 0;   // va chạm gần nhất: 1 va mạnh, 2 lật ngửa, 3 mất bám lệnh
  float battRemainS = -1;       // ước lượng thời gian bay còn lại tới BATT_CRIT (s), -1 = chưa biết
  float ekfPosSd = -1, ekfVelSd = -1, ekfAltSd = -1, ekfVzSd = -1;   // độ lệch chuẩn ước lượng (Kalman), -1 = tắt
  float ekfNisGps = 0, ekfNisBaro = 0;                              // NIS gần nhất (~1 bình thường)
  bool c1Backup = false;        // core 1 đang tự giữ máy vì core 0 không phản hồi
  bool c0Takeover = false;      // core 0 đã tiếp quản động cơ vì core 1 (vòng rate) treo
  float gyroLpfHz = 0, dtermLpfHz = 0;   // tần số cắt lọc gyro / D-term đang dùng (động theo ga nếu bật)
  float rcHz = 0;               // số gói RC / giây đo được (làm mượt RC tự động)
  float rcSmoothHz = 0;         // tần số làm mượt setpoint đang dùng
  float thrNotchHz = 0;         // tần số notch theo ga đang đặt (Hz), 0 = chưa học
  float windN = 0, windE = 0; bool windOk = false;   // gió ước lượng (m/s, hướng gió thổi TỚI)
  float magMotPct = 0;          // compassmot: nhiễu motor ở ga lớn nhất đã thử (% từ trường)
  float tcGyroRange = 0, tcBaroRange = 0;           // dải nhiệt đã học (°C)
  // ---- dẫn đường tự động ----
  uint8_t navMode = 0;          // 0 tắt, 1 MISSION, 2 ORBIT, 3 CRUISE, 4 FOLLOW
  uint8_t misIdx = 0, misN = 0, misState = 0;   // waypoint đang tới (0-based), tổng số, trạng thái (0 bay tới, 1 chờ, 2 hạ, 3 xong)
  float misDist = 0;            // khoảng cách tới waypoint (m)
  bool headless = false;
  float orbitR = 0, orbitV = 0; // orbit hiện tại (m, m/s)
  float cruiseV = 0;
  float followDist = -1;        // khoảng cách tới người (m), -1 = không có dữ liệu
  uint8_t safetyAct = 0;        // 1 RTH tự động (pin / hàng rào), 2 hạ cánh tự động
  float rateSp[3] = {0, 0, 0};
};

struct CalData {
  uint8_t mode = CAL_NONE;
  uint8_t acc6Done = 0;           // bitmask 6 mặt đã chụp
  Vec3 acc6[6];
  Vec3 magMin, magMax;
  uint32_t magSamples = 0;
  float progress = 0;
};

// Lệnh motor test từ web
struct MotorTest { volatile bool active = false; float value[4] = {0, 0, 0, 0}; volatile uint32_t lastMs = 0; volatile bool port = false; };  // port: value[] theo cổng ESC (trình hướng dẫn sơ đồ motor)

extern ImuData   gImu;
extern AttData   gAtt;
extern BaroData  gBaro;
extern MagData   gMag;
extern GpsData   gGps;
extern RangeFlowData gRf;
extern RcData    gRc;
extern BattData  gBatt;
extern FcData    gFc;
extern CalData   gCal;
extern MotorTest gMotorTest;
extern portMUX_TYPE gRcMux;
extern portMUX_TYPE gGpsMux;   // bảo vệ gGps khi đọc từ vòng điều khiển
extern portMUX_TYPE gRfMux;    // bảo vệ gRf

// Hàng đợi thông báo (giống STATUSTEXT của MAVLink)
void msgPush(uint8_t severity, const char* fmt, ...);   // 0=info 1=warn 2=error
bool msgPop(uint8_t& severity, char* buf, size_t len);
