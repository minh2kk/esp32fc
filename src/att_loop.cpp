// CORE 0 — AHRS Mahony + vòng attitude 500 Hz: RC, chế độ bay, arming, an toàn, độ cao,
// điều hướng ngang, tự cất/hạ cánh -> setpoint rate gửi sang core 1.
#include "flight_int.h"
#include "cpuprof.h"

namespace Flight {

// AHRS: tích phân sai số Mahony
static float iBx = 0, iBy = 0, iBz = 0;

// Độ cao (core 0)
static Alt::Estimator altE;

// Điều hướng ngang (core 0)
static Nav::Estimator navE;
static Nav::Controller navC;
static Nav::Origin navO;

// ToF + optical flow (core 0)
static RF::RfEst rfE;
static RF::GyroHist gyroH;
static RF::FlowCal flowCal;
static String flowCalResult;
static volatile bool flowCalDone = false, flowCalOkRes = false;

// Chống trôi baro bằng độ cao GPS
static float baroCorr = 0;          // cộng vào độ cao baro trước khi vào bộ ước lượng
static double gpsAlt0 = 0;          // độ cao GPS (MSL) tương ứng mốc 0 m
static bool gpsAlt0Set = false;

static FC_INLINE float invSqrt(float x) { return FM::rsqrt(x); }   // chỉ nhân/cộng, không gọi sqrtf + chia
// cos/sin độ từ thiên: chỉ tính lại khi MAG_DECL đổi (trước đây 2–3 cặp cosf/sinf mỗi vòng 500 Hz, hàm newlib trên flash)
static float declC = 1, declS = 0, declP = 1e9f;
static inline void declCS(float& c, float& s) {
  float d = PRM(MAG_DECL);
  if (d != declP) { declP = d; declC = cosf(d * DEG_TO_RAD); declS = sinf(d * DEG_TO_RAD); }
  c = declC; s = declS;
}

// ------------------------------------------------------------------
//  Mahony AHRS (core 0) — gyro rad/s, khung FLU
// ------------------------------------------------------------------
static void mahony(float gx, float gy, float gz, float ax, float ay, float az,
                   float mx, float my, float mz, bool useMag, float kp, float ki, float magKp, float dt) {
  float ex = 0, ey = 0, ez = 0;
  float an = ax * ax + ay * ay + az * az;
  if (an > 0.0f) {
    float aNorm = FM::sqrt_(an);
    float trust = 1.0f - constrain(fabsf(aNorm - 1.0f) / 0.5f, 0.0f, 1.0f);   // bớt tin accel khi có gia tốc
    float r = 1.0f / aNorm; ax *= r; ay *= r; az *= r;
    float vx = 2.0f * (q1 * q3 - q0 * q2), vy = 2.0f * (q0 * q1 + q2 * q3), vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    ex += (ay * vz - az * vy) * trust;
    ey += (az * vx - ax * vz) * trust;
    ez += (ax * vy - ay * vx) * trust;
  }
  if (useMag) {
    float mn = mx * mx + my * my + mz * mz;
    if (mn > 0.0f) {
      float r = invSqrt(mn); mx *= r; my *= r; mz *= r;
      float hx = 2.0f * (mx * (0.5f - q2 * q2 - q3 * q3) + my * (q1 * q2 - q0 * q3) + mz * (q1 * q3 + q0 * q2));
      float hy = 2.0f * (mx * (q1 * q2 + q0 * q3) + my * (0.5f - q1 * q1 - q3 * q3) + mz * (q2 * q3 - q0 * q1));
      float bx = FM::sqrt_(hx * hx + hy * hy);
      float bz = 2.0f * (mx * (q1 * q3 - q0 * q2) + my * (q2 * q3 + q0 * q1) + mz * (0.5f - q1 * q1 - q2 * q2));
      float wx = bx * (0.5f - q2 * q2 - q3 * q3) + bz * (q1 * q3 - q0 * q2);
      float wy = bx * (q1 * q2 - q0 * q3) + bz * (q0 * q1 + q2 * q3);
      float wz = bx * (q0 * q2 + q1 * q3) + bz * (0.5f - q1 * q1 - q2 * q2);
      float vx = 2.0f * (q1 * q3 - q0 * q2), vy = 2.0f * (q0 * q1 + q2 * q3), vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
      float mex = (my * wz - mz * wy), mey = (mz * wx - mx * wz), mez = (mx * wy - my * wx);
      float proj = (mex * vx + mey * vy + mez * vz) * magKp;     // chỉ thành phần yaw
      ex += proj * vx; ey += proj * vy; ez += proj * vz;
    }
  }
  if (ki > 0.0f) {
    iBx = constrain(iBx + ki * ex * dt, -0.1f, 0.1f);
    iBy = constrain(iBy + ki * ey * dt, -0.1f, 0.1f);
    iBz = constrain(iBz + ki * ez * dt, -0.1f, 0.1f);
    gx += iBx; gy += iBy; gz += iBz;
  }
  gx += kp * ex; gy += kp * ey; gz += kp * ez;
  gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += (qa * gx + qc * gz - q3 * gy);
  q2 += (qa * gy - qb * gz + q3 * gx);
  q3 += (qa * gz + qb * gy - qc * gx);
  float n = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

// Đặt lại yaw của quaternion (giữ roll/pitch). yawFluDeg theo khung FLU.
static void setYaw(float yawFluDeg) {
  float roll  = atan2f(q0 * q1 + q2 * q3, 0.5f - q1 * q1 - q2 * q2);
  float pitch = asinf(constrain(-2.0f * (q1 * q3 - q0 * q2), -1.0f, 1.0f));
  float yaw   = yawFluDeg * DEG_TO_RAD;
  float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
  q0 = cr * cp * cy + sr * sp * sy;
  q1 = sr * cp * cy - cr * sp * sy;
  q2 = cr * sp * cy + sr * cp * sy;
  q3 = cr * cp * sy - sr * sp * cy;
  iBz = 0;
}

static float stickNorm(uint16_t us, bool rev) {
  float db = PRM(RC_DEADBAND);
  float d = (float)us - 1500.0f;
  if (fabsf(d) < db) d = 0; else d -= (d > 0 ? db : -db);
  float s = constrain(d / (500.0f - db), -1.0f, 1.0f);
  return rev ? -s : s;
}
static float expo(float s, float e) { return s * (1.0f - e) + e * s * s * s; }
static uint16_t rcCh(const uint16_t* ch, float idx) { int i = (int)idx - 1; return (i >= 0 && i < 16) ? ch[i] : 1500; }

static void loadAngleConfig(Pid::AngleConfig& c) {
  c.p = PRM(ANG_P); c.i = PRM(ANG_I); c.iMax = PRM(ANG_I_MAX); c.ff = PRM(ANG_FF);
  c.maxAngle = PRM(ANG_MAX); c.rateMax = PRM(ANG_RATE_MAX); c.hznTrans = PRM(HZN_TRANS);
  c.smoothHz = rcSmoothNow(); c.ffLpfHz = PRM(FF_LPF_HZ);
}


static void loadNavConfig(Nav::CtrlConfig& c) {
  c.posP = PRM(NAV_POS_P); c.velP = PRM(NAV_VEL_P); c.velI = PRM(NAV_VEL_I); c.velIMax = PRM(NAV_VEL_IMAX);
  c.maxSpeed = PRM(NAV_MAX_SPEED); c.accel = PRM(NAV_ACCEL);
  c.maxBankDeg = fminf(PRM(NAV_MAX_BANK), PRM(ANG_MAX));
  c.stickDb = PRM(NAV_STICK_DB); c.outHz = PRM(NAV_OUT_HZ);
}

static void loadAfConfig(AutoFly::Config& c) {
  c.toAlt = PRM(TKOF_ALT); c.toSpd = PRM(TKOF_SPD); c.spoolT = PRM(TKOF_SPOOL);
  c.landSpd = PRM(LAND_SPD); c.landSlow = PRM(LAND_SLOW); c.slowAlt = PRM(LAND_SLOW_ALT);
  c.finSpd = PRM(LAND_FIN_SPD); c.finAlt = PRM(LAND_FIN_ALT);
  c.tmax = fminf(PRM(MOT_MAX), 0.9f);
}

//  CORE 0 — vòng attitude 500 Hz
// ==================================================================
void attitudeLoop(void*) {
  static Pid::AngleController ang;
  static Pid::AngleConfig acfg;
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t bootMs = millis(), lastUs = micros();
  uint32_t statT = millis(), statN = 0, maxUs = 0;
  bool armSwitchSeenLow = false, airborne = false;
  uint32_t fsStartMs = 0;
  uint32_t yawErrN = 0, lastMagUpd = 0;
  static Alt::Hold hold;
  static Alt::HoverLearner hover;
  float lastThrLevel = 0, blendFrom = 0, blendT = 0;
  float landT = 0, gndT = 0, battDt = 0; bool battCritL = false; bool landDisarmReq = false, fsCanDescend = false, navReadyStable = false;
  static Nav::Rth rth;
  Nav::Rth::Out rthOut;
  bool rthBlocked = false, rthEmerg = false, navBanned = false, rthByFs = false;
  uint32_t cfgCounter = 0;
  static uint32_t takeoffMs = 0;
  static AutoFly::Pilot af;
  bool autoSwPrev = false;
  // An toàn
  static Safety::CrashDetector crashD; static Safety::MotorFail motF; static Safety::BattMonitor battM;
  static Safety::Fence fence; static Safety::YawSpin yawSpin;
  bool crashDisarm = false, autoRth = false, forceLand = false; uint32_t autoRthCoolMs = 0; float forceLandOvT = 0;
  uint8_t autoWhy = 0;          // lý do RTH tự động: 1 pin nguy hiểm, 2 pin chỉ đủ bay về, 3 hàng rào, 4 hết mission
  float flowHome[2] = {0, 0}; bool flowHomeSet = false; float rthAltEff = 0;
  // Dẫn đường tự động (mission / orbit / cruise / follow) + headless
  static Mis::Plan misPlan; static Mis::Runner misRun; static Mis::Orbit orbit; static Mis::Cruise cruise; static Mis::Follow follow;
  uint8_t navMode = 0; uint16_t misVer = 0xFFFF; bool misLand = false, navNeedOff = false; float armYaw = 0; uint32_t navHintMs = 0;
  // Thoát chế độ tự động bằng công tắc khi POSHOLD/ALTHOLD đang tắt: KHÔNG trả ga về cần ngay (cần ga có thể đang ở thấp
  // -> rơi). Giữ vị trí + độ cao cho tới khi phi công gạt cần roll/pitch (> 30%, nhả giữ vị trí) và di cần ga (> 10%, nhả giữ độ cao).
  bool nhAlt = false, nhPos = false; float nhThr0 = 0;
  // AutoTune (vòng attitude điều phối)
  loadAngleConfig(acfg);

  // Đo thời gian từng chặng (đếm chu kỳ CPU, ~0,1 µs mỗi lần đánh dấu) — hiện ở Hệ thống → Tải CPU
  uint32_t acyc[CpuProf::AT_N] = {}, pc = 0, usSum = 0; uint8_t pcur = 0;
  auto pmark = [&](uint8_t next) { uint32_t n = esp_cpu_get_cycle_count(); acyc[pcur] += n - pc; pc = n; pcur = next; };
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(2));
    uint32_t t0 = micros();
    pc = esp_cpu_get_cycle_count(); pcur = CpuProf::AT_IMU_AHRS;
    float dtWall = constrain((t0 - lastUs) * 1e-6f, 0.0005f, 0.05f);
    lastUs = t0;

    // ---- Lấy mẫu IMU trung bình từ core 1 ----
    ImuShare s;
    portENTER_CRITICAL(&shareMux);
    s = share; share = ImuShare();
    portEXIT_CRITICAL(&shareMux);
    // Core 1 (vòng rate) không gửi mẫu: bình thường chỉ là lệch nhịp 1 vòng; quá 30 ms khi đang bay = vòng rate treo.
    // Core 0 tiếp quản: tự đọc IMU (vòng rate không còn dùng SPI), chạy bộ ổn định dự phòng 500 Hz, ghi motor và hạ
    // cánh khẩn cấp (giữ vị trí GPS nếu có). Giữ quyền tới khi DISARM để 2 core không giành nhau.
    static uint16_t noImuN = 0; static Pt2 tkAcc[3];
    if (s.n == 0 && !core0Owns) {
      if (++noImuN < 15 || !gFc.armed || !imuReady) continue;
      core0Owns = true; gFc.c0Takeover = true; forceLand = true;
      msgPush(2, "CORE 1 (vòng rate) không phản hồi — core 0 tiếp quản động cơ, HẠ CÁNH KHẨN CẤP");
    }
    if (s.n > 0) noImuN = 0;
    if (core0Owns) {
      int16_t a16[3], g16[3], t16;
      if (!Icm45686::read(a16, g16, t16)) continue;
      constexpr float GK = 1.0f / Icm45686::GYRO_LSB_PER_DPS, AK = 1.0f / Icm45686::ACC_LSB_PER_G;
      int rot = (int)PRM(IMU_ALIGN); bool flip = PRM(IMU_FLIP) > 0.5f;
      Vec3 gr = align(Vec3{g16[0] * GK, g16[1] * GK, g16[2] * GK}, rot, flip), ar = align(Vec3{a16[0] * AK, a16[1] * AK, a16[2] * AK}, rot, flip);
      Vec3 ac{ (ar.x - PRM(ACC_OFS_X)) * PRM(ACC_SCL_X), (ar.y - PRM(ACC_OFS_Y)) * PRM(ACC_SCL_Y), (ar.z - PRM(ACC_OFS_Z)) * PRM(ACC_SCL_Z) };
      s.gSum = Vec3{gr.x - gyroBias.x, gr.y - gyroBias.y, gr.z - gyroBias.z};
      s.aSum = Vec3{tkAcc[0].apply(ac.x, PRM(ACC_LPF_HZ), dtWall), tkAcc[1].apply(ac.y, PRM(ACC_LPF_HZ), dtWall), tkAcc[2].apply(ac.z, PRM(ACC_LPF_HZ), dtWall)};
      s.dtSum = dtWall; s.n = 1;
      gImu.gyro = s.gSum; gImu.acc = s.aSum; gImu.samples++;
      wdtFeed(0);                                  // core 0 đang thay vòng rate
    }
    if ((cfgCounter & 15) == 0) wdtFeed(1);
    float dt = s.dtSum;
    Vec3 g{ s.gSum.x / s.n, s.gSum.y / s.n, s.gSum.z / s.n };
    Vec3 a{ s.aSum.x / s.n, s.aSum.y / s.n, s.aSum.z / s.n };

    if ((cfgCounter++ & 31) == 0) loadAngleConfig(acfg);
    // Làm mượt RC tự động (RC_SMOOTH_HZ = 0): đo số gói RC/giây; tần số làm mượt ~ 1/5 tốc độ gói (gói thưa = bước
    // setpoint lớn -> cần mượt hơn; gói dày -> bớt trễ). ELRS 150 Hz -> 30 Hz, 250 Hz -> 50 Hz, 500 Hz+ -> 80 Hz.
    {
      static uint32_t rf0 = 0, rt0 = 0; uint32_t nm = millis();
      if (nm - rt0 >= 1000) {
        uint32_t f = gRc.frames; float hz = rt0 ? (f - rf0) * 1000.0f / (nm - rt0) : 0; rf0 = f; rt0 = nm;
        gFc.rcHz = gFc.rcHz > 0 && hz > 0 ? gFc.rcHz + (hz - gFc.rcHz) * 0.5f : hz;
        float a = gRc.link && gFc.rcHz > 10 ? constrain(gFc.rcHz * 0.2f, 20.0f, 80.0f) : 40.0f;
        if (fabsf(a - gFc.rcSmoothHz) > 2.0f || gFc.rcSmoothHz == 0) gFc.rcSmoothHz = roundf(a);   // không nhảy theo dao động nhỏ
      }
    }

    // ---- Kiểm tra chiều la bàn so với gyro ----
    // Khi xoay máy, hướng la bàn phải đổi CÙNG chiều với gyro yaw. Ngược chiều = la bàn bị
    // soi gương (sai MAG_FLIP/MAG_ALIGN) -> bỏ la bàn để không kéo AHRS sai, báo lên web.
    {
      static float gyroAcc = 0, magAcc = 0, lastMagHdg = -1;
      static uint32_t lastMagN = 0, winMs = 0;
      static int8_t bad = 0, good = 0;
      gyroAcc += -g.z * dt;                                  // độ, quy ước hàng không (phải = +)
      if (gMag.ok && gMag.updates != lastMagN) {
        lastMagN = gMag.updates;
        if (lastMagHdg >= 0) magAcc += wrap180(gMag.heading - lastMagHdg);
        lastMagHdg = gMag.heading;
      }
      if (millis() - winMs > 500) {
        winMs = millis();
        if (fabsf(gyroAcc) > 25.0f) {                        // chỉ đánh giá khi thật sự đang xoay
          float ratio = magAcc / gyroAcc;
          gMag.yawRatio = ratio;
          if (ratio < -0.3f) { good = 0; if (bad < 10) bad++; }
          else if (ratio > 0.5f) { bad = 0; if (good < 10) good++; }
          if (bad >= 2 && !gMag.mismatch) {
            gMag.mismatch = true;
            msgPush(2, "La bàn quay NGƯỢC chiều gyro (tỉ lệ %.2f) — đã tạm bỏ la bàn. Kiểm tra MAG_FLIP / MAG_ALIGN", ratio);
          }
          if (good >= 2 && gMag.mismatch) { gMag.mismatch = false; msgPush(0, "La bàn đã quay cùng chiều gyro — dùng lại la bàn"); }
        }
        gyroAcc = 0; magAcc = 0;
      }
    }

    // ---- AHRS ----
    bool useMag = PRM(MAG_ENABLE) > 0.5f && gMag.ok && !gMag.mismatch;
    float kp = (millis() - bootMs < 3000) ? 10.0f : PRM(AHRS_KP);
    // ---- Bù gia tốc chuyển động cho AHRS (GPS): accel đo = trọng lực + gia tốc chuyển động. Khi tăng tốc / rẽ
    // vòng, AHRS lấy nhầm hướng gia tốc làm "phương thẳng đứng" -> góc lệch. Lấy gia tốc chuyển động từ đạo hàm
    // vận tốc GPS (lọc 2 Hz), quay sang khung thân và trừ ra trước khi đưa vào Mahony.
    Vec3 aAhrs = a;
    static float dynN = 0, dynE = 0, dynD = 0;
    {
      static uint32_t lastPvt = 0; static float pvN = 0, pvE = 0, pvD = 0;
      bool gpsAccOk = PRM(AHRS_GPS_ACC) > 0.5f && gGps.fix && gGps.velValid && gGps.sats >= 6 && millis() - gGps.pvtMs < 500;
      if (gpsAccOk && gGps.pvtMs != lastPvt) {
        float dtg = lastPvt ? (gGps.pvtMs - lastPvt) * 1e-3f : 0;
        if (dtg > 0.02f && dtg < 0.5f) {
          float k = constrain(dtg * 6.2831853f * 2.0f, 0.0f, 1.0f);
          dynN += ((gGps.velN - pvN) / dtg - dynN) * k; dynE += ((gGps.velE - pvE) / dtg - dynE) * k; dynD += ((gGps.velD - pvD) / dtg - dynD) * k;
        }
        lastPvt = gGps.pvtMs; pvN = gGps.velN; pvE = gGps.velE; pvD = gGps.velD;
      }
      if (!gpsAccOk) { dynN *= 0.99f; dynE *= 0.99f; dynD *= 0.99f; }
      bool magOkA = PRM(MAG_ENABLE) > 0.5f && gMag.ok && !gMag.mismatch;
      if (gpsAccOk && magOkA && gFc.armed) {
        float cd, sd; declCS(cd, sd);
        float ex = dynN * cd + dynE * sd, ey = -(-dynN * sd + dynE * cd), ez = -dynD;     // khung đất (bắc từ, tây, lên)
        ex = constrain(ex, -15.0f, 15.0f); ey = constrain(ey, -15.0f, 15.0f); ez = constrain(ez, -15.0f, 15.0f);
        // R (thân -> đất) từ quaternion; thân = Rᵀ·đất
        float r00 = 1 - 2 * (q2 * q2 + q3 * q3), r01 = 2 * (q1 * q2 - q0 * q3), r02 = 2 * (q1 * q3 + q0 * q2);
        float r10 = 2 * (q1 * q2 + q0 * q3), r11 = 1 - 2 * (q1 * q1 + q3 * q3), r12 = 2 * (q2 * q3 - q0 * q1);
        float r20 = 2 * (q1 * q3 - q0 * q2), r21 = 2 * (q2 * q3 + q0 * q1), r22 = 1 - 2 * (q1 * q1 + q2 * q2);
        const float ig = 1.0f / 9.80665f;
        aAhrs.x -= (r00 * ex + r10 * ey + r20 * ez) * ig;
        aAhrs.y -= (r01 * ex + r11 * ey + r21 * ez) * ig;
        aAhrs.z -= (r02 * ex + r12 * ey + r22 * ez) * ig;
      }
    }
    mahony(g.x * DEG_TO_RAD, g.y * DEG_TO_RAD, g.z * DEG_TO_RAD, aAhrs.x, aAhrs.y, aAhrs.z,
           magBody.x, magBody.y, magBody.z, useMag, kp, gyroCalOk ? PRM(AHRS_KI) : 0.0f, PRM(AHRS_MAG_KP), dt);
    float rollFlu  = atan2f(q0 * q1 + q2 * q3, 0.5f - q1 * q1 - q2 * q2) * RAD_TO_DEG;
    float pitchFlu = asinf(constrain(-2.0f * (q1 * q3 - q0 * q2), -1.0f, 1.0f)) * RAD_TO_DEG;
    float yawFlu   = atan2f(q1 * q2 + q0 * q3, 0.5f - q2 * q2 - q3 * q3) * RAD_TO_DEG;
    gAtt.roll  = rollFlu - PRM(TRIM_ROLL);
    gAtt.pitch = -pitchFlu - PRM(TRIM_PITCH);
    gAtt.yaw   = wrap360(-yawFlu + (useMag ? PRM(MAG_DECL) : 0.0f));
    gAtt.heading = gAtt.yaw;

    // Khi DISARM: hướng lệch la bàn > 15° trong 0,5 s -> đặt thẳng theo la bàn
    if (useMag && !gFc.armed && gMag.updates != lastMagUpd) {
      lastMagUpd = gMag.updates;
      float err = wrap180(gMag.heading - gAtt.yaw);
      yawErrN = fabsf(err) > 15.0f ? yawErrN + 1 : 0;
      if (yawErrN >= 50) {
        setYaw(-(gMag.heading - PRM(MAG_DECL)));
        yawErrN = 0;
        msgPush(0, "AHRS: đặt lại hướng theo la bàn (lệch %.0f°)", err);
      }
    }

    pmark(CpuProf::AT_ALT);
    // ---- Độ cao: accel + baro (+ vận tốc đứng GPS), bộ lọc bù 3 bậc có ước lượng bias accel ----
    float upZ = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;             // cos(góc nghiêng)
    float tiltDeg = acosf(constrain(upZ, -1.0f, 1.0f)) * RAD_TO_DEG;
    {
      float vx = 2.0f * (q1 * q3 - q0 * q2), vy = 2.0f * (q0 * q1 + q2 * q3);
      float accUp = ((vx * a.x + vy * a.y + upZ * a.z) - 1.0f) * 9.80665f;
      // Accel tích phân 2 lần (dự đoán, 500 Hz) + baro (sửa chậm, bù trễ IIR của BMP280) + vận tốc GPS
      if (altResetReq) { altResetReq = false; altE.init = false; }
      Alt::EstConfig ec;
      float vibMax = fmaxf(gFc.vib[0], fmaxf(gFc.vib[1], gFc.vib[2]));
      ec.w = PRM(ALT_EST_W);
      ec.baroIir = PRM(BARO_IIR) >= 16 ? 16 : PRM(BARO_IIR) >= 8 ? 8 : PRM(BARO_IIR) >= 4 ? 4 : PRM(BARO_IIR) >= 2 ? 2 : 1;
      ec.baroDt = gBaro.dtAvg;
      altE.kfConfig(PRM(EKF_ENABLE) > 0.5f, PRM(EKF_ACC_SD), PRM(EKF_BIAS_SD), PRM(EKF_GATE));
      altE.predict(ec, constrain(accUp, -20.0f, 20.0f), dt);
      gFc.ekfAltSd = altE.altSd(); gFc.ekfVzSd = altE.vzSd(); gFc.ekfNisBaro = altE.nisBaro;
      // Đứng yên trên đất (chưa ARM, hoặc AUTO đang tăng ga nhưng ga chưa đủ nhấc): vận tốc đứng chắc chắn = 0
      // -> kéo vz về 0, học bias accel. Lúc cất cánh vận tốc/độ cao không bị trôi.
      {
        float gm = FM::sqrt_(g.x * g.x + g.y * g.y + g.z * g.z);
        if ((!gFc.armed && gm < 8.0f && fabsf(accUp) < 1.0f) || (af.state == AutoFly::AF_SPOOL && af.thr < 0.6f * gFc.hoverEst)) altE.zupt(dt);
        // Nằm yên chưa ARM (gyro < 2 dps, |a| = 1 g ± 0,03 liên tục 2 s): học trôi nhiệt gyro (trung bình 1 s / điểm)
        static float stillT = 0;
        float an = FM::sqrt_(a.x * a.x + a.y * a.y + a.z * a.z);
        stillT = (!gFc.armed && gyroCalOk && gm < 2.0f && fabsf(an - 1.0f) < 0.03f) ? stillT + dt : 0;
        stillGnd = stillT > 2.0f;
        static MagCal::TempFit tfg[3]; static double gs[3]; static float ts = 0; static int gn = 0;
        if (stillGnd && PRM(TC_LEARN) > 0.5f) {
          gs[0] += g.x; gs[1] += g.y; gs[2] += g.z; ts += gImu.tempC; gn++;
          if (gn >= 500) {                                  // ~1 s
            float T = ts / gn;
            for (int k = 0; k < 3; k++) tfg[k].add(T, (float)(gs[k] / gn));
            gs[0] = gs[1] = gs[2] = 0; ts = 0; gn = 0;
            gFc.tcGyroRange = tfg[0].range();
            float b[3], r2[3]; bool ok = tfg[0].range() >= 4.0f;
            for (int k = 0; k < 3 && ok; k++) ok = tfg[k].slope(b[k], r2[k]);
            if (ok) {
              // phần dư sau bù hiện tại -> cộng dồn vào hệ số (chỉ trục có xu hướng rõ)
              const int idx[3] = {PRM_GYRO_TC_X, PRM_GYRO_TC_Y, PRM_GYRO_TC_Z};
              for (int k = 0; k < 3; k++) if (r2[k] > 0.5f) P[idx[k]] = constrain(P[idx[k]] + b[k], -0.5f, 0.5f);
              for (auto& f : tfg) f.reset();
              tcSaveReq = true;
              msgPush(0, "Bù nhiệt gyro: %.4f %.4f %.4f dps/°C", PRM(GYRO_TC_X), PRM(GYRO_TC_Y), PRM(GYRO_TC_Z));
            }
          }
        } else if (gFc.armed) { for (auto& f : tfg) f.reset(); gs[0] = gs[1] = gs[2] = 0; ts = 0; gn = 0; }
      }
      static uint32_t lastBaroN = 0;
      if (gBaro.ok && gBaro.updates != lastBaroN) {
        lastBaroN = gBaro.updates;
        float wScale = 1.0f + constrain((vibMax - 15.0f) / 15.0f, 0.0f, 1.0f);   // rung rất lớn: accel kém tin, tin baro hơn
        if (gFc.vibClip) wScale = 3.0f;
        altE.baro(ec, gBaro.altFast + baroCorr, wScale, gFc.gndEffect);
      }
      static uint32_t lastPvt = 0;
      if (gGps.pvtMs != lastPvt) {
        uint32_t prev = lastPvt; lastPvt = gGps.pvtMs;
        float dtg = (gGps.pvtMs - prev) * 1e-3f;
        if (prev && dtg < 0.5f && PRM(ALT_GPS_VZ) > 0.01f && gGps.fix && gGps.velValid && gGps.sats >= 8 && gGps.sAcc < 0.6f)
          altE.gpsVz(-gGps.velD, dtg, PRM(ALT_GPS_VZ), PRM(GPS_DELAY_MS) * 1e-3f, gGps.sAcc);
      }
      // ---- ToF: độ cao so với mặt đất (accel + ToF 100 Hz), quy về phương thẳng đứng theo góc nghiêng ----
      rfE.predict(constrain(accUp, -20.0f, 20.0f), dt);
      {
        static uint32_t lastDist = 0, lastDistUs = 0;
        uint32_t seq, us; float dm; bool ok;
        portENTER_CRITICAL(&gRfMux); seq = gRf.distSeq; us = gRf.distUs; dm = gRf.distM; ok = gRf.distOk; portEXIT_CRITICAL(&gRfMux);
        if (seq != lastDist) {
          float dtm = lastDistUs ? constrain((us - lastDistUs) * 1e-6f, 0.002f, 0.2f) : 0.01f;
          lastDist = seq; lastDistUs = us;
          if (PRM(RF_ENABLE) > 0.5f && ok && dm > 0.02f && dm < PRM(RF_MAX) && tiltDeg < PRM(RF_TILT_MAX)) {
            RF::RfConfig rc; rc.w = PRM(RF_W);
            rfE.update(rc, dm * upZ, dtm, altE.vz, altE.bias, tiltDeg < 15.0f);
          }
        }
      }
      // Accel bão hòa (rung chạm ±32 g) > 0,3% số mẫu trong 0,5 s: tích phân accel sai -> tin baro, giảm vòng gia tốc 2 s
      {
        static uint32_t clipN0 = 0, smpN0 = 0, winT = 0, clipUntil = 0;
        if (millis() - winT >= 500) {
          uint32_t dc = gFc.accClip - clipN0, ds = gImu.samples - smpN0;
          clipN0 = gFc.accClip; smpN0 = gImu.samples; winT = millis();
          if (ds > 100 && dc * 1000 > ds * 3) {
            if (!gFc.vibClip && gFc.armed) msgPush(1, "Rung làm accel bão hòa (%lu mẫu) — AltHold tạm dựa vào baro. Kiểm tra cánh/motor/giảm chấn", (unsigned long)dc);
            clipUntil = millis() + 2000;
          }
        }
        gFc.vibClip = (int32_t)(clipUntil - millis()) > 0;
      }
      gFc.vz = altE.vz; gFc.altEst = altE.alt; gFc.accBias = altE.bias; gFc.altInnovSd = altE.innovSd; gFc.accZ = altE.acc;
    }

    // ---- Nguồn độ cao cho bộ giữ độ cao: ToF khi sát đất, baro khi cao hoặc mất ToF ----
    // Đổi nguồn thì dời mục tiêu đúng bằng chênh lệch hai nguồn -> không giật. Bậc địa hình (bàn, thềm) cũng dời
    // mục tiêu -> máy giữ nguyên độ cao thật thay vì nhảy theo mặt vật cản.
    // Mất laser ngắn (< RfConfig::gap, vd nghiêng làm tia xiên không về): vẫn giữ theo laser, accel lấp chỗ trống.
    // Mất lâu hơn mới đổi sang baro; laser có lại trong 8 s thì trả mục tiêu về đúng độ cao so với đất trước lúc mất
    // (cộng phần phi công đã gạt ga) — không giữ lại phần baro sai làm máy cao lên (bay ngang baro báo thấp).
    static bool surface = false;
    static float lossSh = 0; static uint32_t lossMs = 0; static bool lossMem = false;
    const RF::RfConfig rfCfg;
    bool rfOk = PRM(RF_ENABLE) > 0.5f && rfE.healthy(rfCfg);
    {
      float hAlt = PRM(RF_HOLD_ALT);
      bool keep = PRM(RF_ENABLE) > 0.5f && rfE.bridging(rfCfg);
      bool want = surface ? keep && rfE.alt < hAlt + 0.5f : rfOk && rfE.alt < hAlt;
      if (want != surface) {
        float sh = want ? rfE.alt - altE.alt : altE.alt - rfE.alt;
        if (want && lossMem && millis() - lossMs < 8000 && hold.active) sh = -lossSh;   // bỏ đúng độ dời lúc mất, giữ phần phi công gạt
        if (!want) { lossMem = !keep; lossSh = sh; lossMs = millis(); }
        else lossMem = false;
        if (hold.active) hold.target += sh;
        af.shift(sh);
        surface = want;
        if (gFc.armed && airborne) {
          if (want) msgPush(0, "Độ cao: dùng cảm biến laser (cách đất %.2f m)", rfE.alt);
          else msgPush(rfOk ? 0 : 1, rfOk ? "Độ cao: lên cao, chuyển sang baro" : "Độ cao: mất tín hiệu laser — chuyển sang baro");
        }
      }
      float st = rfE.takeStep();
      if (surface && st != 0) af.shift(st);
      if (surface && hold.active && st != 0) {
        hold.target += st;
        if (gFc.armed) msgPush(0, "Laser: bậc địa hình %+.2f m — giữ nguyên độ cao thật", -st);
      }
    }
    const float ctrlAlt = surface ? rfE.alt : altE.alt, ctrlVz = surface ? rfE.vz : altE.vz, ctrlAcc = surface ? rfE.acc : altE.acc;
    gFc.rfOk = rfOk; gFc.surface = surface; gFc.rfAgl = rfE.alt; gFc.rfVz = rfE.vz; gFc.altCtrl = ctrlAlt;
    gFc.rfSteps = rfE.steps; gFc.rfSpikes = rfE.spikes;

    pmark(CpuProf::AT_NAV_EST);
    // ---- Vị trí ngang: accel đất (bắc thật / đông) + GPS ----
    bool magGood = PRM(MAG_ENABLE) > 0.5f && gMag.ok && !gMag.mismatch;
    bool gpsGood = false;
    {
      // Hàng 1, 2 của ma trận xoay thân -> đất (đất: X = bắc từ, Y = tây, Z = lên)
      float r10 = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3, r11 = 2.0f * (q1 * q2 - q0 * q3), r12 = 2.0f * (q1 * q3 + q0 * q2);
      float r20 = 2.0f * (q1 * q2 + q0 * q3), r21 = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3, r22 = 2.0f * (q2 * q3 - q0 * q1);
      float aMagN = (r10 * a.x + r11 * a.y + r12 * a.z) * 9.80665f;
      float aMagE = -(r20 * a.x + r21 * a.y + r22 * a.z) * 9.80665f;
      float cd, sd; declCS(cd, sd);
      float aN = aMagN * cd - aMagE * sd, aE = aMagN * sd + aMagE * cd;     // xoay sang bắc thật
      static bool flowGood = false;
      navE.kfConfig(PRM(EKF_ENABLE) > 0.5f, PRM(EKF_ACC_SD), PRM(EKF_BIAS_SD));
      if (magGood || flowGood) navE.predict(aN, aE, dt); else navE.invalidate();
      gFc.ekfPosSd = navE.valid ? navE.posSd() : -1; gFc.ekfVelSd = navE.valid ? navE.velSd() : -1; gFc.ekfNisGps = navE.nisPos;

      // ---- Optical flow: bù xoay bằng gyro (đúng đoạn thời gian của mẫu flow) -> vận tốc thân -> bắc/đông ----
      gyroH.push(g.x * DEG_TO_RAD, -g.y * DEG_TO_RAD);          // roll rate, pitch rate (rad/s, quy ước hàng không)
      {
        static uint32_t lastFlow = 0, lastFlowUs = 0, flowUseMs = 0;
        uint32_t seq, us; float fx, fy; bool fok; uint8_t fq, unit; float dm; bool dok;
        portENTER_CRITICAL(&gRfMux);
        seq = gRf.flowSeq; us = gRf.flowUs; fx = gRf.flowX; fy = gRf.flowY; fok = gRf.flowOk; fq = gRf.flowQ; unit = gRf.flowUnit;
        dm = gRf.distM; dok = gRf.distOk;
        portEXIT_CRITICAL(&gRfMux);
        // lệnh hiệu chuẩn từ web
        uint8_t cmd = flowCalCmd; flowCalCmd = 0;
        if (cmd == 1) { flowCal.reset(); gFc.flowCal = true; msgPush(0, "Flow: bắt đầu hiệu chuẩn — cầm máy cách sàn có hoa văn 0,3–1 m, lắc roll và pitch ±20–30° tại chỗ ~15 s"); }
        if (cmd == 3) { gFc.flowCal = false; msgPush(1, "Flow: đã hủy hiệu chuẩn"); }
        if (cmd == 2 && gFc.flowCal) {
          gFc.flowCal = false;
          RF::FlowMap M; float lag, r2, rms; const char* why;
          bool ok = flowCal.solve(M, lag, r2, rms, why);
          char b[200];
          if (ok) {
            paramSet(PRM_FLOW_MXX, M.m[0]); paramSet(PRM_FLOW_MXY, M.m[1]); paramSet(PRM_FLOW_MYX, M.m[2]); paramSet(PRM_FLOW_MYY, M.m[3]);
            paramSet(PRM_FLOW_DELAY_MS, lag * 1000.0f); paramSet(PRM_FLOW_CAL_UNIT, unit);
            paramsSave();
            snprintf(b, sizeof(b), "OK: %s, hệ số %.3g, trễ %.0f ms, độ khớp %.0f%% (%lu mẫu, lắc %.1f rad/s)", RF::flowMountText(M),
                     FM::sqrt_(fabsf(M.m[0] * M.m[3] - M.m[1] * M.m[2])), lag * 1000, r2 * 100, (unsigned long)flowCal.n, rms);
          } else snprintf(b, sizeof(b), "Lỗi: %s (độ khớp %.0f%%, %lu mẫu, lắc %.1f rad/s)", why, r2 * 100, (unsigned long)flowCal.n, rms);
          flowCalResult = b; flowCalOkRes = ok; flowCalDone = true;
          msgPush(ok ? 0 : 2, "Flow hiệu chuẩn %s", b);
        }
        if (gFc.armed && gFc.flowCal) gFc.flowCal = false;
        if (seq != lastFlow) {
          float dtf = lastFlowUs ? constrain((us - lastFlowUs) * 1e-6f, 0.002f, 0.2f) : 0.01f;
          lastFlow = seq; lastFlowUs = us;
          int win = constrain((int)(dtf / 0.002f + 0.5f), 1, 25);   // cửa sổ gyro = chu kỳ flow
          // thu thập hiệu chuẩn: chỉ mẫu flow tốt, có khoảng cách hợp lệ (đủ xa sàn)
          if (gFc.flowCal && fok && dok && dm > 0.15f) {
            float pL[RF::FlowCal::NL], qL[RF::FlowCal::NL];
            for (int L = 0; L < RF::FlowCal::NL; L++) gyroH.avg(L, win, pL[L], qL[L]);
            flowCal.add(fx, fy, pL, qL);
          }
          gFc.flowCalN = flowCal.n; gFc.flowCalRate = flowCal.n ? FM::sqrt_(flowCal.excite / flowCal.n) : 0;
          // vận tốc
          bool calOk = unit != 0 && (uint8_t)PRM(FLOW_CAL_UNIT) == unit;
          float agl = rfE.healthy(RF::RfConfig()) ? rfE.alt : (dok ? dm * upZ : -1.0f);
          bool use = PRM(FLOW_ENABLE) > 0.5f && calOk && fok && fq >= (uint8_t)PRM(FLOW_QMIN) && agl >= 0.08f && agl <= PRM(FLOW_MAX_ALT) && tiltDeg < 30.0f;
          if (use) {
            RF::FlowMap M; M.m[0] = PRM(FLOW_MXX); M.m[1] = PRM(FLOW_MXY); M.m[2] = PRM(FLOW_MYX); M.m[3] = PRM(FLOW_MYY);
            int lag = (int)(PRM(FLOW_DELAY_MS) / 2.0f + 0.5f);
            float pa, qa; gyroH.avg(lag, win, pa, qa);
            float dist = agl / fmaxf(upZ, 0.5f);                     // khoảng cách theo trục camera
            float vxb, vyb; RF::flowBodyVel(M, fx, fy, pa, qa, dist, vxb, vyb);
            gFc.flowVx = vxb; gFc.flowVy = vyb;
            if (fabsf(vxb) < 8 && fabsf(vyb) < 8) {
              float hd = (gAtt.yaw + (useMag ? 0.0f : PRM(MAG_DECL))) * DEG_TO_RAD, chd = cosf(hd), shd = sinf(hd);
              float vn = vxb * chd - vyb * shd, ve = vxb * shd + vyb * chd;
              Nav::EstConfig nec; float qw = constrain(fq / 100.0f, 0.3f, 1.0f);
              if (navE.correctVel(nec, vn, ve, dtf, PRM(FLOW_VEL_W) * qw, (PRM(FLOW_DELAY_MS) + 5.0f) * 1e-3f)) flowUseMs = millis() ? millis() : 1;
            }
          }
        }
        flowGood = flowUseMs && millis() - flowUseMs < 200;
        gFc.flowGood = flowGood; gFc.flowRejects = navE.flowRejects;
      }

      // Mẫu GPS mới
      static uint32_t lastSeq = 0, lastGpsMs = 0, goodSinceMs = 0;
      GpsData gs;
      portENTER_CRITICAL(&gGpsMux);
      gs = gGps;
      portEXIT_CRITICAL(&gGpsMux);
      gpsGood = gs.fix && gs.sats >= (uint8_t)PRM(NAV_MIN_SATS) && gs.hAcc <= PRM(NAV_MAX_HACC) && millis() - gs.pvtMs < 1500;
      if (gs.seq != lastSeq) {
        // ---- chống trôi baro: phần bù bám chậm (GPS - baro) ----
        {
          static uint32_t lastAltMs = 0;
          uint32_t nowA = millis();
          float dta = lastAltMs ? constrain((nowA - lastAltMs) * 1e-3f, 0.02f, 1.0f) : 0.1f;
          lastAltMs = nowA;
          float tau = PRM(ALT_GPS_TAU);
          bool ok = tau > 0.5f && gs.fix && gs.sats >= (uint8_t)PRM(NAV_MIN_SATS) && gs.vAcc <= PRM(ALT_GPS_VACC) &&
                    gBaro.ok && altE.init && gFc.armed && millis() - gFc.armTimeMs > 1500;
          if (ok && !gpsAlt0Set) {               // gắn mốc: độ cao GPS hiện tại ứng với độ cao ước lượng hiện tại
            gpsAlt0 = gs.alt - altE.alt; gpsAlt0Set = true;
            msgPush(0, "Độ cao: bắt đầu chống trôi baro bằng GPS (sai số GPS %.1f m)", gs.vAcc);
          }
          if (ok && gpsAlt0Set) {
            float gpsRel = (float)(gs.alt - gpsAlt0);
            float err = gpsRel - (gBaro.alt + baroCorr);
            if (fabsf(err) < 30.0f) baroCorr = constrain(baroCorr + err * constrain(dta / tau, 0.0f, 0.2f), -50.0f, 50.0f);
          }
          gFc.gpsAltOk = ok && gpsAlt0Set;
          // độ cao GPS cùng mốc với ước lượng (chỉ để ghi blackbox / so sánh baro trôi)
          static double gpsRef = 0; static bool gpsRefSet = false;
          if (!gFc.armed) gpsRefSet = false;
          bool gv = gs.fix && gs.sats >= 6 && gs.vAcc < 10.0f && altE.init;
          if (gv && !gpsRefSet) { gpsRef = gs.alt - altE.alt; gpsRefSet = true; }
          if (gv && gpsRefSet) gFc.gpsAltRel = (float)(gs.alt - gpsRef);
          gFc.gpsAltValid = gv && gpsRefSet;
          gFc.baroCorr = baroCorr;
        }
        lastSeq = gs.seq;
        uint32_t now = millis();
        float dtg = lastGpsMs ? (now - lastGpsMs) * 1e-3f : 0.1f;
        lastGpsMs = now;
        if (gpsGood && magGood) {
          if (!navO.set) { navO.reset(gs.lat, gs.lon); msgPush(0, "Điều hướng: đặt gốc tọa độ (%d vệ tinh, sai số %.1f m)", gs.sats, gs.hAcc); }
          float pn, pe; navO.toNE(gs.lat, gs.lon, pn, pe);
          Nav::EstConfig ec;
          ec.delayS = PRM(GPS_DELAY_MS) * 1e-3f; ec.wPos = PRM(NAV_EST_POS_W); ec.wVel = PRM(NAV_EST_VEL_W); ec.glitchM = PRM(NAV_GLITCH_M);
          float w = constrain(1.5f / fmaxf(gs.hAcc, 0.1f), 0.3f, 1.0f);
          if (!gs.velValid) ec.wVel *= 0.3f;                        // NMEA: vận tốc kém tin cậy
          // Kalman: độ tin lấy từ sai số GPS tự báo (UBX hAcc / sAcc); NMEA không có sAcc -> coi vận tốc kém (1 m/s)
          ec.posSd = constrain(gs.hAcc, 0.5f, 30.0f); ec.velSd = gs.velValid ? constrain(gs.sAcc, 0.15f, 5.0f) : 1.0f; ec.gate = PRM(EKF_GATE);
          bool wasValid = navE.valid;
          if (!navE.correct(ec, pn, pe, gs.velN, gs.velE, dtg, w)) {
            static uint32_t lastG = 0;
            if (millis() - lastG > 3000) { lastG = millis(); msgPush(1, "GPS nhảy %.0f m — bỏ qua mẫu", navE.lastInnovPos); }
          } else if (!wasValid) msgPush(0, "Điều hướng: ước lượng vị trí sẵn sàng");
          // GPS lệch kéo dài -> ước lượng dời theo GPS: giữ vị trí dời điểm giữ cùng độ dời (máy treo yên tại chỗ thật,
          // không lao theo bước nhảy). RTH / mission giữ đích tuyệt đối (home, waypoint).
          static uint32_t navResetSeen = 0;
          if (navE.resets != navResetSeen) {
            navResetSeen = navE.resets;
            if (navC.active && !rth.active() && !navMode) { navC.tgt[0] += navE.resetD[0]; navC.tgt[1] += navE.resetD[1]; }
            msgPush(1, "GPS lệch %.0f m quá 2 s — đặt lại vị trí theo GPS%s", Nav::len2(navE.resetD[0], navE.resetD[1]),
                    navC.active && !rth.active() && !navMode ? ", giữ nguyên chỗ đang treo" : "");
          }
        }
        // Khoảng cách / hướng về home (cho web, CRSF)
        if (gFc.homeLat != 0 || gFc.homeLon != 0) {
          float dn = (float)((gs.lat - gFc.homeLat) * 111319.49), de = (float)((gs.lon - gFc.homeLon) * 111319.49 * cos(gFc.homeLat * 0.017453292519943));
          gFc.homeDist = FM::sqrt_(dn * dn + de * de);
          gFc.homeBrg = wrap360(atan2f(de, dn) * RAD_TO_DEG);
        }
      }
      // ---- Ước lượng gió (10 Hz): lực đẩy ngang (từ góc nghiêng) − gia tốc chuyển động = lực cản = k·(v − gió) ----
      {
        static MagCal::WindEst we; static float wt = 0;
        wt += dtWall;
        if (wt >= 0.1f) {
          if (gFc.armed && airborne && gpsGood && magGood && gs.velValid && tiltDeg < 35.0f && upZ > 0.5f) {
            float zN = 2 * (q1 * q3 + q0 * q2), zW = 2 * (q2 * q3 - q0 * q1);
            float tN = 9.80665f * zN / upZ, tE = -9.80665f * zW / upZ;           // khung từ (bắc, đông)
            float cd, sd; declCS(cd, sd);
            float fN = tN * cd - tE * sd - dynN, fE = tN * sd + tE * cd - dynE;
            we.add(gs.velN, gs.velE, fN, fE, wt);
            gFc.windN = we.wN; gFc.windE = we.wE; gFc.windOk = we.ok;
          }
          wt = 0;
        }
      }
      // Sẵn sàng liên tục >= 2 s mới cho bật PosHold
      bool readyNow = navE.valid && gBaro.ok && altE.init && ((gpsGood && magGood) || flowGood);   // GPS + la bàn, hoặc optical flow
      if (!readyNow) goodSinceMs = 0; else if (!goodSinceMs) goodSinceMs = millis() ? millis() : 1;
      navReadyStable = readyNow && millis() - goodSinceMs > 2000;
      gFc.navGlitch = navE.glitches;
      gFc.posN = navE.pos[0]; gFc.posE = navE.pos[1]; gFc.velN = navE.vel[0]; gFc.velE = navE.vel[1];
      gFc.navFlags = (navE.valid ? 1 : 0) | (gpsGood ? 2 : 0) | (magGood ? 4 : 0) | (gBaro.ok ? 8 : 0) |
                     (navReadyStable ? 16 : 0) | (navC.active ? 32 : 0) | ((gFc.homeLat != 0 || gFc.homeLon != 0) ? 64 : 0) |
                     (navC.braking ? 128 : 0) | (flowGood ? 256 : 0) | (gFc.rfOk ? 512 : 0) | (gFc.surface ? 1024 : 0);
    }

    pmark(CpuProf::AT_RC_ARM);
    // ---- RC + chế độ theo dải kênh (kiểu INAV) ----
    uint16_t ch[16];
    portENTER_CRITICAL(&gRcMux);
    memcpy(ch, gRc.ch, sizeof(ch));
    portEXIT_CRITICAL(&gRcMux);
    bool link = gRc.link;
    uint16_t thrUs = rcCh(ch, PRM(RC_MAP_THR));
    uint32_t box = 0;
    if (link) {
      for (int i = 0; i < 8; i++) {
        int m = (int)P[PRM_MR1_MODE + i * 4];
        if (m <= BOX_NONE || m >= BOX_COUNT) continue;
        uint16_t us = rcCh(ch, P[PRM_MR1_CH + i * 4]);
        if (us >= P[PRM_MR1_LO + i * 4] && us <= P[PRM_MR1_HI + i * 4]) box |= BOXBIT(m);
      }
    }
    gFc.boxMask = box;
    bool armSw = link && (box & BOXBIT(BOX_ARM));
    if (link && !armSw) armSwitchSeenLow = true;

    // Tư thế: HORIZON > ANGLE > ACRO. ALTHOLD lồng được với ANGLE/HORIZON; nếu đang ACRO thì ép ANGLE.
    // MISSION / ORBIT / CRUISE / FOLLOW đều chạy trên nền POSHOLD (+ ALTHOLD)
    const uint32_t AUTONAV = BOXBIT(BOX_MISSION) | BOXBIT(BOX_ORBIT) | BOXBIT(BOX_CRUISE) | BOXBIT(BOX_FOLLOW);
    bool wantPos = (box & BOXBIT(BOX_POSHOLD)) || (box & AUTONAV) || nhPos;
    bool wantAlt = (box & BOXBIT(BOX_ALTHOLD)) || wantPos || nhAlt;          // POSHOLD luôn kèm giữ độ cao
    uint8_t mode = (box & BOXBIT(BOX_HORIZON)) ? MODE_HORIZON : (box & BOXBIT(BOX_ANGLE)) ? MODE_ANGLE : MODE_ACRO;
    if (wantAlt && mode == MODE_ACRO) mode = MODE_ANGLE;
    if (wantPos) mode = MODE_ANGLE;                                  // giữ vị trí cần tự cân bằng đầy đủ
    bool fsSwitch = box & BOXBIT(BOX_FAILSAFE);
    bool wantRth = box & BOXBIT(BOX_RTH);
    if (wantRth && mode == MODE_ACRO) mode = MODE_ANGLE;

    // ---- Arm checks ----
    uint32_t blk = 0;
    if (!link) blk |= AB_NO_RC;
    if (thrUs > PRM(ARM_THR_MAX)) blk |= AB_THROTTLE;
    if (fabsf(gAtt.roll) > PRM(ARM_MAX_ANG) || fabsf(gAtt.pitch) > PRM(ARM_MAX_ANG)) blk |= AB_ANGLE;
    if (!gyroCalOk) blk |= AB_GYRO_CAL;
    if (!imuReady) blk |= AB_IMU;
    if (gBatt.crit) blk |= AB_BATT_CRIT;
    if (gMotorTest.active || escCalActive) blk |= AB_MOTOR_TEST;
    if (gCal.mode != CAL_NONE && gCal.mode != CAL_COMPMOT) blk |= AB_CALIBRATING;
    if (!armSwitchSeenLow) blk |= AB_ARM_SWITCH;
    if ((gFc.failsafe || fsSwitch) && !gFc.armed) blk |= AB_FAILSAFE;
    if (millis() - bootMs < 2000) blk |= AB_BOOT;
    if (Blackbox::busy()) { blk |= AB_BLACKBOX; if (armSw && !gFc.armed) Blackbox::abortSave(); }
    gFc.armBlock = blk;

    bool fsTrig = !link || fsSwitch;
    if (!gFc.armed) {
      if (!link) gFc.failsafe = true;
      else if (gFc.failsafe && !armSw) gFc.failsafe = false;
      if (armSw && blk == 0) {
        gFc.armed = true; airborne = false; gFc.armTimeMs = millis();
        baroRezeroReq = true; landT = 0; gFc.landed = false; landDisarmReq = false;
        baroCorr = 0; gpsAlt0Set = false;
        navC.disengage();
        rth.stop(); rthBlocked = rthEmerg = navBanned = rthByFs = false;
        {
          GpsData gs; portENTER_CRITICAL(&gGpsMux); gs = gGps; portEXIT_CRITICAL(&gGpsMux);
          if (gpsGood) { gFc.homeLat = gs.lat; gFc.homeLon = gs.lon; msgPush(0, "Đã lưu điểm home (%d vệ tinh)", gs.sats); }
          else { gFc.homeLat = gFc.homeLon = 0; if (wantPos || PRM(GPS_ENABLE) > 0.5f) msgPush(1, "ARM khi GPS chưa đạt — chưa có home, POSHOLD chỉ bật khi GPS tốt"); }
        }
        ang.reset(); hold.disengage(); blendT = 0;
        hover.est = PRM(ALT_HOVER); hover.learned = false; hover.stableT = 0;
        gMotorTest.active = false;
        af.stop(); autoSwPrev = (box & BOXBIT(BOX_AUTO)) != 0;
        crashD.reset(); battM.reset(); battDt = 0; battCritL = false; motF.t = 0; autoRth = forceLand = false; crashDisarm = false; nhAlt = nhPos = false;
        armYaw = gAtt.yaw; navMode = 0; misLand = false; navNeedOff = (box & AUTONAV) != 0; misVer = 0xFFFF;
        flowHomeSet = navE.valid; flowHome[0] = navE.pos[0]; flowHome[1] = navE.pos[1];   // home theo flow (trong nhà, không GPS)
        msgPush(0, "ARMED (%s%s)", modeName(mode), wantAlt ? " + ALTHOLD" : "");
        wdtArm(true);
        if (autoSwPrev) msgPush(1, "AUTO đang bật — gạt AUTO xuống rồi lên để tự cất cánh");
      } else if (armSw && armSwitchSeenLow) {
        armSwitchSeenLow = false;
        msgPush(1, "Không thể arm: mã chặn 0x%03lX", (unsigned long)blk);
      }
    } else {
      if (fsTrig) {
        if (!gFc.failsafe) {
          gFc.failsafe = true; fsStartMs = millis();
          bool rthAct = PRM(FS_ACTION) > 0.5f;
          msgPush(2, link ? (rthAct ? "FAILSAFE (công tắc) — RTH" : "FAILSAFE (công tắc) — hạ cánh")
                          : (rthAct ? "FAILSAFE: mất tín hiệu RC — RTH" : "FAILSAFE: mất tín hiệu RC — hạ cánh"));
        }
        bool ctrl = fsCanDescend;
        uint32_t limitMs = (uint32_t)((ctrl ? PRM(FS_DESC_MAXT) : PRM(FS_LAND_TIME)) * 1000);
        if (rth.active()) fsStartMs = millis();      // đang RTH: không tính giờ, chạm đất sẽ tự disarm
        if (millis() - fsStartMs > limitMs || !airborne) {
          gFc.disarmWhy = airborne ? 2 : 3; gFc.disarmAir = airborne;
          gFc.armed = false; armSwitchSeenLow = false;
          msgPush(2, airborne ? "FAILSAFE: hết thời gian hạ — DISARM" : "FAILSAFE: DISARM");
        }
      } else {
        if (gFc.failsafe) { gFc.failsafe = false; if (armSw) msgPush(1, "Hết failsafe — trả quyền điều khiển"); }
        if (!armSw) {
          gFc.armed = false; gFc.disarmWhy = 1; gFc.disarmAir = airborne && !gFc.landed;
          if (gFc.disarmAir) msgPush(2, "DISARM bằng công tắc khi đang bay (cao %.1f m) — motor tắt", gFc.altCtrl);
        }
      }
      if (gFc.armed && crashDisarm) {
        gFc.disarmWhy = 4; gFc.disarmAir = airborne;
        gFc.armed = false; armSwitchSeenLow = false;
        msgPush(2, "VA CHẠM (%s) — tự DISARM. Gạt ARM về OFF rồi bật lại để arm.",
                gFc.crashWhy == 1 ? "va mạnh rồi nằm im" : gFc.crashWhy == 2 ? "lật ngửa" : gFc.crashWhy == 4 ? "nằm nghiêng trên đất" : "mất bám lệnh — gãy cánh / motor?");
      }
      crashDisarm = false;
      if (gFc.armed && landDisarmReq) {
        gFc.disarmWhy = 5; gFc.disarmAir = false;
        gFc.armed = false; armSwitchSeenLow = false;
        msgPush(1, "Phát hiện chạm đất — tự DISARM. Gạt ARM về OFF rồi bật lại để arm.");
      }
      landDisarmReq = false;
      if (!gFc.armed) {
        msgPush(0, "DISARMED");
        wdtArm(false);
        if (core0Owns) { float z[4] = {0, 0, 0, 0}; Motors::write(z, false); memcpy(gFc.motor, z, sizeof(z)); }
        core0Owns = false; gFc.c0Takeover = false;
        // Lưu ga treo đã học
        if (hover.learned && PRM(ALT_HOVER_LRN) > 0.5f && fabsf(hover.est - PRM(ALT_HOVER)) > 0.01f) {
          paramSet(PRM_ALT_HOVER, hover.est); paramsSave();
          msgPush(0, "Đã lưu ga treo mới ALT_HOVER = %.3f", hover.est);
        }
        hold.disengage();
        navC.disengage();
        af.stop();
        // AutoTune: DISARM khi đã xong và công tắc vẫn bật -> lưu PID mới
        atuneOnDisarm(link && (box & BOXBIT(BOX_ATUNE)));
      }
    }

    // ---- AUTO: công tắc tự cất / hạ cánh (theo cạnh gạt, chỉ khi có RC) ----
    {
      bool sw = (box & BOXBIT(BOX_AUTO)) != 0;
      if (link) {
        if (gFc.armed && !gFc.failsafe && sw != autoSwPrev) {
          AutoFly::Config afc; loadAfConfig(afc);
          AutoFly::In ai{ctrlAlt, ctrlVz, ctrlAcc, rfOk ? rfE.alt : -1.0f, hover.est, PRM(MOT_IDLE), 0, lastThrLevel, tiltDeg, dtWall};
          if (sw) {
            if (!airborne || gFc.landed || af.state == AutoFly::AF_TOUCH) {
              if (!(gBaro.ok && altE.init)) msgPush(2, "AUTO: baro chưa sẵn sàng — không tự cất cánh được");
              else if (tiltDeg > 20.0f) msgPush(2, "AUTO: máy nghiêng %.0f° — đặt phẳng rồi gạt lại", tiltDeg);
              else if (rth.active()) msgPush(1, "AUTO: đang RTH");
              else { af.startTakeoff(ai, afc); msgPush(0, "AUTO: tự cất cánh lên %.1f m (độ cao theo %s)", afc.toAlt, rfOk ? "laser" : "baro"); }
            } else if (!rth.active()) { af.startHold(); msgPush(0, "AUTO: treo tại chỗ"); }
          } else if (af.active()) {
            if (af.state == AutoFly::AF_SPOOL || !airborne) { af.abortSpool(); msgPush(1, "AUTO: tắt khi chưa nhấc — giảm ga, DISARM"); }
            else { af.startLand(); msgPush(0, "AUTO: tự hạ cánh (đẩy ga > 70%% hoặc gạt AUTO lên để hủy)"); }
          }
        }
        autoSwPrev = sw;
      }
      if (af.active() && (!gFc.armed || gFc.failsafe)) { af.stop(); if (gFc.armed) msgPush(1, "AUTO: nhường cho FAILSAFE"); }
      if (af.active() && mode == MODE_ACRO) mode = MODE_ANGLE;
    }

    // ---- Setpoint ----
    float sR = expo(stickNorm(rcCh(ch, PRM(RC_MAP_ROLL)),  PRM(RC_REV_ROLL)  > 0.5f), PRM(RC_EXPO_RP));
    float sP = -expo(stickNorm(rcCh(ch, PRM(RC_MAP_PITCH)), PRM(RC_REV_PITCH) > 0.5f), PRM(RC_EXPO_RP));  // kéo về sau = ngóc mũi
    float sY = expo(stickNorm(rcCh(ch, PRM(RC_MAP_YAW)),   PRM(RC_REV_YAW)   > 0.5f), PRM(RC_EXPO_Y));
    float thrStick = constrain((thrUs - 1000.0f) / 1000.0f, 0.0f, 1.0f);
    const float pilotR = sR, pilotP = sP, pilotY = sY;
    if (nhAlt || nhPos) {
      if (!gFc.armed || gFc.failsafe || !airborne) nhAlt = nhPos = false;
      if (nhPos && (fabsf(pilotR) > 0.3f || fabsf(pilotP) > 0.3f)) { nhPos = false; msgPush(0, "Phi công lái ngang — bỏ giữ vị trí (vẫn giữ độ cao tới khi di cần ga)"); }
      if (nhAlt && fabsf(thrStick - nhThr0) > 0.1f) { nhAlt = nhPos = false; msgPush(0, "Phi công di cần ga — trả ga về tay"); }
    }
    gFc.thrStick = thrStick;

    bool fsLanding = gFc.armed && gFc.failsafe;
    if (fsLanding) { sR = sP = sY = 0; mode = MODE_ANGLE; }
    // Headless: cần điều khiển theo hướng mũi lúc ARM, không theo mũi hiện tại
    gFc.headless = (box & BOXBIT(BOX_HEADLESS)) && mode != MODE_ACRO && !fsLanding && gFc.armed && magGood;
    if (gFc.headless) { float f = -sP, r = sR; Mis::headless(f, r, gAtt.yaw, armYaw); sP = -f; sR = r; }

    // ---- Home: GPS, hoặc điểm ARM theo optical flow khi không có GPS (bay trong nhà, tầm ngắn) ----
    bool gpsHome = (gFc.homeLat != 0 || gFc.homeLon != 0) && navO.set;
    bool hasHome = gpsHome || (flowHomeSet && gFc.flowGood);
    float homeNE[2] = {0, 0};
    if (gpsHome) navO.toNE(gFc.homeLat, gFc.homeLon, homeNE[0], homeNE[1]);
    else if (flowHomeSet) { homeNE[0] = flowHome[0]; homeNE[1] = flowHome[1]; }
    float homeDistNE = hypotf(navE.pos[0] - homeNE[0], navE.pos[1] - homeNE[1]);

    pmark(CpuProf::AT_SAFETY);
    // ---- An toàn: va chạm, motor hỏng, pin, hàng rào ----
    {
      float aG = FM::sqrt_(a.x * a.x + a.y * a.y + a.z * a.z);
      float gyroMagD = FM::sqrt_(g.x * g.x + g.y * g.y + g.z * g.z);
      float spErr = fmaxf(fabsf(gFc.rateSp[0] - gImu.gyro.x), fabsf(gFc.rateSp[1] + gImu.gyro.y));
      bool flying = gFc.armed && airborne && !gFc.landed && gCal.mode != CAL_COMPMOT;
      Safety::CrashConfig cc; cc.impactG = PRM(CRASH_G);
      // mất bám lệnh: ở ANGLE/AltHold lệnh quay bị giới hạn bởi ANG_RATE_MAX (mặc định 300 < 350) -> hạ ngưỡng theo nó
      if (mode != MODE_ACRO) cc.trackDps = fminf(cc.trackDps, 0.8f * PRM(ANG_RATE_MAX));
      // nằm nghiêng/ngửa trên đất: chạy mọi lúc đang ARM (cả trước khi cất cánh); ACRO chờ lâu hơn
      bool side = gFc.armed && gCal.mode != CAL_COMPMOT &&
                  crashD.onGround(a.x, a.y, a.z, aG, gyroMagD, ctrlVz, mode == MODE_ACRO ? 1.0f : 0.6f, dtWall);
      if (side) {
        gFc.crashWhy = 4; gFc.crashCount++;
        if (PRM(CRASH_DISARM) > 0.5f) crashDisarm = true;
        else msgPush(2, "Máy nằm nghiêng trên đất — CRASH_DISARM = 0 nên không tắt motor");
      } else if (crashD.update(cc, aG, gyroMagD, tiltDeg, spErr, mode == MODE_ACRO, flying, dtWall,
                                0.25f * (gFc.motor[0] + gFc.motor[1] + gFc.motor[2] + gFc.motor[3]))) {
        gFc.crashWhy = crashD.why; gFc.crashCount++;
        if (PRM(CRASH_DISARM) > 0.5f) crashDisarm = true;
        else msgPush(2, "Phát hiện va chạm (lý do %u) — CRASH_DISARM = 0 nên không tắt motor", crashD.why);
        crashD.reset();
      }
      float mm[4]; memcpy(mm, gFc.motor, sizeof(mm));
      if (motF.update(mm, tiltDeg, flying && !fsLanding, dtWall)) {
        motF.t = -30;                                         // báo lại tối đa mỗi 30 s
        msgPush(2, "Nghi motor/ESC/cánh M%d hỏng (motor đối diện phải chạy 100%% mà máy vẫn lệch)%s", motF.idx + 1,
                PRM(MOT_FAIL_ACT) > 0.5f ? " — HẠ CÁNH" : "");
        if (PRM(MOT_FAIL_ACT) > 0.5f) forceLand = true;
      }
      // Theo dõi pin 10 Hz (hồi quy dùng double + exp: phần mềm trên ESP32-S3, ~vài chục µs — trước đây chạy 500 Hz)
      battDt += dtWall;
      if (battDt >= 0.1f) { battCritL = battM.update(gBatt.cellV, PRM(BATT_CRIT), flying, battDt); battDt = 0; }
      bool battCrit = battCritL;
      gFc.battRemainS = battM.remainS;
      bool canRth = hasHome && navReadyStable && !navBanned;
      if (flying && millis() > autoRthCoolMs && !rth.active() && !forceLand && !fsLanding) {
        int bact = (int)PRM(BATT_FS_ACT);
        if (battCrit && bact > 0) {
          autoRthCoolMs = millis() + 20000;
          if (bact == 1 && canRth && homeDistNE > PRM(RTH_MIN_DIST)) { autoRth = true; autoWhy = 1; msgPush(2, "PIN NGUY HIỂM (%.2f V/cell) — RTH", gBatt.cellV); }
          else { forceLand = true; msgPush(2, "PIN NGUY HIỂM (%.2f V/cell) — HẠ CÁNH", gBatt.cellV); }
        } else if (PRM(BATT_RTH_RES) > 0.5f && canRth && battM.remainS >= 0 && homeDistNE > PRM(RTH_MIN_DIST) * 2) {
          // thời gian cần: leo (tới độ cao RTH vì pin) + bay về + hạ + 15 s dự phòng
          float rAlt = PRM(RTH_BATT_ALT) > 0.5f ? fminf(PRM(RTH_ALT), PRM(RTH_BATT_ALT)) : PRM(RTH_ALT);
          float hUp = fmaxf(rAlt - altE.alt, 0.0f), hTop = fmaxf(altE.alt, rAlt);
          float need = hUp / fmaxf(PRM(RTH_CLIMB_SPD), 0.5f) + homeDistNE / fmaxf(PRM(RTH_SPEED), 1.0f) + hTop / fmaxf(PRM(RTH_LAND_SPD), 0.2f) + 15.0f;
          if (battM.remainS < need * 1.2f) {
            autoRth = true; autoWhy = 2; autoRthCoolMs = millis() + 60000;
            msgPush(2, "Pin chỉ còn ~%.0f s, bay về cần ~%.0f s — RTH", battM.remainS, need);
          }
        }
        Safety::FenceConfig fc; fc.radius = PRM(FENCE_RADIUS); fc.alt = PRM(FENCE_ALT);
        if (fence.update(fc, homeDistNE, hasHome && navE.valid, altE.alt) && PRM(FENCE_ACT) > 0.5f) {
          autoRthCoolMs = millis() + 20000;
          if (PRM(FENCE_ACT) < 1.5f && canRth) { autoRth = true; autoWhy = 3; msgPush(2, "Vượt hàng rào (%s) — RTH", fence.why == 1 ? "bán kính" : "độ cao"); }
          else { forceLand = true; msgPush(2, "Vượt hàng rào (%s) — HẠ CÁNH", fence.why == 1 ? "bán kính" : "độ cao"); }
        } else if (fence.why && millis() > autoRthCoolMs) { autoRthCoolMs = millis() + 10000; msgPush(1, "Vượt hàng rào ảo (%s)", fence.why == 1 ? "bán kính" : "độ cao"); }
      }
      // Phi công lấy lại quyền: gạt cần > 30% hủy RTH tự động; ga > 85% liên tục 1 s hủy hạ cánh tự động
      if (autoRth && !fsLanding && (fabsf(sR) > 0.3f || fabsf(sP) > 0.3f || fabsf(sY) > 0.3f)) { autoRth = false; msgPush(1, "Phi công hủy RTH tự động"); }
      forceLandOvT = (forceLand && thrStick > 0.85f) ? forceLandOvT + dtWall : 0;
      if (forceLandOvT > 1.0f) { forceLand = false; forceLandOvT = 0; msgPush(1, "Phi công hủy hạ cánh tự động (ga > 85%%)"); }
      if (core0Owns) forceLand = true;                 // vòng rate đã treo: chỉ hạ cánh, không cho hủy
      if (!gFc.armed) autoRth = forceLand = false;
      gFc.safetyAct = autoRth ? 1 : forceLand ? 2 : 0;
    }

    // ---- RTH (công tắc, failsafe, hoặc an toàn tự động) ----
    bool fsRth = fsLanding && PRM(FS_ACTION) > 0.5f;
    if (rth.active() && rthByFs && !fsLanding) {
      // RC đã có lại: tiếp tục RTH cho tới khi phi công gạt cần (như GPS Rescue của Betaflight)
      if (fabsf(sR) > 0.3f || fabsf(sP) > 0.3f || fabsf(sY) > 0.3f) {
        rthByFs = false; msgPush(0, "RC: phi công lấy lại quyền điều khiển");
      } else {
        static uint32_t lastHint = 0;
        if (millis() - lastHint > 4000) { lastHint = millis(); msgPush(1, "RC đã có lại — RTH vẫn tiếp tục. Gạt cần roll/pitch/yaw > 30%% để lấy lại điều khiển"); }
      }
    }
    bool rthWant = gFc.armed && airborne && (wantRth || fsRth || (rth.active() && rthByFs) || autoRth);
    if (!rthWant) {
      if (rth.state != Nav::RTH_IDLE && gFc.armed && rth.active()) msgPush(0, "RTH: tắt — trả điều khiển");
      if (rth.active() && navC.active) { Nav::CtrlConfig ncc; loadNavConfig(ncc); navC.engage(ncc, navE.pos, navE.vel); }  // PosHold giữ tại chỗ, không bay tiếp về home
      rth.stop(); rthBlocked = false; rthEmerg = false; rthByFs = false;
    } else if (!rth.active() && !rthBlocked) {
      bool can = navReadyStable && hasHome && gBaro.ok && altE.init && !navBanned;
      if (can) {
        // Độ cao bay về: cố định, hoặc theo khoảng cách (gần thì không cần leo cao) — tính một lần lúc bắt đầu
        rthAltEff = PRM(RTH_ALT_MODE) > 0.5f ? constrain(homeDistNE * PRM(RTH_ALT_K), PRM(RTH_ALT_MIN), PRM(RTH_ALT)) : PRM(RTH_ALT);
        if (!gpsHome) rthAltEff = fminf(rthAltEff, fmaxf(altE.alt, 1.5f));           // về bằng flow: không leo
        // RTH vì pin: leo cao tốn điện nhất đúng lúc pin yếu nhất -> chỉ leo tới RTH_BATT_ALT (đang cao hơn thì giữ)
        bool battRth = autoRth && (autoWhy == 1 || autoWhy == 2) && !wantRth && !fsRth;
        if (battRth && PRM(RTH_BATT_ALT) > 0.5f) rthAltEff = fminf(rthAltEff, PRM(RTH_BATT_ALT));
        Nav::RthConfig rc;
        rc.alt = rthAltEff; rc.minDist = PRM(RTH_MIN_DIST);
        rth.start(rc, navE.pos, altE.alt, homeNE);
        rthByFs = fsRth && !wantRth;
        msgPush(1, "RTH: bắt đầu — cách home %.0f m, %s", rth.dist,
                rth.state == Nav::RTH_LAND ? "đã ở gần, hạ cánh luôn" : "leo lên rồi bay về");
      } else {
        rthBlocked = true;
        if (autoRth) { autoRth = false; forceLand = true; }        // RTH tự động không được -> hạ tại chỗ
        msgPush(2, "RTH không thực hiện được: %s%s", !hasHome ? "chưa có home (ARM khi GPS chưa đạt)" : navBanned ? "điều hướng đã bị tắt do lỗi trước đó" :
                !navReadyStable ? "GPS / la bàn chưa đạt" : "baro chưa sẵn sàng", fsLanding ? " — hạ tại chỗ" : " — vẫn điều khiển tay");
      }
    }
    if (rth.active() && !navReadyStable) {          // mất GPS/la bàn giữa chừng
      rth.state = Nav::RTH_ABORT; rth.abortWhy = 3;
    }
    if (rth.state == Nav::RTH_ABORT && !rthBlocked) {
      rthBlocked = true; rthEmerg = true;
      if (navC.active) { Nav::CtrlConfig ncc; loadNavConfig(ncc); navC.engage(ncc, navE.pos, navE.vel); }
      if (rth.abortWhy != 3) navBanned = true;     // nghi la bàn/ước lượng sai: không dùng điều hướng nữa
      msgPush(2, "RTH HỦY: %s — hạ cánh tại chỗ%s", rth.abortWhy == 1 ? "càng bay càng xa home (la bàn sai?)" :
              rth.abortWhy == 2 ? "không tiến về được (bay vòng / gió quá mạnh)" : "mất GPS / la bàn",
              fsLanding ? "" : " (gạt cần để lái, tắt công tắc RTH để thoát)");
    }
    bool emergLand = (rthWant && rthEmerg && !fsLanding) || (forceLand && gFc.armed && airborne && !fsLanding);
    if (emergLand) misLand = false;
    if (af.active() && (rth.active() || emergLand)) { af.stop(); msgPush(1, "AUTO: nhường cho RTH"); }   // RTH công tắc bị hủy: tự hạ, phi công vẫn lái ngang được

    pmark(CpuProf::AT_NAV_CTRL);
    // ---- Giữ vị trí GPS ----
    // Cho phép khi: công tắc POSHOLD (hoặc failsafe đang hạ), đã cất cánh, AltHold đang chạy,
    // và GPS + la bàn + baro + ước lượng đều đạt liên tục >= 2 s.
    bool afNav = af.state == AutoFly::AF_CLIMB || af.state == AutoFly::AF_HOLD || af.state == AutoFly::AF_LAND;   // AUTO: giữ vị trí nếu có GPS/flow
    // Hạ khẩn (pin nguy hiểm gần home / không RTH được, motor hỏng, hàng rào): có GPS thì giữ vị trí trong lúc hạ,
    // không để gió đẩy trôi. Phi công vẫn gạt cần để dời điểm hạ như POSHOLD.
    bool posAllowed = gFc.armed && airborne && hold.active && navReadyStable && !navBanned && (wantPos || fsLanding || rth.active() || afNav || emergLand);
    if (posAllowed && !navC.active) {
      Nav::CtrlConfig ncc; loadNavConfig(ncc);
      navC.engage(ncc, navE.pos, navE.vel);
      if (!rth.active()) msgPush(0, fsLanding ? "FAILSAFE: giữ vị trí trong khi hạ" : (emergLand && !wantPos) ? "HẠ KHẨN: giữ vị trí GPS trong khi hạ" : "POSHOLD: giữ vị trí");
    } else if (!posAllowed && navC.active) {
      navC.disengage();
      if (gFc.armed && (wantPos || fsLanding || emergLand))
        msgPush(2, "POSHOLD tắt: %s — chuyển sang ANGLE + ALTHOLD, hãy điều khiển bằng tay",
                !magGood ? "la bàn không đạt" : !gpsGood ? "GPS không đạt" : !navE.valid ? "mất ước lượng vị trí" : "điều kiện không đạt");
    }
    if (wantPos && gFc.armed && airborne && !navC.active && !fsLanding && !rth.active()) {
      static uint32_t lastHint = 0;
      if (millis() - lastHint > 5000) {
        lastHint = millis();
        msgPush(1, "POSHOLD chờ: %s", !hold.active ? "AltHold chưa chạy" : !magGood ? "la bàn" : !gpsGood ? "GPS (vệ tinh / sai số)" : "ổn định 2 s");
      }
    }
    // ---- Dẫn đường tự động: MISSION > FOLLOW > ORBIT > CRUISE ----
    // Bị RTH / failsafe / hạ khẩn cắt ngang thì phải gạt công tắc tắt rồi bật lại mới chạy tiếp (không tự giành lại quyền).
    bool navAltOk = false, navYawOk = false; float navClimb = 0, navYaw = 0;
    Mis::Cmd ncmd; bool haveCmd = false;
    {
      uint8_t want = (box & BOXBIT(BOX_MISSION)) ? 1 : (box & BOXBIT(BOX_FOLLOW)) ? 4 : (box & BOXBIT(BOX_ORBIT)) ? 2 : (box & BOXBIT(BOX_CRUISE)) ? 3 : 0;
      if (!want) navNeedOff = false;
      bool interrupt = rth.active() || emergLand || fsLanding || !gFc.armed;
      double fLat = 0, fLon = 0; float fVn = 0, fVe = 0; uint32_t fAge = 0xFFFFFFFF;
      bool fHave = MissionStore::getFollow(fLat, fLon, fVn, fVe, fAge) && fAge < 3000;
      const char* why = nullptr;
      if (want && !navNeedOff && !interrupt) {
        if (!navC.active) why = !airborne ? "chưa cất cánh" : !hold.active ? "AltHold chưa chạy" : "GPS / la bàn / flow chưa đạt";
        else if (af.active() && af.state != AutoFly::AF_HOLD) why = "đang tự cất / hạ cánh";
        else if (want == 1 && !gpsHome) why = "mission cần GPS + home";
        else if (want == 1 && MissionStore::count() == 0) why = "chưa có mission (nạp từ web / QGC)";
        else if (want == 4 && !gpsHome) why = "follow-me cần GPS + home";
        else if (want == 4 && !fHave) why = "chưa nhận vị trí người (FOLLOW_TARGET) trong 3 s";
      }
      uint8_t next = (want && !navNeedOff && !interrupt && !why) ? want : 0;
      if (navMode == 4 && next == 0 && want == 4 && !interrupt && !fHave) msgPush(2, "FOLLOW: mất vị trí người > 3 s — giữ vị trí");
      if (next != navMode) {
        if (navMode && interrupt && gFc.armed) navNeedOff = true;
        if (navMode && navC.active && !rth.active()) navC.holdHere(navE.pos);
        if (navMode == 1) misLand = false;
        static const char* NM[] = {"", "MISSION", "ORBIT", "CRUISE", "FOLLOW"};
        bool holdAfter = navMode && !next && !interrupt && gFc.armed && airborne && !(box & BOXBIT(BOX_POSHOLD));
        if (navMode && !next && gFc.armed) msgPush(0, "%s: tắt%s", NM[navMode], interrupt ? " (bị RTH / failsafe / hạ khẩn chen ngang — gạt tắt rồi bật lại để chạy tiếp)" :
                                                   holdAfter ? " — giữ vị trí + độ cao; gạt cần roll/pitch để lái ngang, di cần ga để trả ga về tay" : " — giữ vị trí");
        if (holdAfter) { nhPos = true; nhAlt = !(box & BOXBIT(BOX_ALTHOLD)); nhThr0 = thrStick; }
        if (next) nhAlt = nhPos = false;
        navMode = next;
        if (af.active() && navMode) af.stop();
        if (navMode == 1) {
          bool resume = MissionStore::version() == misVer && misRun.state != 3;
          if (!resume) { MissionStore::get(misPlan); misVer = misPlan.ver; misRun.start(); }
          msgPush(0, "MISSION: %s — tới điểm %u/%u", resume ? "tiếp tục" : "bắt đầu", misRun.idx + 1, misPlan.n);
        } else if (navMode == 2) {
          orbit.start(navE.pos, gAtt.yaw, PRM(ORBIT_RADIUS), PRM(ORBIT_SPEED));
          msgPush(0, "ORBIT: bán kính %.0f m quanh điểm trước mũi, %.1f m/s (cần roll: tốc độ, cần pitch: bán kính)", orbit.r, orbit.v);
        } else if (navMode == 3) {
          cruise.start(navE.pos);
          msgPush(0, "CRUISE: đẩy cần pitch đặt tốc độ (thả vẫn giữ), yaw đổi hướng, kéo cần về sau để dừng");
        } else if (navMode == 4) msgPush(0, "FOLLOW: bám theo người, cách %.0f m, cao %.0f m", PRM(FOLLOW_DIST), PRM(FOLLOW_ALT));
      }
      if (want && (why || navNeedOff) && gFc.armed && airborne && millis() - navHintMs > 5000 && !interrupt) {
        navHintMs = millis();
        msgPush(1, "%s chờ: %s", want == 1 ? "MISSION" : want == 2 ? "ORBIT" : want == 3 ? "CRUISE" : "FOLLOW",
                navNeedOff ? "gạt công tắc tắt rồi bật lại" : why);
      }
      // Lệnh của chế độ đang chạy
      if (navMode && navC.active) {
        float pilotFwd = -sP, pilotRight = sR;
        if (navMode == 1) {
          if (misRun.state != 3) {
            const Mis::Wp& w = misPlan.wp[misRun.idx < misPlan.n ? misRun.idx : misPlan.n - 1];
            float wp[2]; navO.toNE(w.lat, w.lon, wp[0], wp[1]);
            uint8_t pi = misRun.idx, ps = misRun.state;
            ncmd = misRun.update(misPlan, wp, navE.pos, altE.alt, PRM(WP_RADIUS), PRM(WP_SPEED), dtWall);
            gFc.misDist = hypotf(wp[0] - navE.pos[0], wp[1] - navE.pos[1]);
            if (misRun.state != ps || misRun.idx != pi) {
              if (misRun.state == 1 && w.holdS > 0) msgPush(0, "MISSION: tới điểm %u/%u — chờ %.0f s", pi + 1, misPlan.n, w.holdS);
              else if (misRun.state == 0) msgPush(0, "MISSION: tới điểm %u/%u", misRun.idx + 1, misPlan.n);
              else if (misRun.state == 2) msgPush(0, "MISSION: hạ cánh tại điểm %u", pi + 1);
              if (misRun.state == 3) {
                int end = (int)PRM(MIS_END);
                msgPush(0, "MISSION: xong %u điểm — %s", misPlan.n, end == 1 ? "RTH" : end == 2 ? "hạ cánh" : "treo tại chỗ");
                navC.holdHere(navE.pos);
                if (end == 1) { autoRth = true; autoWhy = 4; } else if (end == 2) misLand = true;
              }
            }
            misLand = misLand || misRun.state == 2;
            haveCmd = misRun.state != 3;
            if (misRun.state == 2) { ncmd.tgt[0] = wp[0]; ncmd.tgt[1] = wp[1]; ncmd.yawValid = false; }
          }
        } else if (navMode == 2) {
          ncmd = orbit.update(pilotRight, pilotFwd, PRM(CRUISE_SPD), dtWall); haveCmd = true;
        } else if (navMode == 3) {
          ncmd = cruise.update(navE.pos, gAtt.yaw, pilotFwd, pilotRight, PRM(CRUISE_SPD), dtWall); haveCmd = true;
        } else if (navMode == 4 && fHave) {
          float per[2]; navO.toNE(fLat, fLon, per[0], per[1]);
          float age = fAge * 1e-3f; per[0] += fVn * age; per[1] += fVe * age;      // ngoại suy tới hiện tại
          float pv[2] = {fVn, fVe};
          ncmd = follow.update(navE.pos, per, pv, PRM(FOLLOW_DIST), PRM(FOLLOW_ALT), PRM(WP_SPEED)); haveCmd = true;
          gFc.followDist = hypotf(per[0] - navE.pos[0], per[1] - navE.pos[1]);
        }
        if (haveCmd) {
          navAltOk = ncmd.altValid;
          if (navAltOk) navClimb = constrain(PRM(ALT_P) * (ncmd.alt - altE.alt), -fmaxf(PRM(ALT_DESC_MAX), 0.5f), PRM(ALT_CLIMB_MAX));
          navYawOk = ncmd.yawValid; navYaw = ncmd.yaw;
        }
      }
      if (navMode != 1) misLand = false;
      gFc.navMode = navMode; gFc.misIdx = misRun.idx; gFc.misN = navMode == 1 ? misPlan.n : MissionStore::count(); gFc.misState = misRun.state;
      gFc.orbitR = orbit.r; gFc.orbitV = orbit.v; gFc.cruiseV = cruise.v;
      if (navMode != 4) gFc.followDist = fHave ? gFc.followDist : -1;
    }

    rthOut = Nav::Rth::Out();
    if (rth.active()) {
      Nav::RthConfig rc;
      rc.alt = rthAltEff > 0 ? rthAltEff : PRM(RTH_ALT); rc.climbSpeed = PRM(RTH_CLIMB_SPD); rc.climbFirst = PRM(RTH_CLIMB_FIRST) > 0.5f;
      rc.speed = PRM(RTH_SPEED); rc.minDist = PRM(RTH_MIN_DIST); rc.loiterS = PRM(RTH_LOIT_T);
      rc.landSpeed = PRM(RTH_LAND_SPD); rc.landSlow = PRM(RTH_LAND_SLOW); rc.landSlowAlt = PRM(RTH_SLOW_ALT);
      rc.abortM = PRM(RTH_ABORT_M);
      uint8_t before = rth.state;
      rth.update(rc, navE.pos, navE.vel, altE.alt, homeNE, dtWall, rthOut, rfOk ? rfE.alt : -1.0f);
      if (rth.state != before) {
        static const char* nm[] = {"", "leo", "bay về home", "chờ trên home", "hạ cánh", "hủy"};
        if (rth.state <= Nav::RTH_LAND) msgPush(0, "RTH: %s (cách home %.1f m, cao %.1f m)", nm[rth.state], rth.dist, altE.alt);
      }
      if (rth.active() && rthOut.goHome && navC.active) navC.setTarget(homeNE[0], homeNE[1]);
    }
    if (navC.active) {
      Nav::CtrlConfig ncc; loadNavConfig(ncc);
      float rT, pT;
      if (rth.active()) ncc.maxSpeed = PRM(RTH_SPEED);
      else if (haveCmd) { navC.setMovingTarget(ncmd.tgt[0], ncmd.tgt[1], ncmd.tgtVel[0], ncmd.tgtVel[1]); ncc.maxSpeed = ncmd.speed; }
      bool pilotSticks = !rth.active() && !haveCmd && !misLand;
      navC.update(ncc, navE.pos, navE.vel, pilotSticks ? -sP : 0.0f, pilotSticks ? sR : 0.0f, gAtt.yaw, dtWall, rT, pT);
      float am = fmaxf(PRM(ANG_MAX), 1.0f);
      sR = constrain(rT / am, -1.0f, 1.0f);          // góc mong muốn -> "cần" cho vòng góc
      sP = constrain(pT / am, -1.0f, 1.0f);
    }
    gFc.tgtN = navC.active ? navC.tgt[0] : navE.pos[0];
    gFc.tgtE = navC.active ? navC.tgt[1] : navE.pos[1];

    // ---- AutoTune: điều phối (công tắc AUTOTUNE) ----
    {
      const char* why = !gFc.armed ? "chưa ARM" : !airborne || gFc.landed ? "chưa cất cánh" : fsLanding ? "failsafe" : rth.active() ? "RTH" :
                        (af.active() && af.state != AutoFly::AF_HOLD) ? "đang tự cất/hạ cánh" : mode == MODE_ACRO ? "đang ACRO (cần ANGLE)" :
                        (fabsf(pilotR) > 0.1f || fabsf(pilotP) > 0.1f || fabsf(pilotY) > 0.1f) ? "đang gạt cần" : tiltDeg > 25.0f ? "nghiêng quá 25°" : nullptr;
      atuneStep(link && (box & BOXBIT(BOX_ATUNE)), why);
    }

    // Xóa I khi còn trên đất (chưa cất cánh và ga dưới 80% ga treo): không tích lũy I khi mặt đất đỡ máy
    // gndT > 0: đang hạ tự động mà máy đã đứng yên theo chiều đứng, ga ở đáy = đã chạm đất (chưa đủ 1 s để kết luận).
    // Xóa I ngay: nếu không, I của vòng rate / vòng góc tiếp tục tích lũy khi chân máy chống đất -> motor lệch nhau,
    // máy giật / xoay trên đất, "đứng yên" không bao giờ đủ 1 s (SITL: 8 s mới DISARM được, nay ~1,3 s).
    bool resetI = !gFc.armed || (!airborne && (thrStick < 0.05f || lastThrLevel < hover.est * 0.8f)) ||
                  af.state == AutoFly::AF_SPOOL || af.state == AutoFly::AF_TOUCH || gndT > 0.15f;
    float rateSp[3];
    float stick[2] = {sR, sP};
    float stickRate[2] = {sR * PRM(RC_RATE_RP), sP * PRM(RC_RATE_RP)};
    if (mode == MODE_ACRO) {
      rateSp[0] = stickRate[0]; rateSp[1] = stickRate[1];
      ang.reset();
      gFc.angTgt[0] = gAtt.roll; gFc.angTgt[1] = gAtt.pitch; gFc.angI[0] = gFc.angI[1] = 0;
    } else {
      float att[2] = {gAtt.roll, gAtt.pitch}, outR[2];
      ang.update(acfg, stick, att, stickRate, mode == MODE_HORIZON, resetI, dtWall, outR);
      rateSp[0] = outR[0]; rateSp[1] = outR[1];
      gFc.angTgt[0] = ang.target(0); gFc.angTgt[1] = ang.target(1); gFc.angI[0] = ang.iterm(0); gFc.angI[1] = ang.iterm(1);
    }
    rateSp[2] = sY * PRM(RC_RATE_Y);
    // Xoáy yaw mất kiểm soát: bỏ mọi lệnh, giữ phẳng, toàn lực dừng xoay (roll/pitch = 0 để mixer dành chỗ cho yaw)
    if (PRM(YAW_SPIN_THR) > 100 && gFc.armed && airborne) {
      bool was = yawSpin.active;
      if (yawSpin.update(-g.z, PRM(YAW_SPIN_THR))) { rateSp[0] = rateSp[1] = rateSp[2] = 0; ang.reset(); }
      if (yawSpin.active != was) msgPush(yawSpin.active ? 2 : 0, yawSpin.active ? "XOÁY YAW %.0f deg/s — đang dừng xoay" : "Đã dừng xoáy yaw", -g.z);
    } else yawSpin.active = false;
    gFc.yawSp = -1;
    if (rth.active() && rthOut.yawValid && PRM(RTH_YAW) > 0.5f) {     // quay mũi về home
      rateSp[2] = constrain(2.5f * wrap180(rthOut.yawDeg - gAtt.yaw), -90.0f, 90.0f);
      gFc.yawSp = rthOut.yawDeg < 0 ? rthOut.yawDeg + 360.0f : rthOut.yawDeg;
    } else if (navYawOk && fabsf(pilotY) < 0.1f && !yawSpin.active) {    // mission / orbit / follow tự quay mũi (gạt yaw để lấy lại)
      rateSp[2] = constrain(2.5f * wrap180(navYaw - gAtt.yaw), -90.0f, 90.0f);
      gFc.yawSp = navYaw < 0 ? navYaw + 360.0f : navYaw;
    }

    pmark(CpuProf::AT_OUT);
    // ---- Ga ----
    float idle = PRM(MOT_IDLE), tmax = PRM(MOT_MAX);
    float thrManual = idle + thrStick * (tmax - idle);
    bool tiltComp = PRM(THR_TILT_COMP) > 0.5f && mode != MODE_ACRO;

    // ---- AUTO: cập nhật tự cất / hạ cánh ----
    AutoFly::Out afo;
    if (af.active()) {
      AutoFly::Config afc; loadAfConfig(afc);
      AutoFly::In ai{ctrlAlt, ctrlVz, ctrlAcc, rfOk ? rfE.alt : -1.0f, hover.est, idle, thrStick, lastThrLevel, tiltDeg, dtWall};
      afo = af.update(ai, afc);
      if (afo.msg) msgPush(afo.msgSev, "%s", afo.msg);
      if (afo.engageHold) { hold.engage(ctrlAlt, afo.thr, 0.5f, hover.est); blendT = 0; }
      if (afo.disarm) landDisarmReq = true;
    }
    const bool afDirect = afo.active && afo.direct, afHold = afo.active && !afo.direct;

    // Tự học ga treo khi bay tay ở Angle/Horizon ổn định (quy về máy phẳng)
    if (gFc.armed && !hold.active && !fsLanding && !afDirect) {
      float lvl = tiltComp ? thrManual : thrManual * upZ;
      hover.update(lvl, ctrlVz, tiltDeg, airborne, mode != MODE_ACRO, dtWall);
    }
    gFc.hoverEst = hover.est; gFc.hoverLearned = hover.learned;

    // Bật/tắt AltHold không giật
    fsCanDescend = gBaro.ok && altE.init && PRM(FS_DESCENT) > 0.05f;
    bool fsCtrl = fsLanding && airborne && fsCanDescend;
    gFc.fsCtrlDescent = fsCtrl;
    bool autoAlt = (rth.active() || emergLand) && gFc.armed && airborne && gBaro.ok && altE.init;
    bool altAllowed = ((wantAlt && gFc.armed && airborne && gBaro.ok && altE.init && !fsLanding) || fsCtrl || autoAlt ||
                       (afHold && gBaro.ok && altE.init)) && !afDirect;
    if (altAllowed && !hold.active) {
      hold.engage(ctrlAlt, lastThrLevel, thrStick, hover.est);
      if (fsCtrl && !rth.active()) msgPush(1, "FAILSAFE: hạ có kiểm soát %.1f m/s từ %.1f m", PRM(FS_DESCENT), altE.alt);
      else if (autoAlt) { /* RTH tự báo */ }
      else msgPush(0, "ALTHOLD: giữ %.1f m (cần ga hiện tại = điểm giữa)", altE.alt);
    } else if (!altAllowed && hold.active) {
      hold.disengage(); blendFrom = lastThrLevel; blendT = afDirect ? 0.0f : 0.8f;
      if (gFc.armed && !afDirect) msgPush(0, "ALTHOLD: tắt — chuyển ga về tay trong 0,8 s");
    }
    if (wantAlt && gFc.armed && !airborne && !fsLanding && !af.active()) {
      static uint32_t lastHint = 0;
      if (millis() - lastHint > 5000) { lastHint = millis(); msgPush(1, "ALTHOLD chờ cất cánh: dùng ga tay để bay lên trước"); }
    }

    Alt::HoldConfig hc;
    hc.altP = PRM(ALT_P); hc.velP = PRM(VEL_P); hc.velI = PRM(VEL_I);
    hc.climbMax = fmaxf(fmaxf(fmaxf(PRM(ALT_CLIMB_MAX), PRM(FS_DESCENT)), fmaxf(PRM(RTH_CLIMB_SPD), PRM(RTH_LAND_SPD))), PRM(TKOF_SPD)); hc.deadband = PRM(ALT_DEADBAND); hc.idle = idle; hc.tmax = tmax;
    hc.altMax = PRM(ALT_MAX);
    // Rung lớn làm gia tốc đo nhiễu (blackbox 14/10: 2–4 g RMS) -> vòng gia tốc bơm ga lên xuống.
    // Giảm dần độ lợi vòng gia tốc khi rung 10 -> 30 m/s², tắt hẳn khi accel bão hòa.
    float vibMaxA = fmaxf(gFc.vib[0], fmaxf(gFc.vib[1], gFc.vib[2]));
    float accScale = gFc.vibClip ? 0.0f : constrain(1.0f - (vibMaxA - 10.0f) / 20.0f, 0.0f, 1.0f);
    hc.accP = PRM(ALT_ACC_P) * accScale; hc.accI = PRM(ALT_ACC_I) * accScale;
    hc.descMax = fmaxf(fmaxf(PRM(ALT_DESC_MAX), (fsCtrl || rth.active() || emergLand) ? fmaxf(PRM(FS_DESCENT), PRM(RTH_LAND_SPD)) : 0.0f),
                       (afHold || misLand) ? PRM(LAND_SPD) : 0.0f);
    hc.climbAcc = PRM(ALT_CLIMB_ACC); hc.expo = PRM(MOT_THST_EXPO);

    float thrLevel;
    if (rth.active() && hold.active) {
      if (rth.state == Nav::RTH_CLIMB || rth.state == Nav::RTH_FLY || rth.state == Nav::RTH_LOITER) hc.altMax = 0;   // RTH được phép vượt trần
      thrLevel = hold.updateRate(hc, rthOut.climb, ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc);
    } else if (emergLand && hold.active) {
      thrLevel = hold.updateRate(hc, -fmaxf(PRM(FS_DESCENT), 0.4f), ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc);
    } else if (fsCtrl) {
      thrLevel = hold.updateRate(hc, -PRM(FS_DESCENT), ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc);
    } else if (fsLanding) {
      thrLevel = PRM(FS_THR);
    } else if (afDirect) {
      thrLevel = afo.thr;                                 // AUTO: tăng ga chờ nhấc / giảm ga sau khi chạm đất
    } else if (afHold && hold.active) {
      if (afo.pilotAlt) { hold.neutral = 0.5f; thrLevel = hold.update(hc, thrStick, ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc); }
      else { thrLevel = hold.updateRate(hc, afo.climb, ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc); hold.target = fminf(hold.target, afo.targetCap); }
    } else if (misLand && hold.active) {
      thrLevel = hold.updateRate(hc, -PRM(LAND_SPD), ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc);       // mission hạ cánh
    } else if (nhAlt && hold.active) {
      thrLevel = hold.updateRate(hc, 0.0f, ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc);                  // vừa thoát chế độ tự động: giữ độ cao, bỏ qua cần ga
    } else if (navAltOk && hold.active) {
      thrLevel = hold.updateRate(hc, navClimb, ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc);           // mission / follow: độ cao theo kế hoạch
    } else if (hold.active) {
      thrLevel = hold.update(hc, thrStick, ctrlAlt, ctrlVz, hover.est, dtWall, ctrlAcc);
    } else {
      thrLevel = thrManual;
      if (blendT > 0) {                                   // ra khỏi AltHold: chuyển dần về ga tay
        float k = blendT / 0.8f;
        thrLevel = thrManual * (1 - k) + blendFrom * k;
        blendT -= dtWall;
      }
    }
    // Đã chạm đất (đang đếm chạm đất / đã báo nằm đất): không để điểm giữ độ cao chìm tiếp dưới mặt đất. Trước đây
    // đích chạy tới −3 m khi còn kéo cần xuống; đẩy ga lên để cất lại phải chờ vài giây cho đích leo về (SITL).
    if (hold.active && (gndT > 0.3f || gFc.landed) && hold.target < ctrlAlt - 0.3f) hold.target = ctrlAlt - 0.3f;
    lastThrLevel = thrLevel;
    // Học ga treo cả khi đang AltHold ổn định (chuyển dần phần I sang ga treo): lần bật sau / failsafe / RTH chuẩn hơn
    if (hold.active && gFc.armed && airborne && !fsLanding && !rth.active() && PRM(ALT_HOVER_LRN) > 0.5f && tiltDeg < 15.0f) {
      float d = hold.learnHover(hover.est, ctrlVz, dtWall);
      if (d != 0) { hover.est = constrain(hover.est + d, 0.15f, 0.8f); hover.learned = true; }
    }

    // ---- Phát hiện chạm đất ----
    // Điều kiện: đang yêu cầu hạ (AltHold/failsafe) mà máy không hạ được nữa, hoặc ga tay ở đáy;
    // vận tốc đứng ~0, không xoay, không nghiêng nhiều; giữ liên tục 1 s (tự động) / 2 s (tay).
    {
      // gyro lọc 3 Hz: một cú giật ngắn khi chân chạm đất không làm mất cả 1 s đếm "đứng yên"
      static float gLx = 0, gLy = 0, gLz = 0, aL = 0, thrBase = 0, stuckT = 0, thrF = 0;
      float kq = constrain(dtWall * 6.2831853f * 3.0f, 0.0f, 1.0f);
      gLx += (g.x - gLx) * kq; gLy += (g.y - gLy) * kq; gLz += (g.z - gLz) * kq; aL += (ctrlAcc - aL) * kq;
      float gyroMag = FM::sqrt_(gLx * gLx + gLy * gLy + gLz * gLz);
      bool still = fabsf(ctrlVz) < 0.3f && gyroMag < 25.0f && tiltDeg < 25.0f;
      bool autoDesc = hold.active && hold.velSp < -0.25f && ctrlVz > hold.velSp + 0.2f && thrLevel < hover.est * 0.85f;
      gndT = (gFc.armed && airborne && autoDesc && fabsf(ctrlVz) < 0.3f && tiltDeg < 25.0f && !(rfOk && rfE.alt > 0.35f)) ? gndT + dtWall : 0;
      if (rfOk && rfE.alt > 0.35f) autoDesc = false;           // laser thấy còn cao: chưa thể là chạm đất
      bool manualLow = !hold.active && !fsLanding && thrStick < 0.05f;
      bool cand = gFc.armed && airborne && still && (autoDesc || manualLow) && (!af.active() || af.state == AutoFly::AF_LAND);
      landT = cand ? landT + dtWall : 0;
      gFc.landed = cand && landT > (autoDesc ? 1.0f : 2.0f);
      int ld = (int)PRM(LAND_DISARM);
      if (gFc.landed && ((ld >= 1 && (autoDesc || fsLanding)) || (ld >= 2 && manualLow))) landDisarmReq = true;

      // ---- Kẹt trên đất khi bộ giữ độ cao đang đẩy ga (không dựa vào ước lượng độ cao) ----
      // Blackbox 14/10: rung làm ước lượng độ cao sai ~11 m; máy đã nằm trên đất nhưng AltHold tưởng đang rơi,
      // đẩy ga 0,45 -> 0,77, I tích lũy -> M1 100%, M3 6%, suýt lật.
      // Vật lý: trên không, ga TĂNG thêm 20% ga treo phải sinh gia tốc lên >= 2 m/s². Ga tăng mà gia tốc đứng
      // gần 0 (< 25% mức phải có), máy không xoay, liên tục 0,4 s => mặt đất đang đỡ máy.
      // (Không dùng "ga > k × ga treo": pin sụt thì bay thật vẫn cần ga cao hơn ga treo đã học.)
      // Ga lọc 3 Hz: trước đây so ga tức thời với đáy tức thời -> nhiễu ga ±0,05 khi gió giật làm "đáy" thấp giả, treo
      // yên trên không cũng thành "ga tăng mà không tăng tốc" -> bỏ AltHold giữa trời, rơi 1,7 m/s (SITL gps_glitch).
      thrF += (thrLevel - thrF) * kq;
      thrBase = thrF < thrBase ? thrF : thrBase + (thrF - thrBase) * constrain(dtWall / 1.5f, 0.0f, 1.0f);
      float excess = thrF - thrBase, expectAcc = excess / fmaxf(hover.est, 0.1f) * 9.80665f;
      bool quiet = FM::sqrt_(gLx * gLx + gLy * gLy + gLz * gLz) < 25.0f && tiltDeg < 30.0f;
      // + bộ giữ độ cao phải ĐANG đòi đi lên (kẹt đất: ước lượng tưởng đang rơi -> đòi leo); treo yên thì không
      bool wantUp = hold.velSp > 0.15f || hold.accSp > 1.0f;
      bool stuck = gFc.armed && airborne && hold.active && millis() - takeoffMs > 3000 && !rth.active() && quiet && wantUp &&
                   excess > 0.2f * hover.est && aL < 0.25f * expectAcc && !(rfOk && rfE.alt > 0.35f);
      stuckT = stuck ? stuckT + dtWall : 0;
      if (stuckT > 0.4f) {
        stuckT = 0;
        bool wantDown = hold.velSp < 0 || hold.target < ctrlAlt;
        msgPush(2, "Máy đang NẰM TRÊN ĐẤT nhưng AltHold vẫn tăng ga (ước lượng độ cao sai: %.1f m) — bỏ AltHold, về ga tay%s",
                ctrlAlt, (ld >= 1 && wantDown) ? ", DISARM" : "");
        hold.disengage(); blendFrom = PRM(MOT_IDLE); blendT = 0.8f;
        airborne = false; gFc.landed = true; af.stop();
        if (navC.active) navC.disengage();
        if (ld >= 1 && wantDown) landDisarmReq = true;
        thrLevel = PRM(MOT_IDLE);
      }
    }
    float thr = (tiltComp && gFc.armed && airborne) ? Alt::tiltCompensate(thrLevel, tiltDeg, tmax, PRM(MOT_THST_EXPO)) : thrLevel;
    thr = constrain(thr, idle, tmax);
    gFc.altTarget = hold.active ? hold.target : ctrlAlt;
    gFc.accZSp = hold.active ? hold.accSp : 0;
    gFc.vzSp = hold.active ? hold.velSp : 0;
    gFc.velSpN = navC.active ? navC.velSp[0] : 0; gFc.velSpE = navC.active ? navC.velSp[1] : 0;

    if (gFc.armed && thr > 0.25f && !airborne) { airborne = true; takeoffMs = millis(); }
    // Hiệu ứng mặt đất: sát đất (< 1 m) lúc vừa cất cánh (4 s) hoặc đang hạ tự động
    gFc.gndEffect = !surface && gFc.armed && altE.alt < 1.0f && (!airborne || millis() - takeoffMs < 4000 || (hold.active && hold.velSp < -0.1f));
    gFc.mode = rth.active() ? MODE_RTH : af.active() ? MODE_AUTO : (navMode && navC.active) ? MODE_MISSION : navC.active ? MODE_POSHOLD : hold.active ? MODE_ALTHOLD : mode;
    gFc.afState = af.state; gFc.afTgt = af.tgt;
    gFc.rthState = rth.state; gFc.rthWhy = rth.abortWhy; gFc.rthTgtAlt = rth.tgtAlt; gFc.rthByFs = rthByFs;
    gFc.activeMask = (gFc.armed ? BOXBIT(BOX_ARM) : 0) |
                     (mode == MODE_ANGLE ? BOXBIT(BOX_ANGLE) : 0) | (mode == MODE_HORIZON ? BOXBIT(BOX_HORIZON) : 0) |
                     (hold.active ? BOXBIT(BOX_ALTHOLD) : 0) | (box & BOXBIT(BOX_AIRMODE)) |
                     (fsLanding ? BOXBIT(BOX_FAILSAFE) : 0) | (navC.active && !rth.active() ? BOXBIT(BOX_POSHOLD) : 0) |
                     (rth.active() ? BOXBIT(BOX_RTH) : 0) | (af.active() ? BOXBIT(BOX_AUTO) : 0) |
                     (atuneBusy() ? BOXBIT(BOX_ATUNE) : 0) |
                     (navMode == 1 ? BOXBIT(BOX_MISSION) : 0) | (navMode == 2 ? BOXBIT(BOX_ORBIT) : 0) |
                     (navMode == 3 ? BOXBIT(BOX_CRUISE) : 0) | (navMode == 4 ? BOXBIT(BOX_FOLLOW) : 0) |
                     (gFc.headless ? BOXBIT(BOX_HEADLESS) : 0) | (box & BOXBIT(BOX_BEEPER));
    gFc.throttle = thr;

    // ---- Gửi cho core 1 ----
    Ctrl c;
    c.armed = gFc.armed;
    c.fsLanding = fsLanding;
    c.resetI = resetI;
    c.pidOn = airborne || thrStick >= 0.05f || fsLanding || (box & BOXBIT(BOX_AIRMODE)) || af.active();
    gFc.pidOn = gFc.armed && c.pidOn; gFc.airborne = airborne;
    c.rateSp[0] = rateSp[0]; c.rateSp[1] = rateSp[1]; c.rateSp[2] = rateSp[2];
    c.throttle = thr;
    c.hover = hover.est;
    if (gCal.mode == CAL_COMPMOT) {                     // compassmot: motor = ga cần, không PID (máy đã buộc chặt)
      c.raw = true; c.pidOn = false; c.resetI = true; c.throttle = thrManual;
      gFc.throttle = thrManual;
    }
    {
      static float vF = 0;
      bool ok = PRM(BATT_COMP) > 0.5f && gBatt.cells > 0 && gBatt.voltage > gBatt.cells * 2.8f;
      if (!ok) vF = 0;
      else vF = vF < 1 ? gBatt.voltage : vF + (gBatt.voltage - vF) * constrain(dtWall * 6.2831853f * 0.5f, 0.0f, 1.0f);
      c.comp = ok ? constrain(3.9f * gBatt.cells / vF, 0.85f, 1.3f) : 1.0f;
      gFc.battComp = c.comp;
    }
    c.ms = millis();
    portENTER_CRITICAL(&ctrlMux);
    ctrl = c;
    portEXIT_CRITICAL(&ctrlMux);
    // ---- Core 1 treo: bộ ổn định dự phòng 500 Hz chạy ngay tại đây, ghi thẳng ra motor ----
    if (core0Owns) {
      static Pid::RateController bk; static Pid::RateConfig bc; static uint8_t bkSat = 0;
      if ((cfgCounter & 31) == 1 || bc.fs != 500.0f) { loadRateConfig(bc); bc.fs = 500.0f; bc.rcSmoothHz = 60.0f; }
      float rate[3] = { g.x, -g.y, -g.z }, out[3];
      bk.update(bc, c.rateSp, rate, c.throttle, c.resetI || !c.armed, bkSat, fmaxf(dtWall, 0.001f), out);
      if (!c.pidOn) out[0] = out[1] = out[2] = 0;
      Mix::Out mo; float mot[4], comp;
      mixCtrl(c, out, mo, mot, comp);
      bkSat = c.pidOn ? mo.sat : 0;
      if (gFc.armed) Motors::write(mot, true); else { for (auto& v : mot) v = 0; Motors::write(mot, false); }
      memcpy(gFc.motor, mot, sizeof(mot));
    }

    pmark(pcur);
    uint32_t us = micros() - t0;
    maxUs = max(maxUs, us); usSum += us;
    statN++;
    if (millis() - statT >= 1000) {
      gFc.attHz = statN * 1000.0f / (millis() - statT);
      gFc.attUs = usSum / statN; gFc.attMaxUs = maxUs;          // trung bình (trước đây là vòng cuối)
      CpuProf::atPublish(acyc, statN);
      for (auto& x : acyc) x = 0;
      statN = 0; maxUs = 0; usSum = 0; statT = millis();
    }
  }
}
} // namespace Flight
