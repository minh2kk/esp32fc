#pragma once
// Ước lượng độ cao + bộ giữ độ cao (AltHold) + tự học ga treo.
// Thuần C++ để chạy thử trên PC: test/sim_alt.cpp
#include "kf3.h"
#include <math.h>
#include "fastmath.h"

namespace Alt {


// ---------------- Mô hình lực đẩy ----------------
// Lực đẩy cánh quạt ~ (vòng quay)² nên KHÔNG tỉ lệ thẳng với ga: T(x) = (1-e)·x + e·x² (e = MOT_THST_EXPO).
// Bộ giữ độ cao tính trong miền LỰC ĐẨY rồi đổi ngược ra ga -> độ nhạy như nhau khi leo, treo hay hạ.
// Dùng trong mixer của vòng rate (core 1, mỗi mẫu IMU): ép inline + căn bậc hai nhanh (sqrtf của newlib ở flash, chậm)
FC_INLINE float thrustOf(float x, float e) { x = clampf(x, 0.0f, 1.0f); return (1.0f - e) * x + e * x * x; }
FC_INLINE float throttleOf(float T, float e) {
  T = clampf(T, 0.0f, 1.0f);
  if (e < 1e-3f) return T;
  return (-(1.0f - e) + FM::sqrt_((1.0f - e) * (1.0f - e) + 4.0f * e * T)) / (2.0f * e);
}
// Như throttleOf nhưng nhận sẵn 1/(2e) (mixer: 4 motor mỗi vòng rate, không chia)
FC_INLINE float throttleOfInv(float T, float e, float inv2e) {
  T = clampf(T, 0.0f, 1.0f);
  if (e < 1e-3f) return T;
  return (-(1.0f - e) + FM::sqrt_((1.0f - e) * (1.0f - e) + 4.0f * e * T)) * inv2e;
}

// ---------------- Ước lượng độ cao ----------------
// Accel (tích phân 2 lần, dự đoán 500 Hz) + baro (sửa vị trí, vận tốc, bias accel) theo bộ lọc bù 3 bậc.
//  * Bù trễ baro: BMP280 lọc IIR trong chip (×16 ≈ trễ 0,6 s). Thay vì so baro với độ cao HIỆN TẠI, ta đưa độ cao
//    ước lượng qua đúng bộ lọc IIR đó rồi mới so -> hết sai lệch do trễ, accel lo phần nhanh, baro lo phần chậm.
//  * Chống nhiễu áp (luồng gió cánh, gió giật, hiệu ứng mặt đất): sai lệch baro lớn bất thường bị cắt theo
//    độ lệch chuẩn ước lượng (Huber) nên một cú giật áp không kéo lệch độ cao.
//  * acc = gia tốc đứng đã trừ bias, dùng cho vòng gia tốc của bộ giữ độ cao.
struct EstConfig {
  float w = 1.0f;          // băng thông tin baro (rad/s); nhỏ = mượt hơn, chậm sửa trôi hơn
  float baroIir = 16;      // hệ số IIR trong BMP280 (1 = tắt)
  float baroDt = 0.038f;   // chu kỳ mẫu baro (s)
  float gate = 2.5f;       // cắt sai lệch baro > gate x độ lệch chuẩn
};

struct Estimator {
  float alt = 0, vz = 0, bias = 0, acc = 0;
  float innovSd = 0.3f;    // độ lệch chuẩn sai lệch baro (m), ước lượng chạy
  float innov = 0;         // sai lệch baro gần nhất (m)
  float innovMean = 0;     // trung bình sai lệch (m)
  float boost = 1;         // hệ số tăng độ tin baro tự động
  bool init = false;
  float mdl_ = 0;          // độ cao ước lượng đi qua mô hình IIR của BMP280
  static constexpr int VH = 32;
  float vzHist_[VH] = {};  // lịch sử vận tốc đứng mỗi 10 ms (bù trễ GPS)
  int vhN_ = 0; float histAcc_ = 0;
  // ---- Chế độ Kalman (EKF_ENABLE) ----
  bool kf = false; float qa = 0.25f, qb = 1e-4f, kfGate = 5.0f;
  Kf3::Axis ax;
  float nisBaro = 0, nisVz = 0;
  void kfConfig(bool on, float accSd, float biasSd, float gate) {
    if (on && !kf) ax.init(1.0f, 0.25f, 0.04f);
    // Trục đứng: accel tin hơn trục ngang (không lẫn sai số tư thế khi nghiêng) -> nhiễu quá trình 0,4 × EKF_ACC_SD
    kf = on; qa = 0.16f * accSd * accSd; qb = biasSd * biasSd; kfGate = gate;
  }
  float altSd() const { return kf ? ax.posSd() : -1.0f; }
  float vzSd() const { return kf ? ax.velSd() : -1.0f; }
  void kfApply(const float d[3]) {
    alt += d[0]; vz += d[1]; bias = clampf(bias + d[2], -2.0f, 2.0f);   // trạng thái 3 = bias (a = đo − bias), như Kf3
    mdl_ += d[0];
    for (auto& h : vzHist_) h += d[1];
  }

  void predict(const EstConfig& c, float accUp, float dt) {
    (void)c;
    if (!init) return;
    if (kf) ax.predict(dt, qa, qb);
    acc = accUp - bias;
    alt += vz * dt + 0.5f * acc * dt * dt;
    vz  += acc * dt;
    vz = clampf(vz, -30.0f, 30.0f);
    if ((histAcc_ += dt) >= 0.01f) { histAcc_ -= 0.01f; vzHist_[vhN_++ % VH] = vz; }
  }
  // baroOut: độ cao từ BMP280 (đã qua IIR trong chip, CHƯA lọc thêm). Gọi mỗi mẫu baro mới.
  // gndEffect: đang cất/hạ cánh sát đất -> luồng gió cánh dội lại làm áp tăng, baro báo THẤP hơn thật;
  // bỏ phần sai lệch "thấp hơn" để máy không bị đẩy ga nảy lên ngay trên mặt đất.
  void baro(const EstConfig& c, float baroOut, float wScale = 1.0f, bool gndEffect = false) {
    if (!init) { alt = baroOut; vz = 0; mdl_ = baroOut; init = true; return; }   // giữ bias đã học (đặt lại mốc khi ARM)
    float iir = c.baroIir < 1 ? 1 : c.baroIir;
    mdl_ += (alt - mdl_) / iir;                 // cùng bộ lọc với chip
    float e = baroOut - mdl_;
    if (gndEffect && e < 0) e = 0;
    innov = e;
    float T = c.baroDt;
    // Trung bình sai lệch (~2 s) và độ lệch chuẩn phần dao động quanh trung bình (~4 s), sàn 5 cm
    innovMean += (e - innovMean) * clampf(T / 2.0f, 0.0f, 1.0f);
    innovSd += (fabsf(e - innovMean) * 1.2533f - innovSd) * clampf(T / 4.0f, 0.0f, 1.0f);
    innovSd = clampf(innovSd, 0.05f, 3.0f);
    // Sai lệch lệch hẳn về một phía (bias accel vừa đổi: rung mạnh, nhiệt) -> tăng độ tin baro tới 3 lần
    boost = clampf(1.0f + (fabsf(innovMean) / innovSd - 1.5f), 1.0f, 3.0f);
    if (kf) {
      // Nhiễu đo = độ lệch chuẩn sai lệch baro đo được khi bay (luồng gió cánh, gió giật tự làm R lớn lên), chia cho
      // hệ số tin thêm (rung lớn / accel bão hòa / sai lệch lệch hẳn một phía). Sai lệch quá cổng: cắt (Huber), không bỏ.
      // Sàn 0,3 m: sai số baro có tương quan theo thời gian (áp động khi bay ngang, trôi nhiệt), không phải nhiễu trắng —
      // không có sàn thì Kalman tin baro quá mức (SITL rf_long_gap: lệch 0,77 m; có sàn: 0,24 m).
      float sdR = fmaxf(innovSd, 0.3f) / (wScale * boost), R = sdR * sdR;
      float S = ax.S(0, R), lim = kfGate * sqrtf(S);
      nisBaro = e * e / S;
      float d[3]; ax.update(0, clampf(e, -lim, lim), R, d);
      kfApply(d);
      return;
    }
    float lim = c.gate * innovSd + fabsf(innovMean);
    float eu = clampf(e, -lim, lim);
    float w = c.w * wScale * boost;
    float k1 = clampf(3.0f * w * T, 0.0f, 0.5f), k2 = 3.0f * w * w * T, k3 = w * w * w * T;
    alt  += k1 * eu;
    vz   += k2 * eu;
    bias -= k3 * eu;
    bias = clampf(bias, -2.0f, 2.0f);
    mdl_ += k1 * eu;                            // dịch cả lịch sử theo phần sửa
  }
  // Vận tốc đứng từ GPS Doppler (m/s, dương = lên). dt: khoảng giữa 2 mẫu GPS, gain: độ tin (1/s),
  // delayS: trễ GPS -> so với vận tốc ước lượng cùng thời điểm (lịch sử 10 ms), sửa cả lịch sử.
  void gpsVz(float vzGps, float dt, float gain = 1.5f, float delayS = 0.0f, float sd = 0.3f) {
    if (!init) return;
    int lag = (int)(delayS / 0.01f + 0.5f); if (lag > VH - 1) lag = VH - 1;
    float past = lag > 0 ? vzHist_[(vhN_ - lag + VH * 4) % VH] : vz;
    if (kf) {                                       // Doppler: độ lệch chuẩn từ sAcc của GPS; ngoài cổng thì bỏ
      float R = fmaxf(sd, 0.1f) * fmaxf(sd, 0.1f), y = vzGps - past, S = ax.S(1, R);
      nisVz = y * y / S;
      if (nisVz > kfGate * kfGate) return;
      float d[3]; ax.update(1, y, R, d); kfApply(d);
      return;
    }
    float k = clampf(gain * dt, 0.0f, 0.5f), d = (vzGps - past) * k;
    vz += d;
    for (auto& h : vzHist_) h += d;
  }
  void reset(float a) { alt = a; vz = 0; mdl_ = a; init = true; if (kf) { ax.p[0] = 0.01f; ax.p[1] = ax.p[2] = 0; } }
  // Máy đứng yên trên mặt đất (DISARM, hoặc đang tăng ga nhưng ga chưa đủ nhấc): biết chắc vận tốc đứng = 0
  // -> kéo vz về 0 và học bias accel nhanh. Nhờ vậy lúc cất cánh vz/bias đã đúng, không trôi lên/xuống.
  void zupt(float dt) {
    if (!init) return;
    if (kf) { float d[3]; ax.update(1, -vz, 0.05f * 0.05f, d); kfApply(d); return; }   // vận tốc đứng = 0 (σ 5 cm/s)
    float e = -vz;
    vz += e * clampf(4.0f * dt, 0.0f, 1.0f);
    bias -= e * 2.0f * dt;
    bias = clampf(bias, -2.0f, 2.0f);
    for (auto& h : vzHist_) h += e * clampf(4.0f * dt, 0.0f, 1.0f);
  }
};

// ---------------- Lọc baro: median 3 mẫu + PT1 ----------------
struct BaroFilter {
  float h[3] = {0, 0, 0}; int n = 0; float y = 0; bool init = false;
  float apply(float x, float dt, float hz = 8.0f) {
    h[n % 3] = x; n++;
    float m = x;
    if (n >= 3) { float a = h[0], b = h[1], c = h[2]; m = fmaxf(fminf(a, b), fminf(fmaxf(a, b), c)); }
    if (!init) { y = m; init = true; return y; }
    float rc = 1.0f / (6.2831853f * hz);
    y += dt / (rc + dt) * (m - y);
    return y;
  }
};

// ---------------- Tự học ga treo ----------------
struct HoverLearner {
  float est = 0.4f; float stableT = 0; bool learned = false;
  // thrLevel: ga đã quy về máy phẳng (thr * cos nghiêng)
  void update(float thrLevel, float vz, float tiltDeg, bool airborne, bool manualThrottle, float dt) {
    bool stable = airborne && manualThrottle && fabsf(vz) < 0.4f && tiltDeg < 15.0f && thrLevel > 0.12f && thrLevel < 0.85f;
    stableT = stable ? stableT + dt : 0;
    if (stableT > 1.5f) {                      // treo ổn định > 1,5 s mới học
      est += (thrLevel - est) * clampf(dt / 4.0f, 0.0f, 1.0f);   // hằng số thời gian ~4 s
      learned = true;
    }
  }
};

// ---------------- Bộ giữ độ cao ----------------
struct HoldConfig {
  float altP = 1.2f, velP = 0.12f, velI = 0.06f, climbMax = 2.0f, deadband = 0.07f;
  float accP = 0.0f, accI = 0.0f;   // vòng gia tốc trong (ga trên m/s²); 0 = tắt (giống bản cũ)
  float accMax = 4.0f;              // gia tốc đứng mong muốn tối đa (m/s²)
  float descMax = 1.2f;             // tốc độ hạ tối đa (m/s) — hạ nhanh vào luồng xoáy của chính cánh quạt gây lắc
  float climbAcc = 2.0f;            // gia tốc tối đa của lệnh leo/hạ (m/s²): gạt cần ga không làm giật ga
  float expo = 0.0f;                // MOT_THST_EXPO
  float altMax = 0;               // trần độ cao (m), 0 = không giới hạn
  float idle = 0.05f, tmax = 1.0f;
};

class Hold {
 public:
  bool active = false;
  float target = 0, neutral = 0.5f, velIntegral = 0, accIntegral = 0, climb = 0, velSp = 0, accSp = 0;
  float climbShaped = 0;            // lệnh leo sau khi giới hạn gia tốc

  // Vào AltHold không giật: giữ độ cao hiện tại, ga đầu ra bằng ga đang dùng,
  // và vị trí cần ga hiện tại trở thành "điểm giữa" (đứng yên).
  void engage(float alt, float thrNowLevel, float thrStick, float hover) {
    active = true;
    target = alt;
    neutral = clampf(thrStick, 0.2f, 0.8f);
    velIntegral = clampf(thrNowLevel - hover, -0.3f, 0.3f);
    accIntegral = 0; climbShaped = 0;
  }
  void disengage() { active = false; }

  // Trả về ga quy về máy phẳng (chưa bù nghiêng). Cần ga -> tốc độ leo.
  float update(const HoldConfig& c, float thrStick, float alt, float vz, float hover, float dt, float accMeas = 0) {
    float st = thrStick - neutral, db = c.deadband, cl;
    if (st > db) cl = (st - db) / fmaxf(1.0f - neutral - db, 0.05f) * c.climbMax;
    else if (st < -db) cl = (st + db) / fmaxf(neutral - db, 0.05f) * fminf(c.climbMax, c.descMax);
    else cl = 0;
    return updateRate(c, cl, alt, vz, hover, dt, accMeas);
  }

  // Điều khiển theo tốc độ leo cho trước (m/s, dương = lên).
  // accMeas: gia tốc đứng đo được (m/s², đã trừ bias) — dùng cho vòng gia tốc trong nếu accP/accI > 0.
  //   độ cao --P--> vận tốc --PI--> gia tốc mong muốn --(ga treo x (1 + a/g)) + PI theo sai lệch gia tốc--> ga
  // Vòng gia tốc phản ứng ngay khi lực đẩy thay đổi (gió giật, pin sụt, ga motor lệch) trước khi kịp sinh
  // sai lệch vận tốc/độ cao -> ít nhấp nhô hơn. Với accP = accI = 0 kết quả trùng bản cũ.
  float updateRate(const HoldConfig& c, float climbCmd, float alt, float vz, float hover, float dt, float accMeas = 0) {
    const float G = 9.80665f;
    float cmd = clampf(climbCmd, -fmaxf(c.descMax, 0.2f), c.climbMax);
    float dv = c.climbAcc * dt;                            // lệnh leo đổi dần, không nhảy bậc
    climbShaped = c.climbAcc > 0 ? clampf(cmd, climbShaped - dv, climbShaped + dv) : cmd;
    climb = climbShaped;
    if (c.altMax > 0 && target >= c.altMax && climb > 0) climb = climbShaped = 0;
    target += climb * dt;
    target = clampf(target, alt - 3.0f, alt + 3.0f);
    if (c.altMax > 0) target = fminf(target, c.altMax);
    velSp = clampf(c.altP * (target - alt) + climb, -fmaxf(c.descMax, fabsf(climb)), c.climbMax);
    float ve = velSp - vz;
    // Tính trong miền lực đẩy: T = T(treo)·(1 + a/g) + phần sửa của vòng gia tốc (quy đổi bằng độ dốc
    // dT/dga tại điểm treo để các hệ số vẫn mang nghĩa "ga"), rồi đổi ngược ra ga.
    float Th = thrustOf(hover, c.expo), slope = (1.0f - c.expo) + 2.0f * c.expo * hover;
    float k = Th / (G * fmaxf(slope, 0.05f));               // ga cho mỗi m/s² quanh điểm treo
    accSp = clampf((c.velP * ve + velIntegral) / fmaxf(k, 1e-3f), -c.accMax, c.accMax);
    float ae = accSp - accMeas;
    bool useAcc = c.accP > 0 || c.accI > 0;
    float corr = useAcc ? c.accP * ae + accIntegral : 0.0f;
    float T = Th * (1.0f + accSp / G) + slope * corr;
    float out = throttleOf(T, c.expo);
    bool satHi = out >= c.tmax, satLo = out <= c.idle;     // anti-windup
    if (!((satHi && ve > 0) || (satLo && ve < 0))) velIntegral = clampf(velIntegral + c.velI * ve * dt, -0.3f, 0.3f);
    if (useAcc && !((satHi && ae > 0) || (satLo && ae < 0))) accIntegral = clampf(accIntegral + c.accI * ae * dt, -0.2f, 0.2f);
    if (!useAcc) accIntegral = 0;
    return clampf(out, c.idle, c.tmax);
  }

  // Học ga treo khi đang AltHold ổn định: chuyển dần phần I (velIntegral) sang ga treo, đầu ra không đổi.
  // Trả về lượng ga treo thay đổi (cộng vào HoverLearner::est).
  float learnHover(float hover, float vz, float dt, float tau = 8.0f) {
    if (fabsf(velSp) > 0.25f || fabsf(vz) > 0.3f || fabsf(accSp) > 0.6f || hover <= 0.05f) return 0;
    float d = clampf(velIntegral * dt / tau, -0.002f, 0.002f);
    velIntegral -= d;
    return d;
  }
};

// Bù ga theo góc nghiêng: giữ lực nâng thẳng đứng không đổi
inline float tiltCompensate(float thrLevel, float tiltDeg, float tmax, float expo = 0.0f) {
  float c = cosf(clampf(tiltDeg, 0.0f, 60.0f) * 0.01745329f);
  return clampf(throttleOf(thrustOf(thrLevel, expo) / fmaxf(c, 0.6f), expo), 0.0f, tmax);   // bù lực đẩy, không phải ga
}

} // namespace Alt
