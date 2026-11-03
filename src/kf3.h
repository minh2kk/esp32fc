#pragma once
// Bộ lọc Kalman 3 trạng thái cho một trục: x = [vị trí, vận tốc, bias accel].
// Mô hình: p' = v, v' = a_đo − b, b' = nhiễu bước ngẫu nhiên. Tư thế lấy từ AHRS (Mahony) nên gia tốc đất đã biết ->
// mô hình tuyến tính: bộ lọc Kalman mở rộng (EKF) rút về đúng bộ lọc Kalman thường, tính chính xác, rẻ.
// Mỗi trục ngang (N, E) và trục đứng chạy một bộ riêng (các trục gần như độc lập khi tư thế đã biết).
//
// Ưu điểm so với bộ lọc bù hệ số cố định: độ tin từng cảm biến lấy từ sai số nó tự báo (GPS hAcc / sAcc) hoặc đo
// được (độ lệch chuẩn baro), hệ số sửa tự co giãn theo độ bất định hiện tại (vừa mất GPS -> tin GPS nhiều hơn khi có
// lại), loại mẫu bất thường theo thống kê (NIS) thay vì ngưỡng cứng, và báo được độ tin của chính ước lượng (σ).
// Thuần C++ (không phụ thuộc Arduino) — kiểm trên PC: test/sim_kf.cpp, SITL.
#include <math.h>

namespace Kf3 {

// Hiệp phương sai đối xứng 3x3: p[0]=P00 p[1]=P01 p[2]=P02 p[3]=P11 p[4]=P12 p[5]=P22
struct Axis {
  float p[6] = {1, 0, 0, 0.25f, 0, 0.04f};
  void init(float posVar, float velVar, float biasVar) { p[0] = posVar; p[1] = p[2] = p[4] = 0; p[3] = velVar; p[5] = biasVar; }
  // P = F P Fᵀ + Q,  F = [[1, dt, −dt²/2], [0, 1, −dt], [0, 0, 1]]
  // qa: mật độ phổ nhiễu gia tốc ((m/s²)²·s), qb: bước ngẫu nhiên bias ((m/s³)²·s)
  inline void predict(float dt, float qa, float qb) {
    const float h = -0.5f * dt * dt, g = -dt;
    const float a00 = p[0] + dt * p[1] + h * p[2], a01 = p[1] + dt * p[3] + h * p[4], a02 = p[2] + dt * p[4] + h * p[5];
    const float a11 = p[3] + g * p[4], a12 = p[4] + g * p[5];
    p[0] = a00 + dt * a01 + h * a02 + qa * dt * dt * dt * (1.0f / 3.0f);
    p[1] = a01 + g * a02 + qa * dt * dt * 0.5f;
    p[2] = a02;
    p[3] = a11 + g * a12 + qa * dt;
    p[4] = a12;
    p[5] = p[5] + qb * dt;
    if (p[0] > 1e6f) p[0] = 1e6f;                 // mất đo lâu: chặn để không tràn số
    if (p[3] > 1e4f) p[3] = 1e4f;
  }
  // Phương sai dự đoán của phép đo j (0 = vị trí, 1 = vận tốc) cộng nhiễu đo R
  inline float S(int j, float R) const { return (j == 0 ? p[0] : p[3]) + R; }
  // Cập nhật vô hướng: phép đo trạng thái j với sai lệch y, nhiễu R. Trả về phần sửa dx[3] (cộng vào trạng thái).
  inline void update(int j, float y, float R, float dx[3]) {
    const float c0 = j == 0 ? p[0] : p[1], c1 = j == 0 ? p[1] : p[3], c2 = j == 0 ? p[2] : p[4];
    const float s = (j == 0 ? p[0] : p[3]) + R;
    const float is = s > 1e-9f ? 1.0f / s : 0.0f;
    const float k0 = c0 * is, k1 = c1 * is, k2 = c2 * is;
    dx[0] = k0 * y; dx[1] = k1 * y; dx[2] = k2 * y;
    p[0] -= k0 * c0; p[1] -= k0 * c1; p[2] -= k0 * c2;
    p[3] -= k1 * c1; p[4] -= k1 * c2; p[5] -= k2 * c2;
    if (p[0] < 1e-6f) p[0] = 1e-6f;               // giữ dương (sai số làm tròn float)
    if (p[3] < 1e-6f) p[3] = 1e-6f;
    if (p[5] < 1e-8f) p[5] = 1e-8f;
  }
  float posSd() const { return sqrtf(p[0] > 0 ? p[0] : 0); }
  float velSd() const { return sqrtf(p[3] > 0 ? p[3] : 0); }
};

}  // namespace Kf3
