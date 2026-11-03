#pragma once
// Chuỗi chế độ bay (cảm biến FM trên EdgeTX) kèm thông tin về home / pin. Thuần C để kiểm trên PC (test/crsf_fm_test.cpp).
// EdgeTX chỉ giữ ~14 ký tự của chuỗi FM nên định dạng rất gọn:
//   "POSH 57m@4"   cách home 57 m, home ở hướng 4 giờ so với mũi máy (12 = thẳng trước mặt, 6 = sau lưng)
//   "RTH 1.2k@12"  > 1000 m tính bằng km
//   "POSH 3:20"    thời gian bay còn lại tới BATT_CRIT (chế độ 2 xen kẽ mỗi 2,5 s với thông tin home)
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

namespace CrsfFm {

// info: 0 chỉ chế độ, 1 + home, 2 + home xen kẽ thời gian pin còn lại
// relDeg: hướng về home so với mũi máy (độ, 0 = thẳng trước, + = bên phải); remainS < 0 = chưa biết
inline int format(char* out, size_t n, const char* mode, bool headless, bool armed, int info,
                  bool homeOk, float dist, float relDeg, float remainS, uint32_t ms) {
  int w = snprintf(out, n, "%s%s%s", mode, headless && armed ? "H" : "", armed ? "" : "*");
  if (!armed || info <= 0 || w < 0 || (size_t)w >= n) return w;
  bool haveT = info >= 2 && remainS >= 0;
  bool showT = haveT && (!homeOk || ((ms / 2500) & 1));
  if (showT) {
    int s = (int)(remainS + 0.5f);
    if (s >= 600) w += snprintf(out + w, n - w, " %dm", s / 60);
    else w += snprintf(out + w, n - w, " %d:%02d", s / 60, s % 60);
  } else if (homeOk) {
    float r = fmodf(relDeg, 360.0f); if (r < 0) r += 360.0f;
    int c = (int)(r / 30.0f + 0.5f) % 12; if (c == 0) c = 12;
    if (dist < 999.5f) w += snprintf(out + w, n - w, " %dm@%d", (int)(dist + 0.5f), c);
    else w += snprintf(out + w, n - w, " %.1fk@%d", dist / 1000.0f, c);
  }
  return w;
}

}  // namespace CrsfFm
