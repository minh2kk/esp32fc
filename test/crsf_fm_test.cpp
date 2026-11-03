// Kiểm tra chuỗi FM gửi về tay điều khiển: g++ -std=c++17 -Isrc test/crsf_fm_test.cpp -o fmt && ./fmt
#include "crsf_fm.h"
#include <cstdio>
#include <cstring>
static int bad = 0;
static void chk(const char* want, const char* mode, bool hl, bool armed, int info, bool home, float d, float rel, float rem, uint32_t ms) {
  char s[24]; CrsfFm::format(s, sizeof(s), mode, hl, armed, info, home, d, rel, rem, ms);
  bool ok = !strcmp(s, want) && strlen(s) <= 14;
  printf("%s  %-14s (mong đợi %s)\n", ok ? "ĐÚNG" : "SAI ", s, want); if (!ok) bad++;
}
int main() {
  chk("ANGL*", "ANGL", false, false, 2, true, 57, 0, 200, 0);         // chưa ARM: chỉ chế độ + *
  chk("POSH 57m@12", "POSH", false, true, 1, true, 57.3f, 5, -1, 0);  // home thẳng trước mặt
  chk("POSH 57m@6", "POSH", false, true, 1, true, 57, 180, -1, 0);    // sau lưng
  chk("RTH 120m@3", "RTH", false, true, 1, true, 120, 95, -1, 0);     // bên phải
  chk("ALTH 8m@9", "ALTH", false, true, 1, true, 8, -88, -1, 0);      // bên trái (âm)
  chk("MISNH 1.2k@11", "MISN", true, true, 1, true, 1234, 330, -1, 0);
  chk("POSH 57m@4", "POSH", false, true, 2, true, 57, 120, 200, 1000); // chế độ 2, pha home
  chk("POSH 3:20", "POSH", false, true, 2, true, 57, 120, 200, 3000);  // chế độ 2, pha thời gian
  chk("POSH 12m", "POSH", false, true, 2, true, 57, 120, 725, 3000);   // > 10 phút: phút
  chk("ANGL 0:45", "ANGL", false, true, 2, false, 0, 0, 45, 0);        // không có home: chỉ thời gian
  chk("ANGL", "ANGL", false, true, 1, false, 0, 0, 45, 0);             // không home, chế độ 1
  chk("LAND", "LAND", false, true, 0, true, 57, 0, 30, 0);             // tắt thêm thông tin
  printf(bad ? "\n%d SAI\n" : "\nTất cả đúng\n", bad); return bad;
}
