// Kiểm tra blackbox trên PC: mã hóa 'Q', dựng lại khung 'S' khi đầu phiên bị ghi đè, flash nhiều bản ghi (vòng),
// khởi động lại, hết chỗ xóa chuyến cũ nhất, đọc bản ghi định dạng cũ. Giải mã bằng chính bbParse của trang web.
//   g++ -O2 -std=c++17 -DBB_HOST_TEST -Itest/bb_shim -Itest/host_shim -Isrc test/bb_codec_test.cpp src/blackbox.cpp src/params.cpp -o bbt
//   ./bbt <thư mục ra> && node test/bb_codec_check.js <thư mục ra>
#include "blackbox.h"
#include "params.h"
#include "state.h"
#include <cstdio>
#include <cstdarg>
#include <esp_partition.h>
#include <cmath>
#include <vector>
#include <string>

size_t gTestPsram = 0; esp_partition_t gTestPart = {0}; std::vector<uint8_t> gTestFlash; int gTestErases = 0; int gTestMaps = 0; long gTestCutOps = -1;
FcData gFc; ImuData gImu; AttData gAtt; BaroData gBaro; MagData gMag; GpsData gGps; RangeFlowData gRf; RcData gRc;
BattData gBatt; CalData gCal; MotorTest gMotorTest; portMUX_TYPE gRcMux, gGpsMux, gRfMux;
static bool quiet = false;
void msgPush(uint8_t sev, const char* fmt, ...) { if (quiet) return; va_list a; va_start(a, fmt); printf("    [FC %u] ", sev); vprintf(fmt, a); printf("\n"); va_end(a); }

static std::string outDir;
static FILE* expF = nullptr;
static uint32_t tUs = 1000;
static unsigned rs = 5;
static int32_t rnd(int m) { rs = rs * 1103515245u + 12345u; return (int32_t)((rs >> 8) % (2 * m + 1)) - m; }

// Một phiên: n khung, giá trị gần giống bay thật (nhanh: gyro/PID/motor/accel; chậm: pin, baro, cờ...)
static void flight(int id, int n) {
  P[0] = 1000.0f + id;                         // dấu phiên trong bảng tham số
  gFc.armed = true;
  Blackbox::sessionStart(3200, 2);
  fprintf(expF, "S %d %d\n", id, n);
  int32_t v[Blackbox::NF];
  for (int k = 0; k < n; k++) {
    tUs += 625 + rnd(3);
    float t = k / 1600.0f;
    v[0] = (int32_t)tUs;
    for (int a = 0; a < 3; a++) {
      v[1 + a] = (int32_t)(1500 * sinf(6.28f * (2 + a) * t) + 300 * sinf(6.28f * 210 * t)) + rnd(40);
      v[4 + a] = (int32_t)(1500 * sinf(6.28f * (2 + a) * t)) + rnd(5);
      v[7 + a] = (int32_t)(1600 * sinf(6.28f * (2 + a) * t + 0.1f));
      v[10 + a] = rnd(300); v[13 + a] = (k / 50) * 7; v[16 + a] = rnd(2000); v[19 + a] = (int32_t)(200 * cosf(6.28f * 2 * t));
    }
    for (int m = 0; m < 4; m++) v[22 + m] = 400 + rnd(120);
    v[26] = 400 + (k / 400);
    for (int a = 0; a < 3; a++) v[27 + a] = (a == 2 ? 1000 : 0) + rnd(3000);
    v[30] = v[4] / 3; v[31] = v[5] / 3; v[32] = (k / 100) % 3600;
    for (int f = 33; f < Blackbox::NF; f++) v[f] = (k / (40 + f)) * (f - 30) - id;      // trường chậm
    v[40] = 8 | 128 | ((k / 1000) & 1 ? 32 : 0);                                         // cờ
    Blackbox::log(v);
    if (k % 97 == 0 || k == n - 1) {           // lưu mẫu kỳ vọng (mỗi 97 khung + khung cuối) cho bộ kiểm tra JS
      fprintf(expF, "F %d %d", id, k); for (int f = 0; f < Blackbox::NF; f++) fprintf(expF, " %d", v[f]); fprintf(expF, "\n");
    }
  }
  Blackbox::sessionEnd();
  gFc.armed = false;
}
static void save() { Blackbox::loop(); if (Blackbox::busy()) Blackbox::testDoSave(); }
static void download(int src, const char* name) {
  size_t len = Blackbox::openDownload(src);
  std::string p = outDir + "/" + name; FILE* f = fopen(p.c_str(), "wb");
  std::vector<uint8_t> b(len); size_t got = 0;
  while (got < len) { size_t n = Blackbox::readDownload(b.data() + got, std::min<size_t>(1460, len - got), got); if (!n) break; got += n; }
  fwrite(b.data(), 1, got, f); fclose(f);
  if (src == 1 && gTestMaps != 0) printf("  !! flash vẫn đang ánh xạ sau khi tải xong (%d)\n", gTestMaps);
  Blackbox::Status s; Blackbox::status(s);
  printf("  -> %-22s %7zu byte | flash: %u chuyến, %u KB | RAM %u KB, chưa lưu %u KB\n", name, got, (unsigned)s.flights, (unsigned)(s.saved >> 10), (unsigned)(s.used >> 10), (unsigned)(s.unsaved >> 10));
}

int main(int argc, char** argv) {
  outDir = argc > 1 ? argv[1] : ".";
  expF = fopen((outDir + "/expected.txt").c_str(), "w");
  for (int i = 0; i < PARAM_COUNT; i++) P[i] = PARAM_DEFS[i].def;
  P[PRM_BB_SAVE] = 1;
  // RAM 400 KB, flash 16 khối 64 KB (1 MB) để thử ghi đè và quay vòng nhanh
  gTestPsram = (1536u << 10) + (400u << 10);
  gTestPart.size = 16 * 0x10000; gTestFlash.assign(gTestPart.size, 0xFF);
  Blackbox::begin();
  printf("1) Chuyến 1 (3000 khung) rồi DISARM -> lưu\n");
  flight(1, 3000); save(); download(1, "f1_flash.bbl");
  printf("2) Chuyến 2 dài 14000 khung (> RAM 400 KB): khung 'S' của chính nó bị ghi đè\n");
  flight(2, 14000); save(); download(0, "f2_ram.bbl"); download(1, "f2_flash.bbl");
  printf("3) Tắt nguồn, bật lại: RAM trống, flash phải còn đủ 2 chuyến\n");
  Blackbox::testReboot(); download(1, "f3_flash_reboot.bbl");
  printf("4) Chuyến 3, 4, 5, 6 (mỗi chuyến 6000 khung, lưu sau mỗi chuyến) -> hết chỗ, xóa chuyến cũ nhất, quay vòng\n");
  for (int id = 3; id <= 6; id++) { flight(id, 6000); save(); }
  download(1, "f4_flash.bbl");
  printf("5) Hai lần ARM ngắn liền nhau rồi mới lưu (BB_SAVE=0 rồi Lưu tay)\n");
  P[PRM_BB_SAVE] = 0; flight(7, 900); save(); flight(8, 1200); save();
  String err; bool ok = Blackbox::saveNow(err); save(); printf("  Lưu tay: %s %s\n", ok ? "ok" : "lỗi", err.c_str());
  download(1, "f5_flash.bbl");
  ok = Blackbox::saveNow(err); printf("  Lưu tay lần 2 (không có gì mới): %s — %s\n", ok ? "ok?" : "từ chối đúng", err.c_str());
  printf("6) Tắt nguồn lần nữa rồi đọc lại\n");
  Blackbox::testReboot(); download(1, "f6_flash_reboot.bbl");
  printf("8) Chuyến 9 dài (7000 khung = 4,4 s, phần cuối 1,5 s lưu trước thành bản ghi riêng) -> web nối lại 1 phiên\n");
  Blackbox::testTail(1.5f); P[PRM_BB_SAVE] = 1;
  flight(9, 7000); save(); download(1, "f7_flash_split.bbl");
  printf("9) Chuyến 10: rút pin khi đang ghi PHẦN CUỐI (sau 15 lần ghi/xóa) -> còn phần cuối ghi dở\n");
  flight(10, 7000); gTestCutOps = 15; save(); gTestCutOps = -1;
  quiet = true; Blackbox::testReboot(); quiet = false; download(1, "f8_cut_tail.bbl");
  printf("10) Chuyến 11: rút pin khi đang ghi PHẦN ĐẦU -> phần cuối đủ, phần đầu dở\n");
  flight(11, 7000); gTestCutOps = 60; save(); gTestCutOps = -1;
  quiet = true; Blackbox::testReboot(); quiet = false; download(1, "f9_cut_head.bbl");
  {
    Blackbox::Status s; Blackbox::status(s);
    printf("   bản ghi dở trên flash: %u\n", (unsigned)s.partial);
  }
  fclose(expF);
  // 7) Bản ghi định dạng cũ (BBX2) trên flash: phải đọc được sau khi nạp firmware mới
  gTestFlash.assign(gTestPart.size, 0xFF);
  const char* old = "ESP-OLD-DATA-0123456789";
  uint32_t h[8] = {0x32584242, (uint32_t)strlen(old), 0, 1600, 100, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF};
  memcpy(&gTestFlash[0], h, 32); memcpy(&gTestFlash[4096], old, strlen(old));
  quiet = true; Blackbox::testReboot(); quiet = false;
  Blackbox::Status s; Blackbox::status(s);
  size_t len = Blackbox::openDownload(1); std::vector<uint8_t> b(len); Blackbox::readDownload(b.data(), len, 0);
  bool legacyOk = s.flights == 1 && len >= strlen(old) && !memcmp(b.data() + len - strlen(old), old, strlen(old));
  printf("7) Log định dạng cũ (BBX2) còn trong flash sau khi nạp firmware mới: %s\n", legacyOk ? "đọc được — ĐÚNG" : "SAI");
  printf("   (xóa flash %d lần khối 64 KB trong toàn bộ thử nghiệm)\n", gTestErases);
  return legacyOk ? 0 : 1;
}
