// Kiểm tra bộ ghi chuyến bay nhẹ (src/flightrec.cpp) trên PC: ghi 10 Hz, lưu flash khi DISARM, FC khởi động lại giữa
// trời (RTC còn, RAM mất) -> lưu + báo, quay vòng 8 ô / khối, rút pin giữa lúc lưu, JSON hợp lệ.
//   g++ -O2 -std=c++17 -Itest/frec_shim -Itest/bb_shim -Isrc test/frec_test.cpp src/flightrec.cpp src/params.cpp -o frt && ./frt
#include "flightrec.h"
#include "state.h"
#include "params.h"
#include <esp_partition.h>
#include <esp_system.h>
#include <cstdarg>
#include <vector>
#include <string>

esp_partition_t gTestPart = {0}; std::vector<uint8_t> gTestFlash; int gTestErases = 0; int gTestMaps = 0; long gTestCutOps = -1;
FcData gFc; ImuData gImu; AttData gAtt; BaroData gBaro; MagData gMag; GpsData gGps; RangeFlowData gRf; RcData gRc;
BattData gBatt; CalData gCal; MotorTest gMotorTest; portMUX_TYPE gRcMux, gGpsMux, gRfMux;
static std::string lastMsg;
void msgPush(uint8_t sev, const char* fmt, ...) {
  char b[400]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
  lastMsg = b; printf("    [FC %u] %s\n", sev, b);
}
static int bad = 0;
static void check(bool ok, const char* what) { printf("  %-62s %s\n", what, ok ? "ĐÚNG" : "SAI"); if (!ok) bad++; }
static void run(float s) { for (float t = 0; t < s; t += 0.01f) { gTestMs += 10; FlightRec::service(); } }
static void fly(float s, float cell0, float cell1) {
  gFc.armed = true; gFc.airborne = true; gRc.link = true;
  for (float t = 0; t < s; t += 0.01f) {
    float k = t / s; gBatt.cellV = cell0 + (cell1 - cell0) * k; gBatt.crit = gBatt.cellV < 3.3f;
    for (int i = 0; i < 4; i++) gFc.motor[i] = 0.5f + 0.5f * k;
    gAtt.roll = 10 * sinf(t); gFc.altEst = 5 + t * 0.1f; gFc.throttle = gFc.motor[0];
    gTestMs += 10; FlightRec::service();
    if ((int)(t * 100) % 300 == 0) FlightRec::note(t > s * 0.8f ? 2 : 0, t > s * 0.8f ? "PIN NGUY HIỂM \"test\"" : "info");
  }
}
static int count(const std::string& s, const char* k) { int n = 0; for (size_t p = 0; (p = s.find(k, p)) != std::string::npos; p++) n++; return n; }

int main() {
  for (int i = 0; i < PARAM_COUNT; i++) P[i] = PARAM_DEFS[i].def;
  gTestPart.size = 16 * 0x10000; gTestFlash.assign(gTestPart.size, 0xFF);
  gTestReset = ESP_RST_POWERON; FlightRec::begin();
  printf("1) Bay 60 s, DISARM bằng công tắc -> lưu flash ngay\n");
  fly(60, 3.9f, 3.6f); gFc.armed = false; gFc.disarmWhy = 1; gFc.disarmAir = false; run(1);
  std::string L = FlightRec::listJson().c_str();
  check(count(L, "\"seq\"") == 1 && L.find("công tắc ARM") != std::string::npos, "danh sách có 1 bản ghi, lý do công tắc");
  std::string J = FlightRec::getJson(1).c_str();
  { size_t a = J.find("\"f\":["), b = J.find("]],\"m\""); std::string F = J.substr(a, b - a);
    check(count(F, "],[") + 1 == 200, "bản ghi giữ đúng 200 khung (20 s cuối)"); }
  check(J.find("\\\"test\\\"") != std::string::npos, "thông báo có dấu ngoặc kép được thoát đúng trong JSON");
  printf("2) Bay 30 s rồi FC khởi động lại giữa trời (sụt áp): RAM mất, RTC còn\n");
  fly(30, 3.5f, 3.1f);
  gFc = FcData(); gTestReset = ESP_RST_BROWNOUT; FlightRec::begin();
  check(lastMsg.find("ĐANG BAY") != std::string::npos && lastMsg.find("Brownout") != std::string::npos, "báo đỏ: khởi động lại khi đang bay, lý do Brownout");
  check(std::string(FlightRec::alert()).find("3.1") != std::string::npos, "tóm tắt có điện áp ngay trước lúc mất");
  L = FlightRec::listJson().c_str();
  check(count(L, "\"seq\"") == 2 && L.find("\"inFlight\":1") != std::string::npos, "bản ghi thứ 2 đánh dấu khởi động lại khi đang bay");
  printf("3) Khởi động lại lần nữa (bình thường): không báo lại, không lưu trùng\n");
  lastMsg.clear(); gTestReset = ESP_RST_SW; FlightRec::begin();
  check(lastMsg.empty() && count(std::string(FlightRec::listJson().c_str()), "\"seq\"") == 2, "không báo lại / không lưu trùng");
  printf("4) Thêm 9 chuyến -> quay vòng (8 ô / khối): còn bản mới nhất, không lỗi\n");
  for (int i = 0; i < 9; i++) { fly(5, 4.0f, 3.9f); gFc.armed = false; gFc.disarmWhy = 5; run(1); }
  L = FlightRec::listJson().c_str();
  check(count(L, "\"seq\"") >= 1 && L.find("\"seq\":11") == 2, "bản ghi mới nhất (#11) đứng đầu danh sách");
  printf("5) Rút pin giữa lúc lưu (sau 1 lần ghi flash): bản dở bị bỏ qua, các bản khác còn nguyên\n");
  int before = count(L, "\"seq\"");
  fly(5, 4.0f, 3.9f); gFc.armed = false; gTestCutOps = 1; run(1); gTestCutOps = -1;
  L = FlightRec::listJson().c_str();
  check(count(L, "\"seq\"") == before, "số bản ghi hợp lệ không đổi, không có bản hỏng");
  printf("6) Khởi động lại do Brownout khi không còn bản ghi đang bay: vẫn báo lý do khởi động lại\n");
  lastMsg.clear(); gTestReset = ESP_RST_BROWNOUT; FlightRec::begin();
  check(lastMsg.find("Brownout") != std::string::npos || lastMsg.find("ĐANG") != std::string::npos, "báo lý do khởi động lại");
  printf(bad ? "\nCÓ %d LỖI\n" : "\nTất cả đúng\n", bad);
  return bad ? 1 : 0;
}
