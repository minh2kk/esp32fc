// Chạy dịch vụ MAVLink thật (src/mavlink.cpp + mission.cpp + params.cpp) trên PC, nói chuyện qua UDP thật với
// pymavlink (test/mav_sitl.py). Giả lập máy đang bay MISSION để kiểm MISSION_CURRENT / ITEM_REACHED.
#include "state.h"
#include "params.h"
#include "mavlink.h"
#include "missionstore.h"
#include <cstdarg>
#include <thread>
ImuData gImu; AttData gAtt; BaroData gBaro; MagData gMag; GpsData gGps; RangeFlowData gRf; RcData gRc; BattData gBatt; FcData gFc; CalData gCal; MotorTest gMotorTest;
portMUX_TYPE gRcMux, gGpsMux, gRfMux;
void msgPush(uint8_t sev, const char* fmt, ...) {
  char b[160]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
  printf("[FC %c] %s\n", "IWE"[sev], b); fflush(stdout); Mavlink::statusText(sev, b);
}
int main(int argc, char** argv) {
  paramsBegin(); MissionStore::begin(); Mavlink::begin();
  gImu.ok = true; gBaro.ok = true; gMag.ok = true; gGps.ok = gGps.fix = true; gGps.fixType = 3; gGps.sats = 14; gGps.lat = 21.0285; gGps.lon = 105.8542; gGps.alt = 20;
  gBatt.voltage = 15.6f; gBatt.cells = 4; gBatt.cellV = 3.9f; gBatt.pct = 70; gFc.homeLat = 21.0285; gFc.homeLon = 105.8542; gRc.link = true;
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)atoi(argv[1]) * 1000) {
    float t = (millis() - t0) * 1e-3f;
    gAtt.roll = 10 * sinf(t); gAtt.yaw = fmodf(t * 20, 360) - 180; gFc.altEst = 12.3f;
    // sau khi có mission: giả lập bay MISSION, mỗi 1 s tới 1 điểm
    if (MissionStore::count() >= 3 && t > 6) { gFc.navMode = 1; gFc.misIdx = std::min<int>((int)(t - 6), MissionStore::count() - 1); gFc.mode = MODE_MISSION; gFc.armed = true; }
    Mavlink::loop();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  // Kiểm tra mission đã lưu vào "NVS"
  Mis::Plan p; MissionStore::get(p);
  printf("FC: mission trong bộ nhớ: %u điểm\n", p.n);
  for (int i = 0; i < p.n; i++) printf("  #%d lat %.7f lon %.7f cao %.1f chờ %.0f %s\n", i + 1, p.wp[i].lat, p.wp[i].lon, p.wp[i].alt, p.wp[i].holdS, p.wp[i].act ? "HẠ CÁNH" : "");
  printf("FC: gửi %u gói, nhận %u gói\n", Mavlink::txCount(), Mavlink::rxCount());
  printf("FC: RATE_RLL_P = %.1f, ALT_P = %.2f, follow: ", PRM(RATE_RLL_P), PRM(ALT_P));
  double la, lo; float vn, ve; uint32_t age; if (MissionStore::getFollow(la, lo, vn, ve, age)) printf("%.6f %.6f v %.2f/%.2f\n", la, lo, vn, ve); else printf("không có\n");
}
