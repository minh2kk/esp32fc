// Kiểm tra mavlink_codec.h với pymavlink (test/mav_check.py).
//   enc: in ra các gói do firmware tạo (hex)  |  dec <hex>: giải mã gói do pymavlink tạo
#include "mavlink_codec.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
using namespace Mav;
static uint8_t seq = 0;
static void out(uint32_t id, const W& w) { uint8_t b[300]; int n = frame(b, seq, 1, 1, id, w); for (int i = 0; i < n; i++) printf("%02x", b[i]); printf("\n"); }
int main(int argc, char** argv) {
  if (argc > 1 && !strcmp(argv[1], "enc")) {
    { W w; w.at<uint32_t>(0, 4).at<uint8_t>(4, 2).at<uint8_t>(5, 0).at<uint8_t>(6, 129).at<uint8_t>(7, 4).at<uint8_t>(8, 3); out(HEARTBEAT, w); }
    { W w; w.at<uint32_t>(0, 0x2F).at<uint32_t>(4, 0x2F).at<uint32_t>(8, 0x2B).at<uint16_t>(12, 350).at<uint16_t>(14, 15420).at<int16_t>(16, -1).at<int8_t>(30, 63); out(SYS_STATUS, w); }
    { W w; w.at<uint32_t>(0, 123456).at<float>(4, 0.1f).at<float>(8, -0.2f).at<float>(12, 3.0f).at<float>(16, 0.01f).at<float>(20, 0.02f).at<float>(24, -0.03f); out(ATTITUDE, w); }
    { W w; w.at<uint32_t>(0, 5000).at<int32_t>(4, 210123456).at<int32_t>(8, 1058765432).at<int32_t>(12, 25300).at<int32_t>(16, 12000).at<int16_t>(20, 150).at<int16_t>(22, -75).at<int16_t>(24, 10).at<uint16_t>(26, 27000); out(GLOBAL_POSITION_INT, w); }
    { W w; w.at<uint64_t>(0, 99000000ULL).at<int32_t>(8, 210123456).at<int32_t>(12, 1058765432).at<int32_t>(16, 25300).at<uint16_t>(20, 90).at<uint16_t>(22, 150).at<uint16_t>(24, 320).at<uint16_t>(26, 9000).at<uint8_t>(28, 3).at<uint8_t>(29, 14).at<uint32_t>(34, 1200); out(GPS_RAW_INT, w); }
    { W w; w.at<float>(4, 3.2f).at<float>(8, 12.5f).at<float>(12, -0.4f).at<int16_t>(16, 270).at<uint16_t>(18, 45); out(VFR_HUD, w); }
    { W w; w.at<uint32_t>(0, 7).at<uint16_t>(4, 1500).at<uint16_t>(6, 1501).at<uint16_t>(8, 1000).at<uint16_t>(18, 1999).at<uint8_t>(40, 16).at<uint8_t>(41, 200); out(RC_CHANNELS, w); }
    { W w; w.at<int32_t>(0, -1).at<int32_t>(4, -1).at<int16_t>(8, 32767); for (int i = 0; i < 10; i++) w.at<uint16_t>(10 + 2 * i, i < 4 ? 3850 : 65535); w.at<int16_t>(30, -1).at<uint8_t>(34, 1).at<int8_t>(35, 55).at<int32_t>(36, 240); out(BATTERY_STATUS, w); }
    { W w; w.at<int32_t>(0, 210123456).at<int32_t>(4, 1058765432).at<int32_t>(8, 13300).at<float>(24, 1.0f); out(HOME_POSITION, w); }
    { W w; w.at<uint64_t>(0, 4 | 2 | 8192).at<uint32_t>(16, 0x01020300).at<uint16_t>(34, 0x4643); out(AUTOPILOT_VERSION, w); }
    { W w; w.at<float>(0, 42.5f).at<uint16_t>(4, 257).at<uint16_t>(6, 8).str(8, "RATE_RLL_P", 16).at<uint8_t>(24, 9); out(PARAM_VALUE, w); }
    { W w; w.at<uint16_t>(0, 3).at<uint8_t>(2, 255).at<uint8_t>(3, 190).at<uint8_t>(4, 0); out(MISSION_REQUEST_INT, w); }
    { W w; w.at<float>(0, 5).at<int32_t>(16, 210123456).at<int32_t>(20, 1058765432).at<float>(24, 15).at<uint16_t>(28, 2).at<uint16_t>(30, 16).at<uint8_t>(32, 255).at<uint8_t>(33, 190).at<uint8_t>(34, 6).at<uint8_t>(36, 1); out(MISSION_ITEM_INT, w); }
    { W w; w.at<uint16_t>(0, 5).at<uint8_t>(2, 255).at<uint8_t>(3, 190); out(MISSION_COUNT, w); }
    { W w; w.at<uint8_t>(0, 255).at<uint8_t>(1, 190).at<uint8_t>(2, 0); out(MISSION_ACK, w); }
    { W w; w.at<uint16_t>(0, 2).at<uint16_t>(2, 5).at<uint8_t>(4, 2); out(MISSION_CURRENT, w); }
    { W w; w.at<uint16_t>(0, 400).at<uint8_t>(2, 2).at<uint8_t>(8, 255).at<uint8_t>(9, 190); out(COMMAND_ACK, w); }
    { W w; w.at<uint8_t>(0, 4).str(1, "Pin chỉ còn ~40 s — RTH", 50).at<uint16_t>(51, 0); out(STATUSTEXT, w); }
    { W w; w.at<uint8_t>(1, 2); out(EXTENDED_SYS_STATE, w); }
    return 0;
  }
  // dec
  Parser p; Msg m; char* h = argv[2]; int n = strlen(h) / 2;
  for (int i = 0; i < n; i++) { unsigned v; sscanf(h + 2 * i, "%2x", &v); if (p.push((uint8_t)v, m)) {
    printf("id=%u sys=%u ", m.id, m.sys);
    switch (m.id) {
      case PARAM_SET: { char id[17] = {}; memcpy(id, m.p + 6, 16); printf("PARAM_SET %s=%g ts=%u type=%u\n", id, rd<float>(m, 0), m.p[4], m.p[22]); break; }
      case PARAM_REQUEST_READ: { char id[17] = {}; memcpy(id, m.p + 4, 16); printf("PARAM_REQUEST_READ idx=%d id=%s\n", rd<int16_t>(m, 0), id); break; }
      case MISSION_ITEM_INT: printf("MISSION_ITEM_INT seq=%u cmd=%u frame=%u p1=%g lat=%d lon=%d z=%g mtype=%u\n", rd<uint16_t>(m, 28), rd<uint16_t>(m, 30), m.p[34], rd<float>(m, 0), rd<int32_t>(m, 16), rd<int32_t>(m, 20), rd<float>(m, 24), m.p[37]); break;
      case MISSION_COUNT: printf("MISSION_COUNT n=%u mtype=%u\n", rd<uint16_t>(m, 0), m.p[4]); break;
      case COMMAND_LONG: printf("COMMAND_LONG cmd=%u p1=%g p7=%g\n", rd<uint16_t>(m, 28), rd<float>(m, 0), rd<float>(m, 24)); break;
      case FOLLOW_TARGET: printf("FOLLOW_TARGET lat=%d lon=%d alt=%g vel=%g,%g est=%u\n", rd<int32_t>(m, 16), rd<int32_t>(m, 20), rd<float>(m, 24), rd<float>(m, 28), rd<float>(m, 32), m.p[92]); break;
      case HEARTBEAT: printf("HEARTBEAT type=%u autopilot=%u\n", m.p[4], m.p[5]); break;
      case PARAM_REQUEST_LIST: printf("PARAM_REQUEST_LIST\n"); break;
      default: printf("len=%u\n", m.len);
    }
  } }
  printf("crcErr=%u\n", p.crcErr);
}
