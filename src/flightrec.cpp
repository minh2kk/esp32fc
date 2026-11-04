// Bộ ghi chuyến bay nhẹ — xem flightrec.h
#include "flightrec.h"
#include "state.h"
#include "params.h"
#include "config.h"
#include <esp_partition.h>
#include <esp_rom_crc.h>
#include <esp_system.h>
#include <esp_attr.h>
#if __has_include(<esp_core_dump.h>)
#include <esp_core_dump.h>
#define FR_COREDUMP 1
#endif

namespace FlightRec {
namespace {

constexpr int NFR = 200;                        // 20 s ở 10 Hz
constexpr int NMSG = 8, MLEN = 93;
constexpr uint32_t MAGIC = 0x31545246 /* "FRT1" */, VER = 1, SMAGIC = 0x32435246 /* "FRC2" */;
constexpr uint32_t BLK = 0x10000, SLOT = 0x2000, NSLOT = BLK / SLOT;

// Cờ mỗi khung
enum : uint16_t { F_ARMED = 1, F_AIR = 2, F_FS = 4, F_LASER = 8, F_POSH = 16, F_RTH = 32, F_ARTH = 64, F_ALAND = 128,
                  F_BWARN = 256, F_BCRIT = 512, F_C1BK = 1024, F_C0TK = 2048, F_VIB = 4096, F_SAT = 8192, F_LINK = 16384,
                  F_LANDED = 32768 };
struct __attribute__((packed)) Frame {
  uint16_t t;                                   // 0,1 s từ lúc ARM
  uint16_t cellmV;
  uint8_t m[4];                                 // motor 0..255
  int16_t roll, pitch;                          // 0,1°
  int16_t alt, vz;                              // dm (baro + accel), cm/s
  uint8_t thr, mode;                            // ga thực ra motor 0..255, chế độ bay
  uint16_t flags;
};
struct Msg { uint16_t t; uint8_t sev; char text[MLEN]; };
struct Rtc {
  uint32_t magic, ver;
  uint32_t n, msgN;                             // tổng số khung / thông báo đã ghi (vòng)
  uint8_t armed, air, why, crash;               // đang ARM; DISARM lúc đang bay; lý do DISARM; loại va chạm
  uint16_t minCellmV; uint8_t maxMot, saved;
  uint32_t flightMs;
  Frame f[NFR];
  Msg m[NMSG];
  uint32_t magic2;
};
struct SlotHdr { uint32_t magic, seq, size, crc; uint8_t reset, inFlight, rsv[2]; uint32_t pc; char task[16]; };

RTC_NOINIT_ATTR Rtc rtc;                        // giữ qua khởi động lại CPU (không qua mất điện)
const esp_partition_t* part = nullptr;
uint32_t base = 0, nextSeq = 1;
uint32_t armMs = 0, tS = 0, disarmMs = 0;
bool prevArmed = false, pendingSave = false;
char alertBuf[220] = "";

bool rtcValid() { return rtc.magic == MAGIC && rtc.magic2 == ~MAGIC && rtc.ver == VER && rtc.msgN < 100000 && rtc.n < 1000000; }
void rtcInit() { memset(&rtc, 0, sizeof(rtc)); rtc.magic = MAGIC; rtc.magic2 = ~MAGIC; rtc.ver = VER; rtc.saved = 1; rtc.minCellmV = 0xFFFF; }

const char* resetName(int r) {
  switch (r) {
    case ESP_RST_POWERON: return "Bật nguồn";
    case ESP_RST_SW: return "Phần mềm (OTA / nút khởi động lại)";
    case ESP_RST_PANIC: return "Lỗi phần mềm (Panic)";
    case ESP_RST_INT_WDT: return "Treo ngắt (Interrupt WDT)";
    case ESP_RST_TASK_WDT: return "Treo task (Task WDT)";
    case ESP_RST_WDT: return "Watchdog";
    case ESP_RST_BROWNOUT: return "Sụt áp nguồn (Brownout)";
    case ESP_RST_DEEPSLEEP: return "Deep sleep";
    case ESP_RST_EXT: return "Chân reset";
    case ESP_RST_USB: return "USB";
    case -1: return "Bình thường (DISARM)";
    default: return "Khác";
  }
}
const char* whyName(int w) {
  switch (w) {
    case 1: return "công tắc ARM";
    case 2: return "failsafe hết giờ hạ";
    case 3: return "failsafe trên đất";
    case 4: return "tự DISARM do va chạm";
    case 5: return "tự DISARM khi chạm đất";
    case 6: return "FC khởi động lại khi đang ARM";
    default: return "—";
  }
}

void sample(uint32_t now) {
  Frame& f = rtc.f[rtc.n % NFR];
  uint32_t ms = now - armMs;
  f.t = (uint16_t)(ms / 100 > 65535 ? 65535 : ms / 100);
  float cv = gBatt.cellV > 0.5f ? gBatt.cellV : 0;
  f.cellmV = (uint16_t)(cv * 1000);
  float mx = 0;
  for (int i = 0; i < 4; i++) { float m = constrain(gFc.motor[i], 0.0f, 1.0f); f.m[i] = (uint8_t)(m * 255 + 0.5f); mx = fmaxf(mx, m); }
  f.roll = (int16_t)constrain(gAtt.roll * 10, -32000.0f, 32000.0f);
  f.pitch = (int16_t)constrain(gAtt.pitch * 10, -32000.0f, 32000.0f);
  f.alt = (int16_t)constrain(gFc.altEst * 10, -32000.0f, 32000.0f);
  f.vz = (int16_t)constrain(gFc.vz * 100, -32000.0f, 32000.0f);
  f.thr = (uint8_t)(constrain(gFc.throttle, 0.0f, 1.0f) * 255 + 0.5f);
  f.mode = gFc.mode;
  uint16_t fl = 0;
  if (gFc.armed) fl |= F_ARMED;
  if (gFc.airborne) fl |= F_AIR;
  if (gFc.failsafe) fl |= F_FS;
  if (gFc.surface) fl |= F_LASER;
  if (gFc.navFlags & 32) fl |= F_POSH;
  if (gFc.rthState >= 1 && gFc.rthState <= 4) fl |= F_RTH;
  if (gFc.safetyAct == 1) fl |= F_ARTH;
  if (gFc.safetyAct == 2) fl |= F_ALAND;
  if (gBatt.warn) fl |= F_BWARN;
  if (gBatt.crit) fl |= F_BCRIT;
  if (gFc.c1Backup) fl |= F_C1BK;
  if (gFc.c0Takeover) fl |= F_C0TK;
  if (gFc.vibClip) fl |= F_VIB;
  if (mx >= 0.98f) fl |= F_SAT;
  if (gRc.link) fl |= F_LINK;
  if (gFc.landed) fl |= F_LANDED;
  f.flags = fl;
  if (cv > 0.5f && f.cellmV < rtc.minCellmV) rtc.minCellmV = f.cellmV;
  uint8_t m8 = (uint8_t)(mx * 100 + 0.5f); if (m8 > rtc.maxMot) rtc.maxMot = m8;
  rtc.flightMs = ms;
  rtc.n = rtc.n + 1;
}

// ---- flash: khối 64 KB cuối phân vùng blackbox, 8 ô x 8 KB ----
bool slotRead(uint32_t i, SlotHdr& h) {
  if (esp_partition_read(part, base + i * SLOT, &h, sizeof(h)) != ESP_OK) return false;
  return h.magic == SMAGIC && h.size == sizeof(Rtc);
}
bool slotValid(uint32_t i, SlotHdr& h, Rtc* body) {     // body: nullptr = chỉ kiểm header
  if (!slotRead(i, h)) return false;
  if (!body) return true;
  if (esp_partition_read(part, base + i * SLOT + sizeof(SlotHdr), body, sizeof(Rtc)) != ESP_OK) return false;
  return esp_rom_crc32_le(0, (const uint8_t*)body, sizeof(Rtc)) == h.crc;
}
bool slotErased(uint32_t i) {
  uint32_t w[64];
  for (uint32_t o = 0; o < SLOT; o += sizeof(w)) {
    if (esp_partition_read(part, base + i * SLOT + o, w, sizeof(w)) != ESP_OK) return false;
    for (uint32_t k = 0; k < 64; k++) if (w[k] != 0xFFFFFFFF) return false;
  }
  return true;
}
void scan() {
  nextSeq = 1;
  if (!part) return;
  for (uint32_t i = 0; i < NSLOT; i++) { SlotHdr h; if (slotRead(i, h) && h.seq >= nextSeq) nextSeq = h.seq + 1; }
}
bool save(int reset, bool inFlight, uint32_t pc, const char* task) {
  if (!part) return false;
  uint32_t slot = NSLOT;
  for (uint32_t i = 0; i < NSLOT; i++) if (slotErased(i)) { slot = i; break; }
  if (slot == NSLOT) {                          // đầy: xóa cả khối (mất 8 bản cũ, giữ bản mới này)
    if (esp_partition_erase_range(part, base, BLK) != ESP_OK) return false;
    slot = 0;
  }
  SlotHdr h; memset(&h, 0, sizeof(h));
  h.magic = SMAGIC; h.seq = nextSeq++; h.size = sizeof(Rtc);
  h.crc = esp_rom_crc32_le(0, (const uint8_t*)&rtc, sizeof(Rtc));
  h.reset = (uint8_t)(reset < 0 ? 255 : reset); h.inFlight = inFlight; h.pc = pc;
  if (task) strlcpy(h.task, task, sizeof(h.task));
  // thân trước, header sau: mất điện giữa chừng thì ô này không được tính
  if (esp_partition_write(part, base + slot * SLOT + sizeof(SlotHdr), &rtc, sizeof(Rtc)) != ESP_OK) return false;
  return esp_partition_write(part, base + slot * SLOT, &h, sizeof(h)) == ESP_OK;
}

void jsonStr(String& s, const char* t) {
  s += '"';
  for (; *t; t++) {
    char c = *t;
    if (c == '"' || c == '\\') { s += '\\'; s += c; }
    else if ((uint8_t)c < 0x20) s += ' ';
    else s += c;
  }
  s += '"';
}

}  // namespace

void begin() {
  part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
  if (part && part->size >= 4 * BLK) base = (part->size / BLK - 1) * BLK; else part = nullptr;
  scan();
  int rr = (int)esp_reset_reason();
  if (rtcValid() && rtc.n > 0 && (rtc.armed || !rtc.saved)) {
    bool inFlight = rtc.armed;
    uint32_t pc = 0; char task[16] = "";
#ifdef FR_COREDUMP
    if (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) {
      esp_core_dump_summary_t* sm = (esp_core_dump_summary_t*)malloc(sizeof(esp_core_dump_summary_t));
      if (sm && esp_core_dump_image_check() == ESP_OK && esp_core_dump_get_summary(sm) == ESP_OK) {
        pc = sm->exc_pc; strlcpy(task, sm->exc_task, sizeof(task));
      }
      free(sm);
    }
#endif
    if (inFlight) { rtc.why = 6; rtc.air = (rtc.f[(rtc.n - 1) % NFR].flags & F_AIR) != 0; }
    bool ok = save(inFlight ? rr : -1, inFlight, pc, task);
    if (inFlight) {
      const Frame& f = rtc.f[(rtc.n - 1) % NFR];
      int mmax = 0; for (int i = 0; i < 4; i++) if (f.m[i] > mmax) mmax = f.m[i];
      snprintf(alertBuf, sizeof(alertBuf),
               "FC KHỞI ĐỘNG LẠI KHI %s — lý do: %s%s%s. Ngay trước đó: pin %.2f V/cell (thấp nhất %.2f), motor %d%%, cao %.1f m, sau %.0f s bay.%s",
               rtc.air ? "ĐANG BAY" : "ĐANG ARM", resetName(rr), task[0] ? ", task " : "", task,
               f.cellmV / 1000.0f, rtc.minCellmV == 0xFFFF ? 0.0f : rtc.minCellmV / 1000.0f, mmax * 100 / 255, f.alt / 10.0f,
               rtc.flightMs / 1000.0f, ok ? " Xem Blackbox → Bản ghi chuyến bay." : "");
      msgPush(2, "%s", alertBuf);
    }
  } else {
    if (!rtcValid()) rtcInit();
    // Không còn bản ghi RTC (mất điện hẳn thì RTC mất theo) nhưng lý do khởi động lại vẫn đáng báo
    if (rr == ESP_RST_BROWNOUT || rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) {
      snprintf(alertBuf, sizeof(alertBuf), "FC vừa khởi động lại do: %s. Nếu lúc đó đang bay thì motor đã tắt giữa chừng%s",
               resetName(rr), rr == ESP_RST_BROWNOUT ? " — sụt áp nguồn FC (pin kiệt / BEC yếu / chập dây)." : ".");
      msgPush(rr == ESP_RST_BROWNOUT ? 1 : 2, "%s", alertBuf);
    }
  }
  rtc.armed = 0; rtc.saved = 1;
}

void note(uint8_t sev, const char* text) {
  if (!gFc.armed && !pendingSave) return;       // chỉ giữ thông báo trong chuyến bay (+ lúc vừa DISARM)
  Msg& m = rtc.m[rtc.msgN % NMSG];
  uint32_t ms = millis() - armMs;
  m.t = (uint16_t)(ms / 100 > 65535 ? 65535 : ms / 100); m.sev = sev;
  strlcpy(m.text, text, sizeof(m.text));
  rtc.msgN = rtc.msgN + 1;
}

void service() {
  uint32_t now = millis();
  if (gFc.armed && !prevArmed) {                // ARM: bắt đầu bản ghi mới
    rtcInit(); rtc.saved = 0; rtc.armed = 1;
    armMs = now; tS = now; disarmMs = 0; pendingSave = false;
    sample(now);
  } else if (!gFc.armed && prevArmed) {         // DISARM: lấy mẫu cuối, lưu sau 0,3 s (chờ thông báo lý do)
    sample(now);
    rtc.armed = 0; rtc.why = gFc.disarmWhy; rtc.air = gFc.disarmAir; rtc.crash = gFc.crashWhy;
    disarmMs = now; pendingSave = true;
  }
  prevArmed = gFc.armed;
  if (gFc.armed && now - tS >= 100) { tS += 100; if (now - tS > 300) tS = now; sample(now); }
  if (pendingSave && !gFc.armed && now - disarmMs >= 300) {
    pendingSave = false;
    if (save(-1, false, 0, nullptr)) rtc.saved = 1;
  }
}

const char* alert() { return alertBuf; }

String listJson() {
  String s = "[";
  if (!part) return s + "]";
  struct It { uint32_t i, seq; } it[NSLOT]; int n = 0;
  for (uint32_t i = 0; i < NSLOT; i++) { SlotHdr h; if (slotRead(i, h)) it[n++] = {i, h.seq}; }
  for (int a = 0; a < n; a++) for (int b = a + 1; b < n; b++) if (it[b].seq > it[a].seq) { It t = it[a]; it[a] = it[b]; it[b] = t; }
  Rtc* r = (Rtc*)malloc(sizeof(Rtc));
  if (!r) return s + "]";
  bool first = true;
  for (int k = 0; k < n; k++) {
    SlotHdr h;
    if (!slotValid(it[k].i, h, r)) continue;
    char b[260];
    snprintf(b, sizeof(b), "%s{\"seq\":%lu,\"reset\":\"%s\",\"inFlight\":%u,\"air\":%u,\"why\":\"%s\",\"crash\":%u,\"dur\":%.1f,"
             "\"minCell\":%.2f,\"maxMot\":%u,\"task\":\"%s\",\"pc\":\"0x%08lX\"}",
             first ? "" : ",", (unsigned long)h.seq, resetName(h.reset == 255 ? -1 : h.reset), h.inFlight, r->air, whyName(r->why),
             r->crash, r->flightMs / 1000.0f, r->minCellmV == 0xFFFF ? 0.0f : r->minCellmV / 1000.0f, r->maxMot, h.task,
             (unsigned long)h.pc);
    s += b; first = false;
  }
  free(r);
  return s + "]";
}

String getJson(uint32_t seq) {
  if (!part) return "";
  Rtc* r = (Rtc*)malloc(sizeof(Rtc));
  if (!r) return "";
  String s;
  for (uint32_t i = 0; i < NSLOT; i++) {
    SlotHdr h;
    if (!slotRead(i, h) || h.seq != seq || !slotValid(i, h, r)) continue;
    s.reserve(12000);
    char b[200];
    snprintf(b, sizeof(b), "{\"seq\":%lu,\"reset\":\"%s\",\"inFlight\":%u,\"air\":%u,\"why\":\"%s\",\"crash\":%u,\"dur\":%.1f,\"task\":\"%s\",\"pc\":\"0x%08lX\",\"hz\":10,\"f\":[",
             (unsigned long)h.seq, resetName(h.reset == 255 ? -1 : h.reset), h.inFlight, r->air, whyName(r->why), r->crash,
             r->flightMs / 1000.0f, h.task, (unsigned long)h.pc);
    s += b;
    uint32_t cnt = r->n < (uint32_t)NFR ? r->n : NFR, n0 = r->n - cnt;
    for (uint32_t k = 0; k < cnt; k++) {
      const Frame& f = r->f[(n0 + k) % NFR];
      snprintf(b, sizeof(b), "%s[%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%u,%u,%u]", k ? "," : "", f.t, f.cellmV, f.m[0], f.m[1], f.m[2],
               f.m[3], f.roll, f.pitch, f.alt, f.vz, f.thr, f.mode, f.flags);
      s += b;
    }
    s += "],\"m\":[";
    uint32_t mc = r->msgN < (uint32_t)NMSG ? r->msgN : NMSG, m0 = r->msgN - mc;
    for (uint32_t k = 0; k < mc; k++) {
      const Msg& m = r->m[(m0 + k) % NMSG];
      char t[MLEN + 1]; memcpy(t, m.text, MLEN); t[MLEN] = 0;
      snprintf(b, sizeof(b), "%s[%u,%u,", k ? "," : "", m.t, m.sev);
      s += b; jsonStr(s, t); s += ']';
    }
    s += "]}";
    break;
  }
  free(r);
  return s;
}

}  // namespace FlightRec
