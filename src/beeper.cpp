// Còi báo: sự kiện (ARM, DISARM, GPS fix, va chạm) và trạng thái kéo dài (pin yếu/nguy hiểm, mất sóng, tìm máy).
#include "beeper.h"
#include "state.h"
#include "params.h"
#include "blackbox.h"

namespace Beeper {

static int pin = -1;
static volatile uint8_t pendingEv = 0;
// Mẫu kêu: chuỗi thời lượng (ms) bật/tắt xen kẽ, kết thúc bằng 0
static const uint16_t P_ARM[]     = {350, 0};
static const uint16_t P_DISARM[]  = {80, 80, 80, 0};
static const uint16_t P_GPS[]     = {40, 60, 40, 60, 40, 0};
static const uint16_t P_CRASH[]   = {900, 200, 900, 0};
static const uint16_t P_CONFIRM[] = {60, 0};
static const uint16_t P_ERROR[]   = {500, 150, 500, 0};
static const uint16_t P_SAVED[]   = {60, 80, 60, 80, 300, 0};   // blackbox đã lưu xong: rút pin được
static const uint16_t* cur = nullptr; static uint8_t step = 0; static uint32_t stepT = 0;

void begin() {
  int p = (int)PRM(BEEP_PIN);
  if (p <= 0 || p > 48) return;
  pin = p; pinMode(pin, OUTPUT); digitalWrite(pin, LOW);
}

void event(Event e) { pendingEv = e; }

static void play(const uint16_t* pat) { cur = pat; step = 0; stepT = millis(); }

void update() {
  if (pin < 0) return;
  uint32_t now = millis();
  bool en = PRM(BEEP_EN) > 0.5f;
  // Sự kiện suy ra từ trạng thái (không cần gọi từ vòng bay)
  static bool prevArmed = false, fixSeen = false; static uint32_t prevCrash = 0;
  if (gFc.armed != prevArmed) { prevArmed = gFc.armed; pendingEv = gFc.armed ? EV_ARM : EV_DISARM; }
  if (gFc.crashCount != prevCrash) { prevCrash = gFc.crashCount; pendingEv = EV_CRASH; }
  if (!fixSeen && gGps.fix && gGps.sats >= 6) { fixSeen = true; if (!gFc.armed) pendingEv = EV_GPS_FIX; }
  uint8_t ev = pendingEv;
  if (ev) {
    pendingEv = 0;
    if (en) play(ev == EV_ARM ? P_ARM : ev == EV_DISARM ? P_DISARM : ev == EV_GPS_FIX ? P_GPS : ev == EV_CRASH ? P_CRASH : ev == EV_CONFIRM ? P_CONFIRM : P_ERROR);
  }
  if (Blackbox::takeSaveDone() && en && !gFc.armed) play(P_SAVED);
  bool on = false;
  if (cur) {                                         // mẫu sự kiện được ưu tiên
    if (now - stepT >= cur[step]) { step++; stepT = now; if (!cur[step]) cur = nullptr; }
    on = cur && !(step & 1);
  } else if (en) {
    static uint32_t armedSeenMs = 0;
    if (gFc.armed) armedSeenMs = now;
    bool flewBefore = armedSeenMs != 0;
    bool lost = (gFc.boxMask & BOXBIT(BOX_BEEPER)) || (!gFc.armed && flewBefore && !gRc.link && now - armedSeenMs > 5000);
    uint32_t ph;
    if (lost) { ph = now % 2000; on = ph < 1000; }                                      // tìm máy: kêu 1 s mỗi 2 s
    else if (gFc.armed && gFc.failsafe) { ph = now % 1000; on = ph < 100 || (ph > 200 && ph < 300) || (ph > 400 && ph < 500); }
    else if (!gFc.armed && Blackbox::busy()) { ph = now % 1000; on = ph < 25; }       // đang lưu blackbox: tích mỗi giây — CHƯA rút pin
    else if (gBatt.crit) { ph = now % 250; on = ph < 120; }                              // pin nguy hiểm: kêu liên tục
    else if (gBatt.warn) { ph = now % 4000; on = ph < 100 || (ph > 250 && ph < 350); }   // pin yếu: 2 tiếng mỗi 4 s
  }
  digitalWrite(pin, on ? HIGH : LOW);
}

}  // namespace Beeper
