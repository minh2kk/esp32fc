#include "missionstore.h"
#include <Preferences.h>
#include "state.h"

namespace {
volatile bool savePending = false;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Mis::Plan plan;
struct { double lat = 0, lon = 0; float vn = 0, ve = 0; uint32_t ms = 0; bool set = false; } fol;

// Định dạng lưu: n + n × {lat, lon, alt, hold, act}
struct __attribute__((packed)) WpRec { double lat, lon; float alt, holdS; uint8_t act; };
}

namespace MissionStore {

void begin() {
  Preferences p;
  if (!p.begin("mission", true)) return;
  uint8_t n = p.getUChar("n", 0);
  if (n > Mis::MAXWP) n = 0;
  static WpRec rec[Mis::MAXWP];
  if (n && p.getBytes("wp", rec, n * sizeof(WpRec)) == n * sizeof(WpRec)) {
    Mis::Plan np;
    for (int i = 0; i < n; i++) { np.wp[i].lat = rec[i].lat; np.wp[i].lon = rec[i].lon; np.wp[i].alt = rec[i].alt; np.wp[i].holdS = rec[i].holdS; np.wp[i].act = rec[i].act; }
    np.n = n; np.ver = 1;
    portENTER_CRITICAL(&mux); plan = np; portEXIT_CRITICAL(&mux);
  }
  p.end();
}

bool set(const Mis::Plan& in, bool save, String& err) {
  if (in.n > Mis::MAXWP) { err = "quá 32 điểm"; return false; }
  for (int i = 0; i < in.n; i++) {
    const Mis::Wp& w = in.wp[i];
    if (fabs(w.lat) > 90 || fabs(w.lon) > 180 || (w.lat == 0 && w.lon == 0)) { err = "điểm " + String(i + 1) + " sai toạ độ"; return false; }
    if (w.alt < 1 || w.alt > 500) { err = "điểm " + String(i + 1) + ": độ cao phải 1..500 m"; return false; }
    if (w.holdS < 0 || w.holdS > 600) { err = "điểm " + String(i + 1) + ": thời gian chờ 0..600 s"; return false; }
  }
  portENTER_CRITICAL(&mux);
  uint16_t v = plan.ver + 1;
  plan = in; plan.ver = v ? v : 1;
  portEXIT_CRITICAL(&mux);
  if (save && gFc.armed) { savePending = true; return true; }   // ghi NVS lúc bay làm khựng cả 2 core -> hoãn tới DISARM
  if (save) {
    savePending = false;
    static WpRec rec[Mis::MAXWP];
    for (int i = 0; i < in.n; i++) rec[i] = {in.wp[i].lat, in.wp[i].lon, in.wp[i].alt, in.wp[i].holdS, in.wp[i].act};
    Preferences p;
    if (!p.begin("mission", false)) { err = "không mở được NVS"; return false; }
    p.putUChar("n", in.n);
    if (in.n) p.putBytes("wp", rec, in.n * sizeof(WpRec)); else p.remove("wp");
    p.end();
  }
  return true;
}

void get(Mis::Plan& out) { portENTER_CRITICAL(&mux); out = plan; portEXIT_CRITICAL(&mux); }

void service() {
  if (!savePending || gFc.armed) return;
  static Mis::Plan p; get(p); String e;
  if (set(p, true, e)) msgPush(0, "Đã lưu mission vào flash (hoãn từ lúc đang bay)");
}


uint16_t version() { return plan.ver; }
uint8_t count() { return plan.n; }

void setFollow(double lat, double lon, float vn, float ve) {
  portENTER_CRITICAL(&mux);
  fol.lat = lat; fol.lon = lon; fol.vn = vn; fol.ve = ve; fol.ms = millis(); fol.set = true;
  portEXIT_CRITICAL(&mux);
}
bool getFollow(double& lat, double& lon, float& vn, float& ve, uint32_t& ageMs) {
  portENTER_CRITICAL(&mux);
  bool s = fol.set; lat = fol.lat; lon = fol.lon; vn = fol.vn; ve = fol.ve; uint32_t ms = fol.ms;
  portEXIT_CRITICAL(&mux);
  ageMs = millis() - ms;
  return s;
}

}  // namespace MissionStore
