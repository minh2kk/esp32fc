// Blackbox — xem blackbox.h
//
// Định dạng tệp tải về:
//   "ESPBB1\n" + 1 dòng JSON (mô tả trường, tên tham số, thông tin firmware) + "\n" + dữ liệu nhị phân
// Dữ liệu nhị phân là chuỗi khung, byte đầu là loại khung:
//   'S' bắt đầu phiên: varint odrHz, varint div, varint n, n x float32 (giá trị tham số lúc ARM)
//   'K' khung khóa:    NF x varint zigzag(giá trị)
//   'P' khung dự đoán: NF x varint zigzag(giá trị - dự đoán); dự đoán = trước đó (0) hoặc tuyến tính (1)  [log cũ]
//   'Q' khung dự đoán gọn: bitmap ceil(NF/8) byte (bit i = trường i có sai khác) + varint chỉ của các trường đó.
//       Trường chậm (pin, baro, GPS, cờ, notch, I, ga...) đứng yên phần lớn thời gian -> không tốn byte nào.
//       Blackbox thật 14/10/2026: 61 -> 44 byte/khung, log dài hơn ~40 % với cùng bộ nhớ.
//   'E' kết thúc phiên
// Có khung 'K' mỗi 32 khung để đọc lại được khi bộ đệm vòng đã ghi đè phần đầu.
// Khi phần đầu phiên (khung 'S' chứa tham số) đã bị ghi đè, FC chèn lại một khung 'S' dựng từ bảng phiên (tham số
// của 16 phiên gần nhất) trước dữ liệu tải về / lưu flash -> log luôn có tham số để trang Blackbox phân tích.
//
// Flash: vòng nhiều bản ghi (xem phần Flash bên dưới) — mỗi lần DISARM chỉ lưu PHẦN MỚI thành một bản ghi;
// các chuyến trước không bị xóa cho tới khi hết chỗ (khi đó xóa chuyến cũ nhất).
#include "blackbox.h"
#include "params.h"
#include "state.h"
#include "config.h"
#include <esp_partition.h>
#include <esp_heap_caps.h>
#include <esp_rom_crc.h>
#include <stddef.h>
#include <algorithm>
#include "fastmath.h"

namespace Blackbox {

struct FieldDef { const char* n; float scale; uint8_t pred; const char* unit; };
static const FieldDef FIELDS[NF] = {
  {"time", 1, 1, "us"},
  {"gyroRaw[0]", 10, 0, "dps"}, {"gyroRaw[1]", 10, 0, "dps"}, {"gyroRaw[2]", 10, 0, "dps"},
  {"gyro[0]", 10, 1, "dps"}, {"gyro[1]", 10, 1, "dps"}, {"gyro[2]", 10, 1, "dps"},
  {"setpoint[0]", 10, 1, "dps"}, {"setpoint[1]", 10, 1, "dps"}, {"setpoint[2]", 10, 1, "dps"},
  {"P[0]", 10000, 1, ""}, {"P[1]", 10000, 1, ""}, {"P[2]", 10000, 1, ""},
  {"I[0]", 10000, 0, ""}, {"I[1]", 10000, 0, ""}, {"I[2]", 10000, 0, ""},
  {"D[0]", 10000, 0, ""}, {"D[1]", 10000, 0, ""}, {"D[2]", 10000, 0, ""},
  {"F[0]", 10000, 1, ""}, {"F[1]", 10000, 1, ""}, {"F[2]", 10000, 1, ""},
  {"motor[0]", 1000, 0, ""}, {"motor[1]", 1000, 0, ""}, {"motor[2]", 1000, 0, ""}, {"motor[3]", 1000, 0, ""},
  {"throttle", 1000, 1, ""},
  {"acc[0]", 1000, 0, "g"}, {"acc[1]", 1000, 0, "g"}, {"acc[2]", 1000, 0, "g"},
  {"roll", 100, 1, "deg"}, {"pitch", 100, 1, "deg"}, {"yaw", 10, 0, "deg"},
  {"alt", 100, 0, "m"}, {"vz", 100, 0, "m/s"}, {"altTarget", 100, 0, "m"},
  {"notch[0]", 1, 0, "Hz"}, {"notch[1]", 1, 0, "Hz"}, {"notch[2]", 1, 0, "Hz"},
  {"vbat", 100, 0, "V"}, {"flags", 1, 0, ""}, {"posN", 10, 0, "m"}, {"posE", 10, 0, "m"},
  {"loopUs", 1, 0, "us"},
  {"rfAgl", 100, 0, "m"}, {"flowVx", 100, 0, "m/s"}, {"flowVy", 100, 0, "m/s"}, {"altCtrl", 100, 0, "m"},
  {"baroAlt", 100, 0, "m"}, {"baroT", 100, 0, "C"}, {"gpsAlt", 100, 0, "m"}, {"rcThr", 1000, 0, ""},
  {"angTgt[0]", 100, 0, "deg"}, {"angTgt[1]", 100, 0, "deg"}, {"angI[0]", 10, 0, "dps"}, {"angI[1]", 10, 0, "dps"},
  {"vzSp", 100, 0, "m/s"}, {"velN", 100, 0, "m/s"}, {"velE", 100, 0, "m/s"}, {"tgtN", 10, 0, "m"}, {"tgtE", 10, 0, "m"},
  {"velSpN", 100, 0, "m/s"}, {"velSpE", 100, 0, "m/s"}, {"navF", 1, 0, ""}, {"gpsSats", 1, 0, ""}, {"gpsHacc", 10, 0, "m"},
  {"yawSp", 10, 0, "deg"},
  {"mag[0]", 1000, 0, "G"}, {"mag[1]", 1000, 0, "G"}, {"mag[2]", 1000, 0, "G"},
  {"gpsVn", 100, 0, "m/s"}, {"gpsVe", 100, 0, "m/s"},
};

// ---------------- Bộ nhớ RAM (PSRAM, vòng tròn) ----------------
static uint8_t* buf = nullptr;
static uint32_t cap = 0;
static volatile uint32_t head = 0;            // tổng byte đã ghi (đơn điệu)
static constexpr uint32_t KF_CAP = 8192;
static uint32_t* kf = nullptr;                // vị trí các khung 'K' (đơn điệu), vòng tròn
static volatile uint32_t kfN = 0;
static volatile bool logging = false;
static volatile uint32_t frames = 0, sessionFrames = 0;
static uint32_t logHz = 0;
static int32_t prev1[NF], prev2[NF];
static uint32_t frameInKey = 0;
static constexpr int BM = (NF + 7) / 8;        // byte bitmap của khung 'Q'

// Bảng phiên: vị trí khung 'S' + tham số lúc ARM -> dựng lại 'S' khi phần đầu phiên đã bị ghi đè
static constexpr int SMAX = 16;
struct SessInfo { uint32_t head, odr; uint8_t div; };
static SessInfo sinfo[SMAX];
static float* sparams = nullptr;               // SMAX x PARAM_COUNT (PSRAM)
static uint32_t sN = 0;
static uint8_t sbuf[16 + PARAM_COUNT * 4];     // khung 'S' dựng lại

// ---------------- Mã hóa ----------------
// log() chạy trong vòng rate (core 1) mỗi khung ghi -> IRAM; bảng kiểu dự đoán chép sang DRAM (FIELDS nằm trên flash)
static uint8_t PRED[NF] FC_HOT_DATA;
FC_INLINE uint32_t zz(int32_t v) { return ((uint32_t)v << 1) ^ (uint32_t)(v >> 31); }
FC_INLINE int putVar(uint8_t* p, uint32_t v) {
  int n = 0;
  while (v >= 0x80) { p[n++] = (uint8_t)(v | 0x80); v >>= 7; }
  p[n++] = (uint8_t)v;
  return n;
}
static FC_HOT void emit(const uint8_t* p, uint32_t n) {
  uint32_t pos = head % cap;
  uint32_t first = n < cap - pos ? n : cap - pos;
  memcpy(buf + pos, p, first);
  if (n > first) memcpy(buf, p + first, n - first);
  head = head + n;
}

// ---------------- Flash: vòng nhiều bản ghi ----------------
// Trước 18/10/2026: flash chỉ có 1 ô; mỗi lần DISARM xóa sạch rồi ghi lại toàn bộ RAM -> sau khi tắt nguồn, chuyến bay
// mới xóa mất các chuyến trước. Bây giờ phân vùng ~8 MB là vòng các khối 64 KB; mỗi lần lưu chỉ ghi PHẦN MỚI (từ chỗ
// đã lưu lần trước) thành bản ghi; bản cũ nhất chỉ bị xóa khi hết chỗ. Bản ghi định dạng cũ (BBX2, BBR3) vẫn đọc được.
//
// Sửa 04/11/2026 — log mất vì rút pin khi đang lưu: trước đây lưu = xóa HẾT các khối cần dùng rồi mới ghi, header ghi
// SAU CÙNG; chuyến 90 s (~6 MB) mất ~30 s, rút pin trước đó là mất trắng. Bây giờ (bản ghi BBR4):
//   - header ghi ĐẦU TIÊN, mỗi khối 64 KB chỉ được xóa ngay trước khi ghi vào nó, 1 byte tiến độ / khối (FF chưa xóa,
//     0F đã xóa đang ghi, 00 ghi xong) -> mất điện lúc nào thì phần đã ghi tới lúc đó vẫn đọc được;
//   - PHẦN CUỐI chuyến (TAIL_S giây, đoạn quan trọng nhất khi có sự cố) ghi TRƯỚC thành một bản ghi riêng (~3–4 s),
//     phần đầu ghi sau. Số thứ tự đặt sao cho khi tải về vẫn theo đúng thời gian; trang web nối hai phần lại.
// Khối 64 KB CUỐI phân vùng dành cho bộ ghi chuyến bay nhẹ (flightrec.cpp).
static const esp_partition_t* part = nullptr;
static constexpr uint32_t BLK = 0x10000, RMAGIC = 0x33524242 /* "BBR3" */, RMAGIC4 = 0x34524242 /* "BBR4" */,
                          LEGACY = 0x32584242 /* "BBX2" */;
static float TAIL_S = 12.0f;                    // giây cuối chuyến lưu trước (test PC đặt ngắn hơn)
struct RecHdr { uint32_t magic, seq, len, crc, logHz, frames, done, hcrc; };        // 32 byte đầu khối
static constexpr uint32_t PROG = 128, HDR4 = sizeof(RecHdr) + PROG;              // BBR4: header + byte tiến độ
struct Rec { uint32_t blk, data, len, seq, logHz, frames; bool partial; };
static constexpr int RMAX = 128;
static Rec recs[RMAX];                          // theo seq tăng dần (cũ -> mới)
static int recN = 0;
static uint32_t nBlk = 0, nextSeq = 1, wBlk = 0;
static uint32_t savedHead = 0;                  // dữ liệu RAM trước vị trí này đã nằm trong flash
static volatile bool pendingSave = false, forceSave = false, saving = false, abortReq = false;
static volatile uint32_t savePct = 0;
static volatile bool saveDone = false;          // vừa lưu xong (còi / LED báo đã rút pin được)
static TaskHandle_t saveTaskH = nullptr;

static uint32_t ringSize() { return nBlk * BLK; }
static uint32_t recBlocks(const Rec& r) { return (r.data - r.blk * BLK + r.len + BLK - 1) / BLK; }
static uint32_t hdrCrc3(const RecHdr& h) { return esp_rom_crc32_le(0, (const uint8_t*)&h, offsetof(RecHdr, hcrc)); }
static uint32_t hdrCrc4(const RecHdr& h) { uint32_t w[4] = {h.magic, h.seq, h.len, h.logHz}; return esp_rom_crc32_le(0, (const uint8_t*)w, sizeof(w)); }
static bool flashRead(uint32_t off, void* dst, uint32_t n) {     // đọc có quay vòng
  uint32_t R = ringSize(); off %= R;
  uint32_t first = n < R - off ? n : R - off;
  if (esp_partition_read(part, off, dst, first) != ESP_OK) return false;
  return n == first || esp_partition_read(part, 0, (uint8_t*)dst + first, n - first) == ESP_OK;
}
static bool flashWrite(uint32_t off, const void* src, uint32_t n) {
  uint32_t R = ringSize(); off %= R;
  uint32_t first = n < R - off ? n : R - off;
  if (esp_partition_write(part, off, src, first) != ESP_OK) return false;
  return n == first || esp_partition_write(part, 0, (const uint8_t*)src + first, n - first) == ESP_OK;
}
static bool overlaps(const Rec& r, uint32_t b0, uint32_t nb) {   // khối của r giao [b0, b0+nb) (mod nBlk)?
  uint32_t rb = recBlocks(r);
  for (uint32_t i = 0; i < rb; i++) { uint32_t d = (r.blk + i + nBlk - b0) % nBlk; if (d < nb) return true; }
  return false;
}
static void invalidate(const Rec& r) {          // ghi 0 lên magic (flash chỉ đổi bit 1 -> 0, không cần xóa)
  uint32_t z = 0; esp_partition_write(part, r.blk * BLK, &z, 4);
}
static void dropRec(int i) { for (int k = i; k < recN - 1; k++) recs[k] = recs[k + 1]; recN--; }
// Bản ghi BBR4 chưa có cờ "xong" (mất điện / dừng giữa lúc lưu): độ dài phần đã ghi được, theo byte tiến độ.
static uint32_t partialLen(uint32_t b, uint32_t planned) {
  uint8_t pg[PROG];
  if (esp_partition_read(part, b * BLK + sizeof(RecHdr), pg, PROG) != ESP_OK) return 0;
  uint32_t nb = (HDR4 + planned + BLK - 1) / BLK; if (nb > PROG) nb = PROG;
  uint32_t j = 0; while (j < nb && pg[j] == 0x00) j++;
  if (j == nb) return planned;
  uint32_t lo = j == 0 ? HDR4 : 0, endRel = j * BLK + lo;
  if (pg[j] == 0x0F) {                          // khối j đã xóa, ghi dở: byte cuối khác 0xFF
    const uint32_t abs = ((b + j) % nBlk) * BLK;
    uint8_t t[256];
    for (int32_t o = BLK - sizeof(t); o >= (int32_t)(lo & ~255u); o -= sizeof(t)) {
      if (esp_partition_read(part, abs + o, t, sizeof(t)) != ESP_OK) break;
      int i = sizeof(t) - 1; while (i >= 0 && t[i] == 0xFF) i--;
      if (i >= 0) { uint32_t e = j * BLK + o + i + 1; if (e > endRel) endRel = e; break; }
    }
  }
  return endRel > HDR4 ? std::min(endRel - HDR4, planned) : 0;
}
static void flashScan() {
  recN = 0;
  // khối cuối dành cho bộ ghi chuyến bay nhẹ
  uint32_t total = part ? (uint32_t)(part->size / BLK) : 0;
  nBlk = total > 3 ? total - 1 : 0;
  if (nBlk < 2) { nBlk = 0; return; }
  for (uint32_t b = 0; b < nBlk && recN < RMAX; b++) {
    RecHdr h;
    if (esp_partition_read(part, b * BLK, &h, sizeof(h)) != ESP_OK) continue;
    if (h.magic == RMAGIC4 && h.hcrc == hdrCrc4(h) && h.len > 0 && h.len <= ringSize() - BLK) {
      bool partial = h.done != 0;
      uint32_t len = partial ? partialLen(b, h.len) : h.len;
      if (len >= 64) recs[recN++] = Rec{b, b * BLK + HDR4, len, h.seq, h.logHz, partial ? len / 45 : h.frames, partial};
    } else if (h.magic == RMAGIC && h.hcrc == hdrCrc3(h) && h.len > 0 && h.len <= ringSize() - BLK) {
      Rec r{b, b * BLK + (uint32_t)sizeof(RecHdr), h.len, h.seq, h.logHz, h.frames, false};
      if (b + recBlocks(r) <= nBlk) recs[recN++] = r;   // bản ghi cũ quay vòng qua khối cuối (vùng cũ lớn hơn 1 khối): bỏ
    } else if (b == 0 && h.magic == LEGACY && h.seq > 0 && h.seq <= ringSize() - 4096)
      recs[recN++] = Rec{0, 4096, h.seq, 0, h.crc, h.logHz, false};   // định dạng cũ: {magic, len, crc, logHz, frames}
  }
  std::sort(recs, recs + recN, [](const Rec& a, const Rec& b) { return a.seq < b.seq; });
  // Bỏ bản cũ bị bản mới hơn đè lên (mất điện giữa lúc ghi)
  for (int i = recN - 1; i > 0; i--)
    for (int j = i - 1; j >= 0; j--)
      if (overlaps(recs[j], recs[i].blk, recBlocks(recs[i]))) { dropRec(j); i--; }
  if (recN) { const Rec& r = recs[recN - 1]; nextSeq = r.seq + 1; wBlk = (r.blk + recBlocks(r)) % nBlk; }
  else { nextSeq = 1; wBlk = 0; }
}

// ---------------- Tải về: trạng thái + ánh xạ flash ----------------
// Đọc flash bằng esp_partition_read cho mỗi gói TCP (~1–6 KB) phải khóa cache flash của CẢ HAI core mỗi lần -> tải
// 8 MB = hàng nghìn lần dừng WiFi / web; WebSocket không gửi kịp, trình duyệt tưởng mất kết nối (18/10/2026).
// Bây giờ: ánh xạ (mmap) cả phân vùng vào không gian địa chỉ dữ liệu một lần khi bắt đầu tải -> đọc = memcpy qua cache,
// không khóa gì. Bỏ ánh xạ khi tải xong, khi bị bỏ dở (5 s không đọc) hoặc trước khi lưu / xóa flash (mutex).
static String dlHdr;
static int dlSrc = 0;
static uint32_t dlStart = 0, dlLen = 0, dlPre = 0;
static uint8_t dlS[sizeof(sbuf)];
static const uint8_t* dlMap = nullptr;
static esp_partition_mmap_handle_t dlMapH = 0;
static SemaphoreHandle_t dlMux = nullptr;
static volatile uint32_t dlLastMs = 0, dlTotal = 0, dlSent = 0;
static volatile bool dlActive = false;
static void dlUnmapLocked() { if (dlMap) { esp_partition_munmap(dlMapH); dlMap = nullptr; } dlActive = false; }
static void dlStop() { if (!dlMux) return; xSemaphoreTake(dlMux, portMAX_DELAY); dlUnmapLocked(); xSemaphoreGive(dlMux); }

static void startEncoder();
void begin() {
  if (!dlMux) dlMux = xSemaphoreCreateMutex();
  startEncoder();
  for (int i = 0; i < NF; i++) PRED[i] = FIELDS[i].pred;
  // PSRAM: để lại >= 1,5 MB cho WiFi/web
  size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
  size_t want = largest > (1536u << 10) ? largest - (1536u << 10) : 0;
  if (want > (6656u << 10)) want = 6656u << 10;   // 6,5 MB
  if (want >= (256u << 10)) {
    buf = (uint8_t*)heap_caps_malloc(want, MALLOC_CAP_SPIRAM);
    kf = (uint32_t*)heap_caps_malloc(KF_CAP * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
    sparams = (float*)heap_caps_malloc(SMAX * PARAM_COUNT * sizeof(float), MALLOC_CAP_SPIRAM);
    if (buf && kf && sparams) cap = want;
  }
  part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
  flashScan();
  uint32_t tot = 0; int part_ = 0; for (int i = 0; i < recN; i++) { tot += recs[i].len; part_ += recs[i].partial; }
  if (cap) msgPush(0, "Blackbox: %u KB PSRAM, flash %u KB — %d bản ghi (%u KB)%s", (unsigned)(cap >> 10),
                   (unsigned)(ringSize() >> 10), recN, (unsigned)(tot >> 10), part_ ? ", có bản lưu dở (rút pin khi đang lưu) — vẫn đọc được phần đã ghi" : "");
  else msgPush(2, "Blackbox: không cấp phát được PSRAM");
}

bool wantLog() { return cap && PRM(BB_RATE) >= 1 && !saving; }
uint8_t divider() { int d = (int)PRM(BB_RATE); return d < 1 ? 1 : d > 32 ? 32 : d; }

static FC_HOT void writeKey(const int32_t* v) {
  uint8_t tmp[NF * 5 + 2]; int n = 0;
  tmp[n++] = 'K';
  for (int i = 0; i < NF; i++) n += putVar(tmp + n, zz(v[i]));
  kf[kfN % KF_CAP] = head;
  kfN = kfN + 1;
  emit(tmp, n);
  memcpy(prev1, v, sizeof(prev1)); memcpy(prev2, v, sizeof(prev2));
}

void sessionStart(uint32_t odrHz, uint8_t div) {
  if (!cap) return;
  logHz = odrHz / div;
  SessInfo& si = sinfo[sN % SMAX];
  si.head = head; si.odr = odrHz; si.div = div;
  memcpy(sparams + (sN % SMAX) * PARAM_COUNT, P, PARAM_COUNT * 4);
  sN = sN + 1;
  static uint8_t tmp[16 + PARAM_COUNT * 4];
  int n = 0;
  tmp[n++] = 'S';
  n += putVar(tmp + n, odrHz); n += putVar(tmp + n, div); n += putVar(tmp + n, PARAM_COUNT);
  memcpy(tmp + n, P, PARAM_COUNT * 4); n += PARAM_COUNT * 4;
  emit(tmp, n);
  frameInKey = 0; sessionFrames = 0;
  logging = true;
}

FC_HOT void log(const int32_t* v) {
  if (!logging) return;
  if (frameInKey == 0) writeKey(v);
  else {
    uint8_t tmp[1 + BM + NF * 5]; int n = 1 + BM;
    uint8_t* bm = tmp + 1;
    for (int i = 0; i < BM; i++) bm[i] = 0;
    for (int i = 0; i < NF; i++) {
      uint32_t pred = PRED[i] ? (uint32_t)(2 * (uint32_t)prev1[i] - (uint32_t)prev2[i]) : (uint32_t)prev1[i];
      uint32_t r = zz((int32_t)((uint32_t)v[i] - pred));
      if (r) { bm[i >> 3] |= (uint8_t)(1u << (i & 7)); n += putVar(tmp + n, r); }
    }
    tmp[0] = 'Q';
    emit(tmp, n);
    memcpy(prev2, prev1, sizeof(prev1)); memcpy(prev1, v, sizeof(prev1));
  }
  frameInKey = (frameInKey + 1) & 31;
  frames = frames + 1; sessionFrames = sessionFrames + 1;
}

void sessionEnd() {
  if (!logging) return;
  uint8_t e = 'E';
  emit(&e, 1);
  logging = false;
  if (sessionFrames > 50) pendingSave = true;
}

// Khoảng dữ liệu hợp lệ trong RAM từ vị trí >= lo tới head: bắt đầu ở lo nếu lo còn nguyên (lo luôn là ranh giới
// khung: 0 hoặc chỗ lưu lần trước), không thì ở khung 'K' cũ nhất còn nguyên.
static bool ramRange(uint32_t lo, uint32_t& start, uint32_t& end) {
  end = head;
  if (!cap || end == 0 || end <= lo) return false;
  uint32_t lost = end > cap ? end - cap : 0;
  if (lo >= lost) { start = lo; return true; }
  if (kfN == 0) return false;
  uint32_t n = kfN < KF_CAP ? kfN : KF_CAP;
  for (uint32_t i = kfN - n; i < kfN; i++) {
    uint32_t o = kf[i % KF_CAP];
    if (o >= lost) { start = o; return end > start; }
  }
  return false;
}
static void ramCopy(uint32_t from, uint8_t* dst, uint32_t n) {
  uint32_t pos = from % cap, first = n < cap - pos ? n : cap - pos;
  memcpy(dst, buf + pos, first);
  if (n > first) memcpy(dst + first, buf, n - first);
}
// Dữ liệu bắt đầu ở 'start' có cần chèn lại khung 'S' không? Có -> dựng vào sbuf, trả về số byte.
static uint32_t synthS(uint32_t start) {
  int best = -1; uint32_t bh = 0;
  uint32_t n = sN < SMAX ? sN : SMAX;
  for (uint32_t i = sN - n; i < sN; i++) {
    const SessInfo& s = sinfo[i % SMAX];
    if (s.head <= start && (best < 0 || s.head >= bh)) { best = (int)(i % SMAX); bh = s.head; }
  }
  if (best < 0 || bh == start) return 0;          // không rõ phiên, hoặc 'S' gốc còn nguyên
  const SessInfo& s = sinfo[best];
  uint32_t k = 0; sbuf[k++] = 'S';
  k += putVar(sbuf + k, s.odr); k += putVar(sbuf + k, s.div); k += putVar(sbuf + k, PARAM_COUNT);
  memcpy(sbuf + k, sparams + best * PARAM_COUNT, PARAM_COUNT * 4); k += PARAM_COUNT * 4;
  return k;
}

// ---------------- Lưu flash (task ưu tiên thấp, core 0) ----------------
// Ghi một bản ghi BBR4 (dữ liệu = pre[0..preLen) + RAM[start, start+body)) vào các khối từ b0. Header + byte tiến độ
// ghi trước, mỗi khối xóa ngay trước khi dùng, CRC / số khung / cờ xong ghi cuối cùng (các ô đó để 0xFF từ đầu).
static bool writeRec(uint32_t b0, uint32_t seq, const uint8_t* pre, uint32_t preLen, uint32_t start, uint32_t body,
                     uint32_t pctLo, uint32_t pctHi) {
  const uint32_t len = preLen + body, nb = (HDR4 + len + BLK - 1) / BLK, a0 = b0 * BLK;
  auto prog = [&](uint32_t j, uint8_t v) { return esp_partition_write(part, a0 + sizeof(RecHdr) + j, &v, 1) == ESP_OK; };
  if (esp_partition_erase_range(part, a0, BLK) != ESP_OK) return false;
  RecHdr h; memset(&h, 0xFF, sizeof(h));
  h.magic = RMAGIC4; h.seq = seq; h.len = len; h.logHz = logHz; h.hcrc = hdrCrc4(h);
  if (esp_partition_write(part, a0, &h, sizeof(h)) != ESP_OK || !prog(0, 0x0F)) return false;
  static uint8_t tmp[4096];
  uint32_t erased = 1, done = 0, crc = 0, o = 0;
  bool ok = true;
  while (o < len && ok) {
    if (abortReq) return false;
    uint32_t n = len - o < sizeof(tmp) ? len - o : sizeof(tmp);
    if (o < preLen) { if (n > preLen - o) n = preLen - o; memcpy(tmp, pre + o, n); }
    else ramCopy(start + (o - preLen), tmp, n);
    const uint32_t need = (HDR4 + o + n + BLK - 1) / BLK;
    while (erased < need && ok) {
      ok = esp_partition_erase_range(part, ((b0 + erased) % nBlk) * BLK, BLK) == ESP_OK && prog(erased, 0x0F);
      erased++;
      vTaskDelay(1);
    }
    if (!ok) break;
    crc = esp_rom_crc32_le(crc, tmp, n);
    ok = flashWrite(a0 + HDR4 + o, tmp, n);
    o += n;
    while (ok && done < nb && HDR4 + o >= (done + 1) * BLK) ok = prog(done++, 0x00);
    savePct = pctLo + (uint64_t)o * (pctHi - pctLo) / len;
    if ((o & 0xFFFF) == 0) vTaskDelay(1);
  }
  while (ok && done < nb) ok = prog(done++, 0x00);
  if (!ok) return false;
  float bpf = frames ? (float)head / frames : 45.0f;
  uint32_t fr = (uint32_t)(len / bpf), z = 0;
  return esp_partition_write(part, a0 + offsetof(RecHdr, crc), &crc, 4) == ESP_OK &&
         esp_partition_write(part, a0 + offsetof(RecHdr, frames), &fr, 4) == ESP_OK &&
         esp_partition_write(part, a0 + offsetof(RecHdr, done), &z, 4) == ESP_OK;   // cờ xong: ghi cuối
}

static void doSave() {
  uint32_t start, end;
  if (!part || !nBlk || !ramRange(savedHead, start, end)) { saving = false; return; }
  const uint32_t room = (nBlk - 3) * BLK - 2 * (HDR4 + sizeof(sbuf));   // 2 bản ghi + làm tròn khối, chừa 1 khối
  const uint32_t nK = kfN < KF_CAP ? kfN : KF_CAP;
  if (end - start > room) {                                    // quá dài: lấy phần mới nhất, bắt đầu ở khung 'K'
    uint32_t lo = end - room;
    for (uint32_t i = kfN - nK; i < kfN; i++) { uint32_t o = kf[i % KF_CAP]; if (o >= lo) { start = o; break; } }
  }
  // Điểm tách: khung 'K' đầu tiên trong TAIL_S giây cuối. Ngắn thì một bản ghi.
  const float bpf = frames ? (float)head / frames : 45.0f;
  const uint32_t tailB = (uint32_t)(TAIL_S * (logHz ? logHz : 800) * bpf);
  uint32_t split = start;
  if (end - start > tailB + tailB / 2)
    for (uint32_t i = kfN - nK; i < kfN; i++) { uint32_t o = kf[i % KF_CAP]; if (o >= end - tailB && o > start) { split = o; break; } }
  const uint32_t lenA = split > start ? synthS(start) + (split - start) : 0;
  const uint32_t nbA = lenA ? (HDR4 + lenA + BLK - 1) / BLK : 0;
  const uint32_t preB = synthS(split), lenB = preB + (end - split), nbB = (HDR4 + lenB + BLK - 1) / BLK;
  saving = true; abortReq = false; savePct = 0; saveDone = false;
  dlStop();                                       // đang tải log flash dở: dừng, bỏ ánh xạ trước khi xóa / ghi flash
  uint32_t t0 = millis();
  // Giải phóng chỗ: chỉ bản ghi cũ nằm trên các khối sắp dùng bị vô hiệu
  int dropped = 0;
  for (int i = 0; i < recN; ) {
    if (overlaps(recs[i], wBlk, nbA + nbB)) { invalidate(recs[i]); dropRec(i); dropped++; }
    else i++;
  }
  const uint32_t seqA = nextSeq, seqB = nextSeq + (nbA ? 1 : 0), w0 = wBlk;
  // 1) phần cuối chuyến trước (đặt sau vùng của phần đầu để thứ tự trên flash vẫn theo thời gian)
  synthS(split);
  bool okB = writeRec((w0 + nbA) % nBlk, seqB, sbuf, preB, split, end - split, 0, nbA ? 35 : 100);
  float tB = (millis() - t0) / 1000.0f;
  bool okA = true;
  if (okB && nbA) {                               // 2) phần đầu
    uint32_t preA = synthS(start);
    okA = writeRec(w0, seqA, sbuf, preA, start, split - start, 35, 100);
  }
  bool ok = okA && okB, ab = abortReq;
  if (ok) savedHead = end;
  flashScan();                                    // đọc lại từ flash (kể cả bản ghi dở nếu bị dừng / lỗi)
  savePct = 100;
  saving = false;
  if (ok) {
    saveDone = true;
    msgPush(0, "Blackbox: đã lưu %u KB vào flash (%.1f s; %.0f s cuối chuyến xong sau %.1f s) — flash có %d bản ghi%s",
            (unsigned)((lenA + lenB) >> 10), (millis() - t0) / 1000.0f, nbA ? TAIL_S : (end - start) / (bpf * (logHz ? logHz : 800)),
            tB, recN, dropped ? " (đã xóa chuyến cũ nhất cho đủ chỗ)" : "");
  } else msgPush(ab ? 1 : 2, ab ? "Blackbox: dừng lưu flash để ARM — phần đã ghi vẫn giữ, phần còn lại vẫn trong RAM"
                                : "Blackbox: lỗi ghi flash — phần đã ghi vẫn giữ");
}

#ifdef BB_HOST_TEST
void testTail(float s) { TAIL_S = s; }
void testDoSave() { doSave(); }
void testReboot() { head = 0; kfN = 0; frames = 0; sN = 0; savedHead = 0; logging = false; pendingSave = false; flashScan(); }
#endif

static void saveTask(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    doSave();
  }
}

void loop() {
  if (dlActive && millis() - dlLastMs > 5000) dlStop();     // trình duyệt bỏ dở việc tải
  if (!pendingSave || gFc.armed || logging) return;
  pendingSave = false;
  bool force = forceSave; forceSave = false;
  if ((PRM(BB_SAVE) < 0.5f && !force) || !part || !nBlk) return;
  uint32_t s, e;
  if (!ramRange(savedHead, s, e)) return;        // không có gì mới
  if (!saveTaskH) xTaskCreatePinnedToCore(saveTask, "bbsave", 4096, nullptr, 1, &saveTaskH, CORE_SYSTEM);
  saving = true;                                 // chặn arm ngay từ bây giờ
  msgPush(0, "Blackbox: đang lưu vào flash — chờ xong rồi mới rút pin");
  xTaskNotifyGive(saveTaskH);
}

bool busy() { return saving; }
uint8_t savePercent() { return (uint8_t)savePct; }
bool takeSaveDone() { bool d = saveDone; saveDone = false; return d; }

#ifndef BB_HOST_TEST
// ---------------- Hàng đợi khung từ vòng rate -> task nén ----------------
struct QItem { uint8_t kind; uint8_t div; uint32_t odr; int32_t v[NF]; };   // kind: 0 khung, 1 bắt đầu phiên, 2 kết thúc
static constexpr uint32_t QN = 24;                                         // ~7 KB DRAM ≈ 15 ms log ở 1,6 kHz
static QItem qBuf[QN] FC_HOT_DATA;
static volatile uint32_t qW = 0, qR = 0, qDrop = 0;
static TaskHandle_t encTaskH = nullptr;

static FC_HOT QItem* qSlot(bool ctrl) {
  uint32_t used = qW - qR;
  if (used >= QN || (!ctrl && used >= QN - 2)) { qDrop = qDrop + 1; return nullptr; }   // 2 chỗ dành cho bắt đầu/kết thúc
  return &qBuf[qW % QN];
}
static FC_HOT void qCommit() { __sync_synchronize(); qW = qW + 1; }
FC_HOT void qFrame(const int32_t* v) { QItem* it = qSlot(false); if (!it) return; it->kind = 0; memcpy(it->v, v, sizeof(it->v)); qCommit(); }
FC_HOT void qStart(uint32_t odrHz, uint8_t div) { QItem* it = qSlot(true); if (!it) return; it->kind = 1; it->odr = odrHz; it->div = div; qCommit(); }
FC_HOT void qEnd() { QItem* it = qSlot(true); if (!it) return; it->kind = 2; qCommit(); }
uint32_t qDropped() { return qDrop; }

static void encTask(void*) {
  for (;;) {
    while (qR != qW) {
      QItem& it = qBuf[qR % QN];
      if (it.kind == 0) log(it.v);
      else if (it.kind == 1) sessionStart(it.odr, it.div);
      else sessionEnd();
      __sync_synchronize();
      qR = qR + 1;
    }
    vTaskDelay(1);                                 // 1 kHz: hàng đợi 24 khung đủ cho log tới 3,2 kHz (+ chậm vài ms)
  }
}
static void startEncoder() {
  if (!encTaskH) xTaskCreatePinnedToCore(encTask, "bbenc", 3072, nullptr, 2, &encTaskH, CORE_FLIGHT);
}
#else
static void startEncoder() {}
#endif
void abortSave() { if (saving) abortReq = true; }

bool saveNow(String& err) {
  if (gFc.armed || logging) { err = "Đang ARM"; return false; }
  if (saving) { err = "Đang lưu"; return false; }
  uint32_t s, e;
  if (!ramRange(savedHead, s, e)) { err = ramRange(0, s, e) ? "Log trong RAM đã lưu hết vào flash" : "RAM chưa có log"; return false; }
  if (!part || !nBlk) { err = "Không có phân vùng flash"; return false; }
  forceSave = true; pendingSave = true;          // task hệ thống sẽ bắt đầu lưu
  return true;
}

bool erase(String& err) {
  if (gFc.armed || logging || saving) { err = "Đang ARM / đang lưu"; return false; }
  dlStop();
  head = 0; kfN = 0; frames = 0; pendingSave = false; savedHead = 0; sN = 0;
  for (int i = 0; i < recN; i++) invalidate(recs[i]);
  recN = 0;
  msgPush(0, "Blackbox: đã xóa log (RAM + flash)");
  return true;
}

void status(Status& s) {
  s.state = !cap ? 0 : saving ? 3 : logging ? 2 : 1;
  uint32_t st, en;
  s.used = ramRange(0, st, en) ? en - st : 0;
  s.unsaved = ramRange(savedHead, st, en) ? en - st : 0;
  s.cap = cap; s.savePct = savePct; s.frames = frames;
  float bpf = frames ? (float)head / frames : 45.0f;     // byte trung bình mỗi khung
  s.seconds = logHz ? s.used / bpf / logHz : 0;
  s.saved = 0; s.savedSec = 0;
  for (int i = 0; i < recN; i++) { s.saved += recs[i].len; if (recs[i].logHz) s.savedSec += recs[i].frames / (float)recs[i].logHz; }
  s.flights = recN;
  s.partial = 0; for (int i = 0; i < recN; i++) s.partial += recs[i].partial;
}

// ---------------- Tải về ----------------
// RAM: [header][khung 'S' dựng lại nếu cần][dữ liệu RAM]. Flash: [header][bản ghi cũ nhất]...[bản ghi mới nhất]
bool downloading() { return dlActive && millis() - dlLastMs < 3000; }
uint8_t downloadPct() { return dlTotal ? (uint8_t)((uint64_t)dlSent * 100 / dlTotal) : 0; }

size_t openDownload(int src) {
  if (gFc.armed || logging || saving) return 0;
  dlStop();
  xSemaphoreTake(dlMux, portMAX_DELAY);
  dlSrc = src; dlPre = 0;
  if (src == 0) {
    uint32_t s, e;
    if (!ramRange(0, s, e)) { xSemaphoreGive(dlMux); return 0; }
    dlStart = s; dlLen = e - s;
    dlPre = synthS(s); memcpy(dlS, sbuf, dlPre);
  } else {
    if (!part || !recN) { xSemaphoreGive(dlMux); return 0; }
    dlLen = 0; for (int i = 0; i < recN; i++) dlLen += recs[i].len;
    const void* p = nullptr;
    if (esp_partition_mmap(part, 0, ringSize(), ESP_PARTITION_MMAP_DATA, &p, &dlMapH) == ESP_OK) dlMap = (const uint8_t*)p;
    else { dlMap = nullptr; msgPush(1, "Blackbox: không ánh xạ được flash — tải chậm hơn"); }
  }
  uint32_t hz = src ? recs[recN - 1].logHz : logHz;
  dlHdr = "ESPBB1\n{\"fw\":\"" FW_NAME " " FW_VERSION "\",\"src\":\"";
  dlHdr += src ? "flash" : "ram";
  dlHdr += "\",\"v\":2,\"flights\":"; dlHdr += (int)(src ? recN : 0);
  if (src) {                                      // ranh giới bản ghi: bản lưu dở bị cắt giữa khung -> web giải mã riêng từng bản
    dlHdr += ",\"recs\":[";
    for (int i = 0; i < recN; i++) { if (i) dlHdr += ','; dlHdr += (int)recs[i].len; }
    dlHdr += "]";
  }
  dlHdr += ",\"logHz\":"; dlHdr += (int)hz;
  dlHdr += ",\"fields\":[";
  for (int i = 0; i < NF; i++) {
    char b[96];
    snprintf(b, sizeof(b), "%s{\"n\":\"%s\",\"s\":%g,\"p\":%u,\"u\":\"%s\"}", i ? "," : "", FIELDS[i].n, FIELDS[i].scale, FIELDS[i].pred, FIELDS[i].unit);
    dlHdr += b;
  }
  dlHdr += "],\"params\":[";
  for (int i = 0; i < PARAM_COUNT; i++) { if (i) dlHdr += ','; dlHdr += '"'; dlHdr += PARAM_DEFS[i].name; dlHdr += '"'; }
  dlHdr += "]}\n";
  dlTotal = dlHdr.length() + dlPre + dlLen; dlSent = 0; dlLastMs = millis(); dlActive = true;
  xSemaphoreGive(dlMux);
  return dlTotal;
}

size_t readDownload(uint8_t* out, size_t maxLen, size_t index) {
  xSemaphoreTake(dlMux, portMAX_DELAY);
  size_t hl = dlHdr.length(), total = hl + dlPre + dlLen, n = 0;
  if (!dlActive || index >= total) { xSemaphoreGive(dlMux); return 0; }   // đã dừng (lưu / xóa flash) hoặc xong
  if (maxLen > total - index) maxLen = total - index;
  const uint32_t R = ringSize();
  while (n < maxLen) {
    size_t i = index + n, m = maxLen - n;
    if (i < hl) { if (m > hl - i) m = hl - i; memcpy(out + n, dlHdr.c_str() + i, m); }
    else if (i < hl + dlPre) { size_t o = i - hl; if (m > dlPre - o) m = dlPre - o; memcpy(out + n, dlS + o, m); }
    else {
      uint32_t o = i - hl - dlPre;
      if (dlSrc == 0) ramCopy(dlStart + o, out + n, m);
      else {                                       // tìm bản ghi chứa vị trí o
        int r = 0; while (r < recN - 1 && o >= recs[r].len) { o -= recs[r].len; r++; }
        if (m > recs[r].len - o) m = recs[r].len - o;
        uint32_t a = (recs[r].data + o) % R;
        if (dlMap) {                               // memcpy qua cache, có quay vòng
          uint32_t first = m < R - a ? m : R - a;
          memcpy(out + n, dlMap + a, first);
          if (m > first) memcpy(out + n + first, dlMap, m - first);
        } else if (!flashRead(a, out + n, m)) memset(out + n, 0, m);
      }
    }
    n += m;
  }
  dlSent = index + n; dlLastMs = millis();
  if (dlSent >= total) dlUnmapLocked();           // xong
  xSemaphoreGive(dlMux);
  return n;
}

}  // namespace Blackbox
