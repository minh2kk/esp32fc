#pragma once
// Bộ ghi chuyến bay nhẹ ("hộp đen phụ") — sống sót khi FC khởi động lại giữa chừng và khi rút pin ngay sau khi hạ.
//
// Blackbox chính ghi 1,6 kHz vào PSRAM và chỉ lưu flash SAU khi DISARM (mất vài giây). Nếu FC khởi động lại khi đang
// bay (sụt áp / brownout, treo, lỗi) thì RAM mất sạch; nếu rút pin trước khi lưu xong thì cũng mất. Bộ này bù chỗ đó:
//   - 10 Hz, 20 s cuối (pin V/cell, 4 motor, ga, tư thế, độ cao, vận tốc đứng, chế độ, cờ an toàn) + 8 thông báo cuối,
//     giữ trong RTC RAM (~4,9 KB, không bị xóa khi CPU khởi động lại — chỉ mất khi mất điện hẳn);
//   - DISARM -> ghi ngay vào flash (khối 64 KB cuối phân vùng blackbox, 8 ô x 8 KB, ~30 ms) TRƯỚC khi blackbox lưu;
//   - khởi động lại mà RTC còn bản ghi đang bay -> lưu flash kèm lý do khởi động lại (Brownout / Panic / WDT ...)
//     và tóm tắt core dump (task + địa chỉ lỗi), báo đỏ trên web.
// Ghi RTC 10 Hz từ task hệ thống (core 0), không đụng vòng bay. Flash chỉ ghi khi đã DISARM.
#include <Arduino.h>

namespace FlightRec {
void begin();                                   // setup(), sau Blackbox::begin()
void service();                                 // task hệ thống, mỗi vòng
void note(uint8_t sev, const char* text);       // mỗi thông báo FC (từ hàng đợi thông báo, task hệ thống)
String listJson();                              // [{seq, dur, why, reset, ...}] mới nhất trước
String getJson(uint32_t seq);                   // một bản ghi đầy đủ ("" = không có)
const char* alert();                            // tóm tắt lần khởi động lại khi đang bay gần nhất ("" = không có)
}
