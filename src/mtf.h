#pragma once
// MicoAir MTF-01P (ToF 12 m + optical flow PMW3901) trên UART0 — xem mtf_proto.h
namespace Mtf {
  void begin();
  void poll();     // gọi từ task hệ thống (core 0), không chặn
}
