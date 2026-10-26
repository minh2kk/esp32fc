#pragma once
#include "WiFi.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <fcntl.h>
#include <vector>
// UDP thật qua socket POSIX (cổng lấy từ biến môi trường SITL_PORT nếu có)
class WiFiUDP {
  int fd = -1; uint8_t rx[2048]; int rxn = 0, rxp = 0; sockaddr_in from{}; std::vector<uint8_t> tx; sockaddr_in to{};
 public:
  bool begin(uint16_t port) {
    const char* e = getenv("SITL_PORT"); if (e) port = atoi(e);
    fd = socket(AF_INET, SOCK_DGRAM, 0); sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = inet_addr("127.0.0.1");
    if (bind(fd, (sockaddr*)&a, sizeof(a))) return false;
    fcntl(fd, F_SETFL, O_NONBLOCK); return true;
  }
  int parsePacket() { socklen_t l = sizeof(from); rxn = recvfrom(fd, rx, sizeof(rx), 0, (sockaddr*)&from, &l); rxp = 0; return rxn > 0 ? rxn : 0; }
  IPAddress remoteIP() { return IPAddress(from.sin_addr.s_addr); }
  uint16_t remotePort() { return ntohs(from.sin_port); }
  int read(uint8_t* b, int n) { int k = std::min(n, rxn - rxp); memcpy(b, rx + rxp, k); rxp += k; return k; }
  int beginPacket(IPAddress ip, uint16_t port) { tx.clear(); to = {}; to.sin_family = AF_INET; to.sin_port = htons(port); to.sin_addr.s_addr = ip.a; return 1; }
  size_t write(const uint8_t* b, size_t n) { tx.insert(tx.end(), b, b + n); return n; }
  int endPacket() { return sendto(fd, tx.data(), tx.size(), 0, (sockaddr*)&to, sizeof(to)) > 0; }
};
