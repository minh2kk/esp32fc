// Kiểm tra bộ đọc giao thức MTF bằng luồng byte thật (MicoLink, MSPv2, MAVLink 1/2 do pymavlink sinh, có rác và gói hỏng)
//   g++ -O2 -std=c++17 -I../src test_mtf.cpp -o test_mtf && ./test_mtf stream.bin exp.txt
#include "mtf_proto.h"
#include <cstdio>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  std::ifstream f(argv[1], std::ios::binary);
  std::vector<unsigned char> d((std::istreambuf_iterator<char>(f)), {});
  std::ifstream e(argv[2]); std::vector<std::string> ex; std::string l; while (std::getline(e, l)) ex.push_back(l);
  MtfProto::Parser p; size_t k = 0; int bad = 0;
  auto near = [](double a, double b) { return fabs(a - b) < 1e-3 * (1 + fabs(b)); };
  for (unsigned char c : d) {
    if (!p.feed(c)) continue;
    if (k >= ex.size()) { bad++; continue; }
    std::istringstream s(ex[k++]); char t; s >> t;
    double a = 0, b = 0, c3 = 0, d4 = 0; s >> a >> b >> c3 >> d4;
    bool ok = true;
    if (t == 'M') ok = p.dist.fresh && p.flow.fresh && near(p.dist.m, a) && p.dist.ok && near(p.flow.x, b) && near(p.flow.y, c3) && p.flow.unit == MtfProto::FU_MICOLINK;
    if (t == 'R') ok = p.dist.fresh && !p.flow.fresh && near(p.dist.m, a) && p.dist.ok;
    if (t == 'F') ok = p.flow.fresh && near(p.flow.x, a) && near(p.flow.y, b) && p.flow.unit == MtfProto::FU_MSP;
    if (t == 'V') ok = p.flow.fresh && near(p.flow.x, a) && near(p.flow.y, b) && p.flow.unit == MtfProto::FU_MAV_RATE;
    if (t == 'P') ok = p.flow.fresh && near(p.flow.x, a) && near(p.flow.y, b) && p.flow.unit == MtfProto::FU_MAV_PIX && p.dist.fresh && near(p.dist.m, c3);
    if (!ok) { bad++; printf("SAI ở sự kiện %zu: %s (dist %.3f flow %.3f %.3f)\n", k, ex[k - 1].c_str(), p.dist.m, p.flow.x, p.flow.y); }
    p.dist.fresh = p.flow.fresh = false;
  }
  printf("Gói hợp lệ %u, lỗi CRC %u (gói hỏng cố ý: 50), gói khác bỏ qua %u\n", p.frames, p.crcErr, p.other);
  printf("Sự kiện khớp %zu/%zu, sai %d -> %s\n", k - bad, ex.size(), bad, (bad == 0 && k == ex.size()) ? "ĐẠT" : "LỖI");
  return bad != 0 || k != ex.size();
}
