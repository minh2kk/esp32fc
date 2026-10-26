import struct, random, sys
# cần: pip install pymavlink
from pymavlink.dialects.v20 import common as m2
from pymavlink.dialects.v10 import common as m1
random.seed(1)
out = bytearray(); exp = []
def mico(dist_mm, st, fx, fy, q, fs, seq):
    pl = struct.pack('<IIBBBBhhBBH', 1234, dist_mm, 77, 3, st, 0, fx, fy, q, fs, 0)
    f = bytes([0xEF, 0x10, 0x01, 0x51, seq & 255, len(pl)]) + pl
    return f + bytes([sum(f) & 255])
def crc8(data):
    c = 0
    for a in data:
        c ^= a
        for _ in range(8): c = ((c << 1) ^ 0xD5) & 255 if c & 0x80 else (c << 1) & 255
    return c
def msp(fn, pl):
    body = bytes([0]) + struct.pack('<HH', fn, len(pl)) + pl
    return b'$X<' + body + bytes([crc8(body)])
class F:  # file-like for pymavlink
    def write(self, b): pass
mv2 = m2.MAVLink(F(), srcSystem=1, srcComponent=158); mv2.robust_parsing = True
mv1 = m1.MAVLink(F(), srcSystem=1, srcComponent=158)
for i in range(50):
    d = random.randint(30, 9000); fx = random.randint(-300, 300); fy = random.randint(-300, 300)
    out += bytes(random.randint(0, 255) for _ in range(random.randint(0, 5)))   # rác
    out += mico(d, 1, fx, fy, 120, 1, i); exp.append(('M', d / 1000, fx / 100, fy / 100))
    bad = bytearray(mico(d, 1, fx, fy, 120, 1, i)); bad[10] ^= 0x55; out += bad          # gói hỏng
for i in range(30):
    d = random.randint(30, 9000); fx = random.randint(-5000, 5000); fy = random.randint(-5000, 5000)
    out += msp(0x1F01, struct.pack('<Bi', 200, d)); exp.append(('R', d / 1000))
    out += msp(0x1F02, struct.pack('<Bii', 150, fx, fy)); exp.append(('F', fx, fy))
    out += bytes(random.randint(0, 255) for _ in range(3))
for i in range(20):
    cm = random.randint(5, 800)
    m = mv2.distance_sensor_encode(i, 2, 1200, cm, 0, 0, 25, 0)
    out += m.pack(mv2); exp.append(('R', cm / 100))
    rx, ry = random.uniform(-2, 2), random.uniform(-2, 2)
    m = mv2.optical_flow_encode(i, 0, 10, -10, 0.0, 0.0, 200, 1.5, rx, ry)
    out += m.pack(mv2); exp.append(('V', rx, ry))
    m = mv1.optical_flow_encode(i, 0, 33, -44, 0.0, 0.0, 180, 0.8)
    out += m.pack(mv1); exp.append(('P', 33, -44, 0.8))
    m = mv2.heartbeat_encode(2, 0, 0, 0, 0)
    out += m.pack(mv2)
open('stream.bin', 'wb').write(out)
with open('exp.txt', 'w') as f:
    for e in exp: f.write(' '.join(str(x) for x in e) + '\n')
print(len(out), 'bytes', len(exp), 'expected events')
