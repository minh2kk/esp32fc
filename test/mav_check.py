# Đối chiếu mavlink_codec.h với pymavlink:  python3 mav_check.py <đường dẫn file chạy mav_check>
import sys, subprocess
from pymavlink.dialects.v20 import common as m
exe = sys.argv[1]
mav = m.MAVLink(None, srcSystem=255, srcComponent=190); mav.robust_parsing = True
ok = 0
for line in subprocess.run([exe, 'enc'], capture_output=True, text=True).stdout.split():
    msgs = mav.parse_buffer(bytes.fromhex(line)) or []
    for x in msgs:
        if x.get_type() == 'BAD_DATA': print('LỖI', x); continue
        ok += 1; print('pymavlink đọc:', x)
print('== pymavlink giải mã đúng', ok, 'gói ==')
def pk(msg, v1=False):
    mm = m.MAVLink(None, 255, 190)
    if v1: mm.WIRE_PROTOCOL_VERSION = '1.0'
    return msg.pack(mm, force_mavlink1=v1).hex()
tests = [
  m.MAVLink_param_set_message(1, 1, b'RATE_RLL_P', 38.5, 9),
  m.MAVLink_param_request_read_message(1, 1, b'ALT_P', -1),
  m.MAVLink_mission_item_int_message(1, 1, 3, 3, 16, 0, 1, 2.0, 0, 0, 0, 210123456, 1058765432, 25.0, 0),
  m.MAVLink_mission_count_message(1, 1, 7, 0),
  m.MAVLink_command_long_message(1, 1, 512, 0, 148, 0, 0, 0, 0, 0, 7),
  m.MAVLink_follow_target_message(1000, 2, 210123456, 1058765432, 3.0, [1.2, -0.5, 0], [0,0,0], [1,0,0,0], [0,0,0], [0,0,0], 0),
  m.MAVLink_heartbeat_message(6, 8, 0, 0, 4, 3),
  m.MAVLink_param_request_list_message(1, 1),
]
for t in tests:
    for v1 in (False, True):
        h = pk(t, v1)
        print(('v1 ' if v1 else 'v2 ') + subprocess.run([exe, 'dec', h], capture_output=True, text=True).stdout.strip().replace('\n', ' | '))
