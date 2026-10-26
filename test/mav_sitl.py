# Lái dịch vụ MAVLink của firmware (chạy trên PC: mav_sitl) bằng pymavlink như một GCS thật.
#   SITL_PORT=14650 ./mav_sitl 20 &  python3 mav_sitl.py
import time, sys, os
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil
m = mavutil.mavlink_connection('udpout:127.0.0.1:14651', source_system=255, source_component=190)
mav = m.mav
def hb():
    mav.heartbeat_send(6, 8, 0, 0, 0)
hb()
h = m.wait_heartbeat(timeout=5); print('1) HEARTBEAT: type', h.type, 'autopilot', h.autopilot, 'sys', m.target_system)
# --- Tham số ---
t = time.time(); mav.param_request_list_send(1, 1); got = {}; cnt = None
while time.time() - t < 5:
    x = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
    if x: got[x.param_index] = (x.param_id, x.param_value); cnt = x.param_count
    if cnt and len(got) == cnt: break
print(f'2) PARAM list: nhận {len(got)}/{cnt} tham số trong {time.time()-t:.2f} s; ví dụ', got.get(8))
mav.param_set_send(1, 1, b'RATE_RLL_P', 38.5, 9)
x = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2); print('3) PARAM_SET RATE_RLL_P=38.5 ->', x.param_id, x.param_value)
mav.param_set_send(1, 1, b'ALT_P', 99, 9)
x = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2); print('   PARAM_SET ALT_P=99 (max 5) ->', x.param_id, x.param_value)
# --- Mission upload: takeoff (bỏ qua) + 3 waypoint + land, theo đúng thứ tự giao thức ---
F = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
items = [(22, 0, 0, 0, 10), (16, 2, 21.0290, 105.8550, 15), (19, 5, 21.0295, 105.8545, 20), (16, 0, 21.0288, 105.8538, 12), (21, 0, 21.0285, 105.8542, 0)]
mav.mission_count_send(1, 1, len(items), 0); t = time.time(); acked = None; reqs = []
while time.time() - t < 8:
    x = m.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'], blocking=True, timeout=1)
    if not x: continue
    if x.get_type() == 'MISSION_ACK': acked = x.type; break
    s = x.seq; reqs.append(s); c, p1, la, lo, al = items[s]
    if s == 2 and reqs.count(2) == 1: continue          # giả lập mất gói: FC phải hỏi lại sau 1 s
    mav.mission_item_int_send(1, 1, s, F, c, 0, 1, p1, 0, 0, 0, int(la * 1e7), int(lo * 1e7), al, 0)
print('4) MISSION upload: FC hỏi các điểm', reqs, '-> ACK', acked, '(0 = accepted)', f'{time.time()-t:.1f} s')
# --- Mission download ---
mav.mission_request_list_send(1, 1, 0); x = m.recv_match(type='MISSION_COUNT', blocking=True, timeout=2); n = x.count; out = []
for s in range(n):
    mav.mission_request_int_send(1, 1, s, 0); y = m.recv_match(type='MISSION_ITEM_INT', blocking=True, timeout=2)
    out.append((y.seq, y.command, round(y.x * 1e-7, 6), round(y.y * 1e-7, 6), y.z, y.param1, y.frame))
mav.mission_ack_send(1, 1, 0, 0)
print('5) MISSION download:', n, 'điểm'); [print('   ', o) for o in out]
mav.mission_request_list_send(1, 1, 1); x = m.recv_match(type='MISSION_COUNT', blocking=True, timeout=2); print('   hàng rào (type 1): count', x.count)
# --- Lệnh ---
mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0); x = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=2); print('6) ARM từ GCS -> ACK result', x.result, '(2 = DENIED)')
mav.command_long_send(1, 1, 512, 0, 148, 0, 0, 0, 0, 0, 0); x = m.recv_match(type='AUTOPILOT_VERSION', blocking=True, timeout=2); print('   REQUEST_MESSAGE(AUTOPILOT_VERSION) -> caps', x.capabilities)
mav.command_long_send(1, 1, 410, 0, 0, 0, 0, 0, 0, 0, 0); x = m.recv_match(type='HOME_POSITION', blocking=True, timeout=2); print('   GET_HOME_POSITION ->', x.latitude, x.longitude)
st = m.recv_match(type='STATUSTEXT', blocking=True, timeout=2); print('   STATUSTEXT (bỏ dấu):', st.text if st else None)
# --- Follow target (không gửi vận tốc: FC tự suy) ---
for k in range(6):
    mav.follow_target_send(int(time.time()*1000), 0, int((21.0285 + k * 1e-5) * 1e7), int(105.8542e7), 5.0, [0, 0, 0], [0, 0, 0], [1, 0, 0, 0], [0, 0, 0], [0, 0, 0], 0)
    hb(); time.sleep(0.5)
print('7) FOLLOW_TARGET: 6 điểm, đi về bắc ~1,1 m mỗi 0,5 s (2,2 m/s)')
# --- Luồng telemetry trong 3 s (lúc này FC giả lập đang chạy mission) ---
cnt = {}; reached = []; cur = None; t = time.time()
while time.time() - t < 3:
    x = m.recv_match(blocking=True, timeout=0.3)
    if not x: continue
    cnt[x.get_type()] = cnt.get(x.get_type(), 0) + 1
    if x.get_type() == 'MISSION_ITEM_REACHED': reached.append(x.seq)
    if x.get_type() == 'MISSION_CURRENT': cur = (x.seq, x.total, x.mission_state)
    if x.get_type() == 'HEARTBEAT': hb()
print('8) Luồng 3 s:', dict(sorted(cnt.items())))
print('   MISSION_CURRENT', cur, ' ITEM_REACHED', reached)
