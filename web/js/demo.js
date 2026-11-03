// Chế độ mô phỏng (không có FC)
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
/* ======================= DEMO / SIMULATOR ======================= */
const Demo = (() => {
  let timer = null, t0 = 0, armed = false, cal = [0, 0, 0, 0], calT = 0, mt = { active: false, v: [0, 0, 0, 0], last: 0 }, P = {}, fftOn = false, cpuOn = false, cpuK = 0, bbUsed = 0, bbSaved = 0, bbSaveT = 0, demoAt = { st: 0, ax: 0, prog: 0, have: 0 }, demoLed = "00ff00".repeat(4).concat("ff0000".repeat(4)).repeat(8);
  const base = [21.028511, 105.854167];
  let dMis = [[21.028691, 105.854167, 12, 0, 0], [21.028691, 105.854407, 15, 3, 0], [21.028421, 105.854407, 15, 0, 0], [21.028511, 105.854167, 2, 0, 1]].map(w => w.slice()), dCm = 0, dMap = 0;
  function emit(m) { setTimeout(() => onMsg(m), 0); }
  function msg(m, s = 0) { emit({ t: "msg", m, s }); }
  function params() { return DEMO_PARAMS.map(p => ({ ...p, v: P[p.n] ?? p.d })); }
  function tick() {
    const t = (performance.now() - t0) / 1000;
    if (armed && t > 12 && demoAt.st === 0 && !demoAt.have) { demoAt.st = 1; msg("AUTOTUNE: bật — treo ổn định (ANGLE/ALTHOLD/POSHOLD), thả cần. Máy tự lắc nhẹ từng trục ~5 s"); }
    if (demoAt.st === 1) { demoAt.st = 2; demoAt.prog = 0; msg(`AUTOTUNE: đang đo trục ${["ROLL", "PITCH", "YAW"][demoAt.ax]} (${demoAt.ax + 1}/3)`); }
    else if (demoAt.st === 2) { demoAt.prog += 2.5; if (demoAt.prog >= 100) { demoAt.st = 3; demoAt.prog = 0; } }
    else if (demoAt.st === 3) { msg(`AUTOTUNE: ${["ROLL", "PITCH", "YAW"][demoAt.ax]} A=${[33800, 31200, 4100][demoAt.ax]}, motor τ=${[24, 25, 32][demoAt.ax]} ms, trễ 2.5 ms, khớp ${[98, 97, 84][demoAt.ax]}%`);
      if (++demoAt.ax < 3) demoAt.st = 1; else { demoAt.st = 4; demoAt.have = 1; demoAt.ax = 2; msg("AUTOTUNE: XONG — đang bay bằng PID mới. Giữ công tắc rồi hạ cánh + DISARM để LƯU; gạt tắt = trả PID cũ"); } }
    const thrUs = armed ? 1450 + 80 * Math.sin(t * 0.3) : 1000;
    const rc = [1500 + 120 * Math.sin(t * 0.7), 1500 + 90 * Math.sin(t * 0.5 + 1), thrUs, 1500 + 60 * Math.sin(t * 0.2), armed ? 1900 : 1000, 1500, 1000, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500].map(Math.round);
    const roll = armed ? 12 * Math.sin(t * 0.7) : 1.2 * Math.sin(t * 0.4), pitch = armed ? -9 * Math.sin(t * 0.5 + 1) : 0.6 * Math.cos(t * 0.3);
    const hdg = ((t * 6) % 360 + 360) % 360;
    const rr = armed ? 22 : 0, R = rr * Math.min(1, t / 20);
    const lat = base[0] + (R * Math.cos(t * 0.15)) / 111320, lon = base[1] + (R * Math.sin(t * 0.15)) / (111320 * Math.cos(base[0] * Math.PI / 180));
    const alt = armed ? 8 + 1.5 * Math.sin(t * 0.25) : 0.05 * Math.sin(t);
    const v = 11.6 - t * 0.002;
    const mag = [0.32 * Math.cos(-hdg * Math.PI / 180), 0.32 * Math.sin(-hdg * Math.PI / 180), -0.38];
    if (cal[0] === 4) { const a = t * 1.3, b = t * 0.47; mag[0] = 0.45 * Math.cos(a) * Math.cos(b) + 0.05; mag[1] = 0.45 * Math.sin(a) * Math.cos(b) - 0.03; mag[2] = 0.45 * Math.sin(b) + 0.02; }
    if (cal[0] === 1 || cal[0] === 2 || cal[0] === 3) { cal[1] = Math.min(1, (performance.now() - calT) / 800); if (cal[1] >= 1) { if (cal[0] === 3) { cal[2] |= 1 << cal.pos; msg(`Accel: đã chụp mặt ${cal.pos + 1}`); if (cal[2] === 63) { msg("Accel cal OK: ofs 0.012 -0.008 0.021  scl 0.998 1.003 0.994"); cal = [0, 0, 0, 0]; } else cal[0] = 3.5; } else { msg(cal[0] === 1 ? "Gyro cal OK: bias 0.31 -0.22 0.08 dps" : "Level cal OK: trim R0.84° P-0.41°"); cal = [0, 0, cal[2], 0]; } } }
    if (cal[0] === 4) cal[3]++;
    const mtOn = mt.active && performance.now() - mt.last < 1500; if (mt.active && !mtOn) { mt.active = false; msg("Motor test: dừng (hết thời gian)"); }
    const thr = armed ? 0.42 + 0.04 * Math.sin(t * 0.3) : 0;
    const mot = armed ? [thr + 0.03 * Math.sin(t * 3), thr - 0.02 * Math.sin(t * 3), thr + 0.02 * Math.cos(t * 3), thr - 0.03 * Math.cos(t * 3)] : mtOn ? mt.v.slice() : [0, 0, 0, 0];
    const gy = [8.4 * Math.cos(t * 0.7) * (armed ? 10 : 1) + (Math.random() - .5) * 2, -4.5 * Math.cos(t * 0.5 + 1) * (armed ? 10 : 1) + (Math.random() - .5) * 2, armed ? 6 : 0.2];
    const tc = t % 90, rthSt = armed && tc >= 45 && tc < 75 ? (tc < 50 ? 1 : tc < 60 ? 2 : tc < 63 ? 3 : 4) : 0;
    const fm = 120 + 300 * thr, dyn = [fm, 2 * fm, Math.min(600, 3 * fm)].map(v => Math.min(600, v));
    if (armed) bbUsed = Math.min(6.5 * 1048576, bbUsed + 72000 * 0.05);
    const saving = bbSaveT && performance.now() - bbSaveT < 3000; if (bbSaveT && !saving) { bbSaveT = 0; bbSaved = bbUsed; msg(`Blackbox: đã lưu ${(bbUsed / 1024).toFixed(0)} KB vào flash (2.9 s)`); }
    if (cpuOn && ++cpuK % 20 === 0) {
      const j = () => 1 + (Math.random() - 0.5) * 0.1;
      emit({ t: "cpu", at: [38, 21, 34, 12, 9, armed ? 26 : 4, 11].map(v => +(v * j()).toFixed(1)), sy: [9000, 14000, 21000, 1500, 52000, 6000, 3000].map(v => Math.round(v * j())),
        tk: armed ? undefined : [["rate", 1, 46.5 * j(), 24, 5200], ["dynfft", 1, 3.1 * j(), 1, 2900], ["IDLE1", 1, 50.4, 0, 900], ["attitude", 0, 6.6 * j(), 21, 4100], ["system", 0, 10.7 * j(), 5, 3600],
          ["async_tcp", 0, 4.2 * j(), 10, 5100], ["wifi", 0, 3.8 * j(), 23, 2700], ["tiT", 0, 1.9 * j(), 18, 2200], ["esc", 0, 0.9, 22, 1800], ["atune", 0, 0, 1, 5900], ["IDLE0", 0, 71.9, 0, 800]] });
    }
    if (fftOn) {
      const ax = [0, 1, 2].map(a => Array.from({ length: 64 }, (_, k) => { const f = k * 12.5; let v = 8 - f / 60 + (Math.random() - 0.5) * 4; dyn.forEach((d, j) => v += (armed || mtOn ? 28 - j * 9 - a * 4 : 0) * Math.exp(-(((f - d) / 18) ** 2))); return Math.round(v); }));
      emit({ t: "fft", fs: 1600, ax });
    }
    const blk = armed ? 0 : (cal[0] ? 256 : 0) | (mtOn ? 128 : 0) | (saving ? 2048 : 0);
    const T = {
      t: "tl", ms: Math.round(t * 1000), att: [roll, pitch, hdg], gy, ac: [Math.sin(pitch * Math.PI / 180), Math.sin(roll * Math.PI / 180), Math.cos(roll * Math.PI / 180) * Math.cos(pitch * Math.PI / 180)].map(x => x + (Math.random() - .5) * 0.01),
      ar: [0.012, -0.008, 1.021], mg: mag, mc: mag.map(x => x * 1.1), mh: hdg + (Math.random() - .5) * 2, myr: 0.98, alt, vz: armed ? 0.37 * Math.cos(t * 0.25) : 0, at: armed ? 8 : 0, bp: 101325 - alt * 12, bT: 31.4,
      gps: [1, 13, lat, lon, 18 + alt, armed ? R * 0.15 : 0.1, (hdg + 90) % 360, 0.78, 115200], gpx: [1580, Math.round(t * 30), 0, Math.round(t * 10), 3, Math.round(t * 1580)], rc, lnk: [1, -48 - Math.round(4 * Math.sin(t)), 100, 9], bat: [v, 3, (v / 3 - 3.3) / 0.9 * 100, v / 3 < 3.5 ? 1 : 0, 0],
      arm: armed ? 1 : 0, mode: 1, fs: 0, blk, mot, thr, loop: [3200, 58, 92, 500, 64, 118], st: 127, imT: 38.2, cal: [Math.floor(cal[0]), cal[1], cal[2], cal[3]],
      sp: [roll * 5, pitch * 5, 0], pid: [0.02 * Math.sin(t * 3), -0.015 * Math.cos(t * 3), 0.01], ff: [0.01 * Math.cos(t * 0.7), 0.008 * Math.sin(t * 0.5), 0], dg: [20 + 8 * Math.abs(Math.sin(t)), 23 + 9 * Math.abs(Math.cos(t)), 0].map(v => v * (armed ? 0.92 : 1)), pon: armed ? 3 : 0, bx: armed ? (2 | 4 | 16 | 128) : 4, am: armed ? (2 | 4 | 16 | 128) : 4, hov: 0.43, hl: armed ? 1 : 0, ae: alt + 0.05, ab: 0.12, bc: armed ? -0.4 - t * 0.003 : 0, bcok: armed ? 1 : 0, vib: [4.2 + Math.random(), 3.9 + Math.random(), 6.1 + Math.random()], clip: 0, lnd: 0, nav: [armed ? (1 | 2 | 4 | 8 | 16 | 32 | 64) : (1 | 2 | 4 | 8 | 16 | 64), 0.3 * Math.sin(t * 0.4), 0.2 * Math.cos(t * 0.3), 0.1 * Math.cos(t * 0.4), -0.06 * Math.sin(t * 0.3), 0, 0, 0.9, Math.max(0.4, R), ((t * 0.15 * 180 / Math.PI) % 360 + 360) % 360, 0, 0.12], ekf: [0.4 + 0.05 * Math.sin(t), 0.11, 0.08, 0.05, 0.9 + 0.3 * Math.sin(t * 0.7), 1.1], tpa: armed ? 0.92 : 1, ag: 1 + Math.abs(Math.sin(t * 0.3)) * 0.4, mt: mtOn ? 1 : 0, heap: 214000,
      rf: [1, 1, 115200, 2700, 100, 3, 100, 100, armed ? Math.min(alt, 9) + 0.02 * Math.random() : 0.05, 1, 180, 4, 1, armed ? Math.min(alt, 9) : 0.05, armed ? 0.37 * Math.cos(t * 0.25) : 0, armed && alt < 4 ? 1 : 0, 2, 7, 0, 0, 1],
      fl: [0.2 * Math.sin(t), 0.15 * Math.cos(t), 1, 140, 1, 1, armed && alt < 4 ? 1 : 0, 0.3 * Math.sin(t * 0.4), 0.2 * Math.cos(t * 0.3), 0, 0, 0, 0], actl: alt,
      lt: [14.2, 9.8, 7.1, 12.4, 9.6, 96, 0], osc: armed ? [0.021, 0.034, 0.018, 0.029, 0.4] : [0, 0, 0, 0, 0],
      auto: [armed && t % 90 < 8 ? (t % 90 < 1.5 ? 1 : t % 90 < 5 ? 2 : 3) : 0, 1.0], atn: [demoAt.st, demoAt.ax, Math.round(demoAt.prog), 0.12, demoAt.have, demoAt.have, 0],
      x: (() => { const ph = t % 90, mis = armed && ph >= 20 && ph < 44 && dMis.length; const mi = mis ? Math.min(dMis.length - 1, Math.floor((ph - 20) / 6)) : 0;
        return [0, armed ? Math.max(0, 420 - t * 1.2) : -1, 1, 1, armed ? 120 + 300 * thr : 0, 1.8, -2.4, armed && t > 30 ? 1 : 0, dCm ? 0 : 12, 6.3, 4.1,
          mis ? 1 : 0, mi, dMis.length, mis ? (dMis[mi][3] && (ph - 20) % 6 > 3 ? 1 : 0) : 0, mis ? 6 * (1 - ((ph - 20) % 6) / 6) * 4 : 0, 0, 5, 2, 0, -1, 1, Math.round(t * 38), Math.round(t * 2), 1, 1, 2]; })(),
      dn: [dyn, dyn.map(v => v + 3), dyn.map(v => v - 4)], bb: [saving ? 3 : armed ? 2 : 1, Math.round(bbUsed), 6815744, Math.round(bbSaved), saving ? Math.round((performance.now() - bbSaveT) / 30) : 100, bbUsed / 72000, bbSaved / 72000], rth: [rthSt, 0, 20, 0], az: [0.18 + 0.03 * Math.sin(t * 0.1), armed ? 0.3 * Math.sin(t * 1.3) + (Math.random() - .5) * 0.2 : 0, armed ? 0.25 * Math.sin(t * 1.3 - 0.3) : 0, 11.7 / v, 0, 0],
    };
    onMsg(T);
  }
  function cmd(o) {
    switch (o.cmd) {
      case "get_params": emit({ t: "params", list: params() }); break;
      case "set_param": { const p = DEMO_PARAMS.find(x => x.n === o.name); if (p) { P[p.n] = Math.min(p.mx, Math.max(p.mn, +o.value)); emit({ t: "param", n: p.n, v: P[p.n], ok: true }); } break; }
      case "save_params": msg("Đã lưu tham số vào flash"); break;
      case "reset_params": P = {}; emit({ t: "params", list: params() }); msg("Đã khôi phục tham số mặc định", 1); break;
      case "cal_gyro": cal = [1, 0, cal[2], 0]; calT = performance.now(); break;
      case "cal_level": cal = [2, 0, cal[2], 0]; calT = performance.now(); break;
      case "acc6_start": cal = [3.5, 0, 0, 0]; msg("Accel 6 mặt: bắt đầu — đặt máy từng mặt và bấm Chụp"); break;
      case "acc6_capture": if (cal[0] >= 3 && cal[0] < 4) { cal[0] = 3; cal.pos = o.pos; cal[1] = 0; calT = performance.now(); } else emit({ t: "ack", cmd: o.cmd, ok: false, msg: "Bấm Bắt đầu trước" }); break;
      case "cal_cancel": cal = [0, 0, 0, 0]; msg("Đã hủy hiệu chuẩn", 1); break;
      case "mag_start": cal = [4, 0, cal[2], 0]; msg("Mag cal: xoay máy theo mọi hướng (cả 3 trục)..."); break;
      case "mag_finish": if (cal[0] === 4 && cal[3] > 300) { cal = [0, 0, cal[2], 0]; msg("Mag cal OK: ofs 0.051 -0.029 0.018 | scl 1.012 0.987 1.002"); } else { emit({ t: "ack", cmd: o.cmd, ok: false, msg: "Thiếu dữ liệu: hãy xoay đủ cả 3 trục" }); } break;
      case "motor_test": if (!o.confirm) break; mt.v = [0, 0, 0, 0].map((_, i) => (o.motor === 0 || o.motor === i + 1) ? o.value : 0); if (!mt.active) msg("Motor test BẮT ĐẦU — đảm bảo đã tháo cánh quạt!", 1); mt.active = true; mt.last = performance.now(); break;
      case "motor_stop": mt.active = false; mt.v = [0, 0, 0, 0]; break;
      case "mis_get": emit({ t: "mis", ver: 3, wp: dMis }); break;
      case "mis_set": dMis = o.wp.map(w => w.slice()); emit({ t: "ack", cmd: o.cmd, ok: true, msg: dMis.length + " điểm" }); msg(`Web: đã lưu mission ${dMis.length} điểm`); emit({ t: "mis", ver: 4, wp: dMis }); break;
      case "follow_pos": break;
      case "compassmot_start": dCm = 1; cal = [6, 0, cal[2], 0]; msg("COMPASSMOT: BUỘC CHẶT máy xuống đất (cánh lắp, sẽ quay mạnh). ARM, tăng ga từ từ tới 60–75% trong ~10 s, giảm về 0 rồi DISARM", 1);
        setTimeout(() => { dCm = 0; cal = [0, 0, cal[2], 0]; msg("COMPASSMOT: nhiễu motor 12% từ trường ở ga 71% (tốt). Đã lưu bù: 0.021 -0.034 0.058 G"); }, 6000); break;
      case "compassmot_cancel": dCm = 0; cal = [0, 0, cal[2], 0]; msg("COMPASSMOT: đã hủy", 1); break;
      case "i2c_scan": emit({ t: "i2c", list: "0x2C 0x76" }); break;
      case "baro_zero": msg("Baro: đặt lại mốc 0 m"); break;
      case "batt_cal": msg("Pin: hệ số mới 4.3120"); break;
      case "esc_cal_begin": emit({ t: "ack", cmd: o.cmd, ok: false, msg: "DShot không cần hiệu chuẩn ESC" }); break;
      case "set_wifi": emit({ t: "ack", cmd: o.cmd, ok: true, msg: "Đã lưu — khởi động lại để áp dụng" }); break;
      case "reboot": msg("Mô phỏng: khởi động lại", 1); break;
      case "demo_arm": armed = !armed; msg(armed ? "ARMED (ANGLE)" : "DISARMED"); break;
      case "fft_on": fftOn = !!o.on; break;
      case "cpu_on": cpuOn = !!o.on; break;
      case "led_get": emit({ t: "led", c: demoLed }); break;
      case "led_set": demoLed = (o.c + demoLed.slice(o.c.length)).slice(0, 384); break;
      case "atune_get": emit({ t: "atune", have: demoAt.have, applied: demoAt.have, saved: 0, st: demoAt.st, ax: [
        { ok: 1, A: 33840, tau: 24, d: 2.5, r2: 0.984, wc: 11.5, pm: 55, old: [42, 70, 28, 20, 60], new: [57.5, 95.8, 51, 36.4, 88.7] },
        { ok: 1, A: 31200, tau: 25, d: 2.5, r2: 0.972, wc: 11.2, pm: 54, old: [46, 75, 32, 23, 65], new: [60.1, 98.0, 54.2, 39.0, 96.2] },
        { ok: 1, A: 4088, tau: 32, d: 1.9, r2: 0.836, wc: 4.0, pm: 53, old: [45, 80, 0, 0, 50], new: [153.6, 200, 0, 0, 500] }] }); break;
      case "atune_save": msg("AUTOTUNE: đã áp dụng + lưu PID mới (từ web)"); break;
      case "flow_cal_start": msg("Flow: bắt đầu hiệu chuẩn — lắc roll và pitch tại chỗ ~15 s"); setTimeout(() => msg("Flow hiệu chuẩn OK: Y→-roll, X→pitch, hệ số 1, trễ 12 ms, độ khớp 97% (1480 mẫu, lắc 1,6 rad/s)"), 4000); break;
      case "bb_save": if (!bbUsed) emit({ t: "ack", cmd: o.cmd, ok: false, msg: "RAM chưa có log" }); else { bbSaveT = performance.now(); msg("Blackbox: đang lưu vào flash — chờ xong rồi mới rút pin"); } break;
      case "bb_erase": bbUsed = bbSaved = 0; msg("Blackbox: đã xóa log (RAM + flash)"); break;
    }
    return true;
  }
  return {
    start() { t0 = performance.now(); clearInterval(timer); timer = setInterval(tick, 50); armed = false;
      emit({ t: "info", fw: "ESP32S3-FC", ver: "1.0.0", build: "mô phỏng", chip: "ESP32-S3", rev: 2, cpu: 240, flash: 16777216, psram: 8388608, heap: 214000, sketch: 1112702, sketchFree: 4194304 - 1112702, mac: "—", ip: "192.168.4.1", reset: "Power-on", esc: "DShot300", imuSpi: 20, escFast: false, baroAddr: 0x76, wifiMode: 0, ssid: "", apSsid: "ESP32S3-FC", imuEndian: "little", baroChip: "BMP388" });
      emit({ t: "params", list: params() });
      ["ICM45686 OK (little-endian)", "BMP280 OK", "QMC5883P OK", "WiFi AP 'ESP32S3-FC' — http://192.168.4.1", "Gyro cal OK: bias 0.31 -0.22 0.08 dps", "RC: đã kết nối"].forEach((m, i) => setTimeout(() => msg(m), 200 + i * 150));
      setTimeout(() => { if (S.demo) { armed = true; msg("ARMED (ANGLE) — mô phỏng bay vòng tròn"); } }, 2500);
    },
    stop() { clearInterval(timer); timer = null; armed = false; },
    cmd,
  };
})();
function startDemo() { if (S.ws) { S.ws.onclose = null; S.ws.close(); S.ws = null; } S.demo = true; setConn("demo"); home = null; track.length = 0; Demo.start(); showPage("data"); }
function stopDemo() { if (S.demo) { Demo.stop(); S.demo = false; } }

