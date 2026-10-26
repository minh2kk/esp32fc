// Kiểm tra chẩn đoán cảm biến phụ (web/bb_analyze.js → sensorDiag) bằng log tổng hợp đúng vật lý:
// máy bay qua lại theo vận tốc biết trước, tư thế + accel suy ra từ gia tốc đó, flow / GPS / la bàn có lỗi cài sẵn.
//   node test/bb_sensor_check.js
const { analyze } = require("../web/bb_analyze.js");
const hz = 1000, T = 70, n = hz * T, G = 9.80665, R2D = 180 / Math.PI;
let seed = 7; const rnd = () => { seed = (seed * 1103515245 + 12345) >>> 0; return (seed >>> 8) / 16777216 - 0.5; };
const P = { ACC_LPF_HZ: 20, ACC_HW_LPF: 2, RF_W: 3, FLOW_VEL_W: 4, FLOW_DELAY_MS: 10, FLOW_MXX: 100, FLOW_MXY: 0, FLOW_MYX: 0, FLOW_MYY: 100,
            GPS_DELAY_MS: 100, MAG_MOT_X: 0, MAG_MOT_Y: 0, MAG_MOT_Z: 0, ANG_P: 6, NAV_VEL_P: 3, NAV_POS_P: 1 };

// opt: flowLag (s), flowScale, flowNoise, gpsLag (s), magInt (G ở ga 1), vibHz, vibG, rfNoise, move (m/s)
function gen(opt) {
  const c = {}, F = k => (c[k] = new Float32Array(n));
  ["time", "throttle", "vbat", "loopUs", "roll", "pitch", "yaw", "alt", "vz", "flags", "rfAgl", "flowVx", "flowVy", "gpsVn", "gpsVe", "gpsSats", "gpsHacc",
   "velN", "velE", "navF", "mag[0]", "mag[1]", "mag[2]"].forEach(F);
  for (let a = 0; a < 3; a++) ["gyro", "gyroRaw", "setpoint", "acc"].forEach(k => F(`${k}[${a}]`));
  for (let m = 0; m < 4; m++) F(`motor[${m}]`);
  const mv = opt.move ?? 0.8, W = [[0.17, 1.0, 0.3], [0.31, 0.6, 1.1], [0.53, 0.35, 2.0], [0.9, 0.15, 0.7]];
  const vel = (t, ph) => W.reduce((s, [f, a, p]) => s + mv * a * Math.sin(2 * Math.PI * f * t + p + ph), 0);
  const acc = (t, ph) => W.reduce((s, [f, a, p]) => s + mv * a * 2 * Math.PI * f * Math.cos(2 * Math.PI * f * t + p + ph), 0);
  const gnd = 3 * hz;                                  // 3 s đầu: ARM, nằm đất, ga idle
  const Bn = [0.33, 0, 0.42];                          // từ trường Trái Đất (G, NED)
  const fq = [], gq = []; let gHoldN = 0, gHoldE = 0, fHx = 0, fHy = 0, rfH = -1;
  for (let i = 0; i < n; i++) {
    const t = i / hz, air = i >= gnd, k = air ? 1 : 0;
    const vN = k * vel(t, 0), vE = k * vel(t, 1.7), aN = k * acc(t, 0), aE = k * acc(t, 1.7);
    const psi = (0.6 * Math.sin(2 * Math.PI * t / 23) + 0.4) , cs = Math.cos(psi), sn = Math.sin(psi);
    // tư thế: trục z thân (FRD) ngược hướng lực riêng f = a − g
    const fN = aN, fE = aE, fD = -G, fm = Math.hypot(fN, fE, fD);
    const zh = [(cs * -fN + sn * -fE) / fm, (-sn * -fN + cs * -fE) / fm, G / fm];
    const phi = Math.asin(-zh[1]), th = Math.atan2(zh[0], zh[2]);
    c.roll[i] = phi * R2D; c.pitch[i] = th * R2D; c.yaw[i] = ((psi * R2D) % 360 + 360) % 360;
    const thr = air ? 0.42 + 0.06 * Math.sin(2 * Math.PI * t / 9) : 0.05;
    c.throttle[i] = thr; c.vbat[i] = 12; c.loopUs[i] = 100;
    c.flags[i] = 4 | 8 | (air ? 128 | 64 | 32 | 16384 | 32768 : 0); c.navF[i] = 32;
    const vib = opt.vibG ? opt.vibG * Math.sin(2 * Math.PI * opt.vibHz * t) : 0;
    c["acc[0]"][i] = 0.01 * rnd(); c["acc[1]"][i] = 0.01 * rnd(); c["acc[2]"][i] = fm / G + vib + 0.01 * rnd();
    for (let a = 0; a < 3; a++) { c[`gyro[${a}]`][i] = 1.5 * rnd() + (air ? 15 * Math.sin(2 * Math.PI * (5 + a) * t) : 0); c[`gyroRaw[${a}]`][i] = c[`gyro[${a}]`][i]; }
    for (let m = 0; m < 4; m++) c[`motor[${m}]`][i] = thr;
    if (i % 20 === 0) rfH = air ? 1 + (opt.rfNoise ?? 0.004) * rnd() * 3.46 : -1;     // laser 50 Hz
    c.alt[i] = 1; c.rfAgl[i] = rfH;
    // flow: vận tốc thân (tiến, phải) trễ + sai tỉ lệ + nhiễu
    fq.push([cs * vN + sn * vE, -sn * vN + cs * vE]);
    const dF = Math.round((opt.flowLag ?? 0.015) * hz), fv = fq.length > dF ? fq[fq.length - 1 - dF] : [0, 0], sc = opt.flowScale ?? 1, fnz = (opt.flowNoise ?? 0.02) * 3.46;
    const rl = (opt.rotLeak ?? 0) * Math.PI / 180;                                         // bù xoay sai: còn phần ω·h
    if (i % 10 === 0) { fHx = sc * fv[0] + fnz * rnd() - rl * c["gyro[1]"][i]; fHy = sc * fv[1] + fnz * rnd() + rl * c["gyro[0]"][i]; }   // flow 100 Hz
    c.flowVx[i] = fHx; c.flowVy[i] = fHy;
    // GPS: trễ + lấy mẫu 10 Hz
    gq.push([vN, vE]);
    const dG = Math.round((opt.gpsLag ?? 0.1) * hz);
    if (i % 100 === 0) { const g = gq.length > dG ? gq[gq.length - 1 - dG] : [0, 0]; gHoldN = g[0] + 0.03 * rnd(); gHoldE = g[1] + 0.03 * rnd(); }
    c.gpsVn[i] = gHoldN; c.gpsVe[i] = gHoldE; c.gpsSats[i] = 15; c.gpsHacc[i] = 0.9;
    c.velN[i] = vN; c.velE[i] = vE;
    // la bàn: B thân = Rᵀ·B_NED (FRD) -> FLU, cộng nhiễu motor theo ga trên trục z thân
    const cp = Math.cos(phi), sp = Math.sin(phi), ct = Math.cos(th), st = Math.sin(th);
    const R = [[ct * cs, sp * st * cs - cp * sn, cp * st * cs + sp * sn], [ct * sn, sp * st * sn + cp * cs, cp * st * sn - sp * cs], [-st, sp * ct, cp * ct]];
    const b = [0, 1, 2].map(j => R[0][j] * Bn[0] + R[1][j] * Bn[1] + R[2][j] * Bn[2]);
    const mi = (opt.magInt ?? 0) * thr;
    c["mag[0]"][i] = b[0] + 0.002 * rnd(); c["mag[1]"][i] = -b[1] + 0.002 * rnd(); c["mag[2]"][i] = -b[2] + mi + 0.002 * rnd();
  }
  return c;
}

const cases = [
  ["Flow trễ 60 ms + tỉ lệ 80 %", { flowLag: 0.06, flowScale: 0.8 }, [/Trễ optical flow thật (5[5-9]|6\d)/, /Tỉ lệ optical flow sai -2/], { FLOW_DELAY_MS: [50, 62], FLOW_MXX: [118, 132] }],
  ["Flow nhiễu 0,2 m/s", { flowNoise: 0.2 }, [/Optical flow nhiễu/], { FLOW_VEL_W: [2, 3.5] }],
  ["Flow chưa bù xoay (30 %)", { rotLeak: 0.3 }, [/Flow chưa bù hết chuyển động xoay/], {}],
  ["GPS trễ 180 ms (+ lấy mẫu 10 Hz)", { gpsLag: 0.18 }, [/Trễ GPS thật (1[6-9]\d|200)/], { GPS_DELAY_MS: [170, 200] }],
  ["Motor làm lệch la bàn", { magInt: 0.25 }, [/Motor làm lệch la bàn/], {}],
  ["Rung 45 Hz lọt vào ước lượng độ cao", { vibHz: 45, vibG: 0.4 }, [/Rung lọt vào ước lượng/], { ACC_LPF_HZ: [8, 12] }],
  ["Laser nhiễu 5 cm", { rfNoise: 0.05 }, [/Laser nhiễu/], { RF_W: [1.5, 2.5] }],
  ["Mọi thứ đúng", {}, [/Optical flow khớp/, /Trễ GPS khớp/, /La bàn ít bị motor/, /Laser sạch/], {}],
];
const MINE = ["ACC_LPF_HZ", "RF_W", "FLOW_VEL_W", "FLOW_DELAY_MS", "FLOW_MXX", "FLOW_MYY", "GPS_DELAY_MS"];
let fail = 0;
for (const [name, opt, res, want] of cases) {
  const r = analyze({ hz, odr: 3200, params: P, n, cols: gen(opt) });
  const hits = res.map(re => r.findings.find(f => re.test(f.title)));
  const fx = Object.fromEntries(r.fixes.map(f => [f.p, f.to]));
  const badFix = MINE.filter(p => !(p in want) && p in fx && !(p === "FLOW_MYY" && "FLOW_MXX" in want));
  const missFix = Object.entries(want).filter(([p, [lo, hi]]) => !(fx[p] >= lo && fx[p] <= hi));
  const ok = hits.every(Boolean) && !badFix.length && !missFix.length; if (!ok) fail++;
  console.log(`${ok ? "ĐÚNG" : "SAI "}  ${name.padEnd(36)} → ${hits.map((h, i) => h ? h.title : `(thiếu ${res[i]})`).join(" | ")}` +
              `${Object.keys(want).length ? " | " + Object.keys(want).map(p => `${p} → ${fx[p]}`).join(", ") : ""}${badFix.length ? " | THỪA " + badFix.map(p => `${p}→${fx[p]}`).join(",") : ""}`);
  if (!ok || process.env.DBG) console.log("      ", JSON.stringify(r.metrics.sensors), "\n      ", r.findings.filter(f => /flow|GPS|la bàn|Laser|Rung|Từ trường/i.test(f.title)).map(f => f.title).join(" | "));
}
console.log(fail ? `\n${fail} trường hợp SAI` : "\nTất cả trường hợp đúng");
process.exit(fail ? 1 : 0);
