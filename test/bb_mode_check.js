// Kiểm tra chẩn đoán theo chế độ bay (web/bb_analyze.js → modeDiag) bằng log tổng hợp có lỗi cài sẵn.
//   node test/bb_mode_check.js
const { analyze } = require("../web/bb_analyze.js");
const hz = 1600, T = 60, n = hz * T;
let seed = 3; const rnd = () => { seed = (seed * 1103515245 + 12345) >>> 0; return (seed >>> 8) / 16777216 - 0.5; };
const P = { ANG_P: 6, ANG_I_MAX: 20, ANG_FF: 1, ANG_RATE_MAX: 300, ALT_P: 1.2, VEL_P: 0.12, VEL_I: 0.06, ALT_EST_W: 0.5, ALT_DESC_MAX: 1.2,
            NAV_POS_P: 1, NAV_VEL_P: 3, NAV_OUT_HZ: 3, NAV_VEL_I: 1, NAV_MAX_BANK: 25, ANG_MAX: 35, NAV_MAX_HACC: 3, MOT_IDLE: 0.05, MOT_MAX: 1, RATE_RLL_P: 42 };
function base(mode, flagsExtra = 0) {
  const c = {}, F = (k) => (c[k] = new Float32Array(n));
  ["throttle", "vbat", "loopUs", "roll", "pitch", "yaw", "alt", "altCtrl", "altTarget", "vz", "vzSp", "baroAlt", "posN", "posE", "velN", "velE",
   "tgtN", "tgtE", "velSpN", "velSpE", "navF", "gpsSats", "gpsHacc", "yawSp", "rfAgl", "angTgt[0]", "angTgt[1]", "angI[0]", "angI[1]", "flags"].forEach(F);
  for (let a = 0; a < 3; a++) ["gyro", "gyroRaw", "setpoint", "P", "I", "D", "F", "acc"].forEach(k => F(`${k}[${a}]`));
  for (let m = 0; m < 4; m++) F(`motor[${m}]`);
  for (let i = 0; i < n; i++) {
    c.flags[i] = mode | 8 | 128 | flagsExtra; c.throttle[i] = 0.4; c.vbat[i] = 12.3; c.loopUs[i] = 120; c["acc[2]"][i] = 1 + 0.2 * rnd();
    for (let m = 0; m < 4; m++) c[`motor[${m}]`][i] = 0.4 + 0.01 * rnd();
    for (let a = 0; a < 3; a++) { c[`gyro[${a}]`][i] = 2 * rnd(); c[`gyroRaw[${a}]`][i] = 4 * rnd(); }
    c.gpsSats[i] = 14; c.gpsHacc[i] = 0.8; c.yawSp[i] = -1; c.rfAgl[i] = -1;
  }
  return c;
}
const lag1 = (x, tau) => { const y = new Float32Array(x.length), k = 1 - Math.exp(-1 / (hz * tau)); let v = 0; for (let i = 0; i < x.length; i++) { v += k * (x[i] - v); y[i] = v; } return y; };
const stepTgt = () => { const t = new Float32Array(n); for (let i = 0; i < n; i++) t[i] = (Math.floor(i / (2 * hz)) % 3 - 1) * 15; return lag1(t, 0.05); };
const cases = [
  ["Vòng góc lắc 5 Hz", /Vòng góc lắc 5/, "ANG_P", () => { const c = base(1); for (let i = 0; i < n; i++) c.roll[i] = 2.5 * Math.sin(2 * Math.PI * 5 * i / hz) + 0.3 * rnd(); return c; }],
  ["Vòng góc bám chậm (trễ 250 ms)", /bám chậm/, "ANG_P", () => { const c = base(1), t = stepTgt(), a = lag1(t, 0.25); c["angTgt[0]"] = t; c.roll = a; return c; }],
  ["Vận tốc đứng bám chậm (τ 0,9 s)", /Vận tốc đứng bám chậm/, "VEL_P", () => { const c = base(2, 32); const sp = new Float32Array(n); for (let i = 0; i < n; i++) sp[i] = ((i / hz) % 8 < 2) ? 1 : 0; const v = lag1(sp, 0.9); c.vzSp = sp; c.vz = v; for (let i = 0; i < n; i++) { c.altTarget[i] = c.altCtrl[i] = c.alt[i] = c.baroAlt[i] = 3; } return c; }],
  ["Vận tốc ngang bám chậm (τ 1,5 s)", /Vận tốc ngang bám chậm/, "NAV_VEL_P", () => { const c = base(5, 32 | 64); const sp = new Float32Array(n); for (let i = 0; i < n; i++) { c.navF[i] = 32 | 128; sp[i] = ((i / hz) % 10 < 5) ? 4 : 0; } c.velSpN = sp; c.velN = lag1(sp, 1.5); return c; }],
  ["Vòng góc tốt (trễ 30 ms)", /Vòng góc tốt/, null, () => { const c = base(1), t = stepTgt(), a = lag1(t, 0.03); c["angTgt[0]"] = t; for (let i = 0; i < n; i++) c.roll[i] = a[i] + 0.2 * rnd(); return c; }],
  ["Lệch trọng tâm (I vòng góc 16/20)", /I vòng góc gần chạm/, "ANG_I_MAX", () => { const c = base(1); c["angI[0]"].fill(16); return c; }],
  ["AltHold nhấp nhô chậm 0,4 Hz", /nhấp nhô 0\.(39|4)/, "ALT_P", () => { const c = base(2, 32); for (let i = 0; i < n; i++) { c.altTarget[i] = 3; c.altCtrl[i] = c.alt[i] = c.baroAlt[i] = 3 + 0.5 * Math.sin(2 * Math.PI * 0.4 * i / hz); } return c; }],
  ["AltHold nhấp nhô nhanh 1,2 Hz", /nhấp nhô 1\.(1[5-9]|2)/, "VEL_P", () => { const c = base(2, 32); for (let i = 0; i < n; i++) { c.altTarget[i] = 3; c.altCtrl[i] = c.alt[i] = c.baroAlt[i] = 3 + 0.35 * Math.sin(2 * Math.PI * 1.2 * i / hz); } return c; }],
  ["Baro nhiễu do gió cánh", /Baro nhiễu/, "ALT_EST_W", () => { const c = base(2, 32); let b = 0; for (let i = 0; i < n; i++) { c.altTarget[i] = 3; c.altCtrl[i] = c.alt[i] = 3 + 0.03 * rnd(); if (i % 64 === 0) b = 1.2 * rnd(); c.baroAlt[i] = 3 + b; } return c; }],
  ["AltHold cắt ga về idle khi hạ", /cắt ga về idle/, "ALT_DESC_MAX", () => { const c = base(2, 32); for (let i = 0; i < n; i++) { c.altTarget[i] = c.altCtrl[i] = c.alt[i] = c.baroAlt[i] = 3; c.throttle[i] = (i / hz) % 10 < 2 ? 0.05 : 0.4; } return c; }],
  ["Giữ vị trí xoáy vòng (la bàn lệch)", /xoáy vòng/, null, () => { const c = base(4, 32 | 64); for (let i = 0; i < n; i++) { const t = i / hz, w = 2 * Math.PI / 8; c.navF[i] = 32; c.posN[i] = 2 * Math.cos(w * t); c.posE[i] = 2 * Math.sin(w * t); } return c; }],
  ["Giữ vị trí bị gió đẩy lệch 1,5 m", /gió đẩy lệch/, "NAV_VEL_I", () => { const c = base(4, 32 | 64); for (let i = 0; i < n; i++) { c.navF[i] = 32; c.posN[i] = 1.5 + 0.1 * rnd(); c.posE[i] = 0.1 * rnd(); } return c; }],
  ["Giữ vị trí dao động 0,6 Hz", /Giữ vị trí dao động 0\.(59|6)/, "NAV_VEL_P", () => { const c = base(4, 32 | 64); for (let i = 0; i < n; i++) { c.navF[i] = 32; c.posN[i] = 1.2 * Math.sin(2 * Math.PI * 0.6 * i / hz); } return c; }],
  ["Giữ vị trí tốt", /Giữ vị trí tốt/, null, () => { const c = base(4, 32 | 64); let a = 0, b = 0; for (let i = 0; i < n; i++) { c.navF[i] = 32; a += 0.002 * rnd() - a * 0.0005; b += 0.002 * rnd() - b * 0.0005; c.posN[i] = a; c.posE[i] = b; } return c; }],
  ["Giữ vị trí làm góc giật 8 Hz", /góc nghiêng giật/, "NAV_OUT_HZ", () => { const c = base(4, 32 | 64); for (let i = 0; i < n; i++) { c.navF[i] = 32; c["angTgt[0]"][i] = 1.2 * Math.sin(2 * Math.PI * 8 * i / hz) + 0.2 * rnd(); c["angTgt[1]"][i] = 0.3 * rnd(); } return c; }],
  ["GPS yếu (6 vệ tinh)", /GPS yếu/, null, () => { const c = base(4, 32 | 64); for (let i = 0; i < n; i++) { c.navF[i] = 32; c.gpsSats[i] = 6; c.gpsHacc[i] = 3.5; } return c; }],
  ["Chạm góc nghiêng tối đa khi điều hướng", /góc nghiêng tối đa/, "NAV_MAX_BANK", () => { const c = base(4, 32 | 64); for (let i = 0; i < n; i++) { c.navF[i] = 32; c["angTgt[1]"][i] = (i / hz) % 4 < 1 ? -24.5 : -5; c.pitch[i] = c["angTgt[1]"][i]; } return c; }],
];
let fail = 0;
// Vòng kín 1 trục: phân biệt rung cơ khí (đỉnh 72 Hz đi vào gyro) và PID tự dao động thật (D quá cao)
function loopSim(kpP, kdP, vib) {
  const dt = 1 / hz, A = 30000, tau = 0.004, delayN = 6, c = base(1); let w = 0, m = 0, I = 0, dPrev = 0, dF = 0; const q = [];
  const kp = kpP / 20000, kd = kdP / 1500000, ki = 60 / 20000;
  for (let i = 0; i < n; i++) {
    const t = i / hz, sp = (Math.floor(t * 1.7) % 2 ? 1 : -1) * 120 * (Math.floor(t / 5) % 2);
    const g = w + vib * Math.sin(2 * Math.PI * 72 * t) + 0.2 * rnd(), e = sp - g;
    I = Math.max(-0.3, Math.min(0.3, I + ki * e * dt));
    const dr = (g - dPrev) / dt; dPrev = g; dF += (dr - dF) * (1 - Math.exp(-2 * Math.PI * 90 * dt));
    const pT = kp * e, dT = -kd * dF, u = Math.max(-0.5, Math.min(0.5, pT + I + dT));
    q.push(u); const ud = q.length > delayN ? q.shift() : 0;
    m += (ud - m) * dt / tau; w += A * m * dt - 2 * w * dt + 3 * rnd();
    c["setpoint[0]"][i] = sp; c["gyro[0]"][i] = g; c["gyroRaw[0]"][i] = g; c["P[0]"][i] = pT; c["I[0]"][i] = I; c["D[0]"][i] = dT;
  }
  return analyze({ hz, odr: 3200, params: { ...P, RATE_RLL_P: kpP, RATE_RLL_I: 60, RATE_RLL_D: kdP }, n, cols: c });
}
for (const [name, kp, kd, vib, re, mustNotFix] of [
  ["Rung cơ khí 72 Hz, PID bình thường", 40, 25, 25, /rung cơ khí 72/, "RATE_RLL_P"],
  ["PID tự dao động thật (D quá cao)", 40, 100, 0, /tự dao động/, null]]) {
  const r = loopSim(kp, kd, vib), hit = r.findings.find(f => re.test(f.title)), bad = mustNotFix && r.fixes.find(f => f.p === mustNotFix && f.to < f.from && /72/.test(f.why));
  const ok = !!hit && !bad; if (!ok) fail++;
  console.log(`${ok ? "ĐÚNG" : "SAI "}  ${name.padEnd(42)} → ${hit ? hit.title : "(không thấy)"} ${JSON.stringify(r.metrics.loopPeak0 || null)}${bad ? " | ĐỀ XUẤT GIẢM P SAI" : ""}`);
  if (!ok || process.env.DBG) console.log("      " + r.findings.filter(f => f.sev > 0).map(f => f.title).join(" | ") + " || " + r.fixes.map(f => `${f.p} ${f.from}->${f.to} (${f.why})`).join("; "));
}
// Đáp ứng bước chậm ở ga thấp + ESC PWM: phải chỉ ra MOT_THST_EXPO và cảnh báo PWM
{
  const c = base(1); let w = [0, 0], m = [0, 0];
  for (let i = 0; i < n; i++) {
    const t = i / hz, thr = (Math.floor(t / 3) % 2) ? 0.62 : 0.3; c.throttle[i] = thr;
    for (let a = 0; a < 2; a++) { const sp = (Math.floor(t * 2.3 + a) % 2 ? 1 : -1) * 200; c[`setpoint[${a}]`][i] = sp; const tau = thr < 0.4 ? 0.045 : 0.02; m[a] += (sp - m[a]) / (hz * tau); w[a] += (m[a] - w[a]) / (hz * 0.004); c[`gyro[${a}]`][i] = w[a] + rnd(); }
  }
  const r = analyze({ hz, odr: 3200, params: { ...P, ESC_PROTO: 0, MOT_THST_EXPO: 0, THR_LIN_PID: 1, GYRO_LPF_HZ: 120, DYN_NOTCH_CNT: 3 }, n, cols: c });
  const a = r.findings.find(f => /chậm ở ga thấp/.test(f.title)), b = r.findings.find(f => /PWM 400/.test(f.title)), fx = r.fixes.find(f => f.p === "MOT_THST_EXPO");
  const ok = a && b && fx; if (!ok) fail++;
  console.log(`${ok ? "ĐÚNG" : "SAI "}  ${"Chậm ở ga thấp + ESC PWM".padEnd(42)} → ${a ? a.title : "(không thấy)"} | ${b ? b.title : "-"}${fx ? ` | MOT_THST_EXPO → ${fx.to}` : ""} | trễ: ${JSON.stringify(r.metrics.latency)}`);
}
for (const [name, re, fixP, gen] of cases) {
  const r = analyze({ hz, odr: 3200, params: P, n, cols: gen() });
  const hit = r.findings.find(f => re.test(f.title)), fx = fixP ? r.fixes.find(f => f.p === fixP) : null;
  const ok = !!hit && (!fixP || !!fx);
  if (!ok) fail++;
  console.log(`${ok ? "ĐÚNG" : "SAI "}  ${name.padEnd(42)} → ${hit ? hit.title : "(không thấy)"}${fx ? ` | ${fx.p} ${fx.from} → ${fx.to}` : ""} (${r.ms} ms)`);
  if (!ok) console.log("      " + r.findings.filter(f => ["angle", "alt", "pos"].includes(f.area)).map(f => f.title).join(" / "));
}
console.log(fail ? `\n${fail} trường hợp SAI` : "\nTất cả trường hợp đúng");
process.exit(fail ? 1 : 0);
