// Kiểm tra "thiết kế PID từ log": mô phỏng bay vòng kín (phi công gạt cần, gió, rung cánh, lọc gyro như FC),
// ghi log 1,6 kHz, nhận dạng mô hình bằng web/bb_analyze.js rồi so với mô hình thật và với thiết kế từ mô hình thật.
//   node test/bb_model_check.js
const { atIdentify, atDesign } = require("../web/bb_analyze.js");
let seed = 9; const rnd = () => { seed = (seed * 1103515245 + 12345) >>> 0; return (seed >>> 8) / 16777216 - 0.5; };
const randn = () => { let s = 0; for (let i = 0; i < 6; i++) s += rnd(); return s * 1.41; };
const crafts = [
  { name: '5" nhẹ, motor nhanh', A: 60000, tau: 0.014, dEsc: 0.0008, c: 1, vib: 20, turb: 200, gains: [42, 70, 28] },
  { name: '5" chuẩn', A: 30000, tau: 0.020, dEsc: 0.0008, c: 2, vib: 20, turb: 200, gains: [42, 70, 28] },
  { name: '7" nặng, motor chậm', A: 14000, tau: 0.035, dEsc: 0.0010, c: 2, vib: 15, turb: 300, gains: [42, 70, 28] },
  { name: "như máy 19/10: ESC PWM chậm, PID yếu", A: 20000, tau: 0.028, dEsc: 0.012, c: 2, vib: 60, turb: 300, gains: [5, 55, 8] },
  { name: "như trên, PID mặc định", A: 20000, tau: 0.028, dEsc: 0.012, c: 2, vib: 60, turb: 300, gains: [25, 41, 20] },
];
const fs = 3200, dt = 1 / fs, T = 30, log = 2;
function fly(k) {
  const [Pg, Ig, Dg] = k.gains, kp = Pg / 20000, ki = Ig / 20000, kd = Dg / 1500000;
  const n = Math.round(T * fs), pipe = new Array(Math.round(k.dEsc * fs) + 1).fill(0);
  const U = [], Wg = []; let w = 0, m = 0, turbS = 0, I = 0, prev = 0, g1 = 0, g2 = 0, d1 = 0, d2 = 0, sp = 0, spT = 0, nextT = 0;
  const a120 = 1 - Math.exp(-2 * Math.PI * 120 * 1.5538 * dt), a50 = 1 - Math.exp(-2 * Math.PI * 50 * 1.5538 * dt);
  for (let i = 0; i < n; i++) {
    const t = i * dt;
    if (t >= nextT) { spT = Math.abs(spT) > 1 ? 0 : (rnd() > 0 ? 1 : -1) * (150 + 250 * Math.abs(rnd())); nextT = t + 0.25 + 0.6 * Math.abs(rnd()); }
    sp += (spT - sp) * (1 - Math.exp(-2 * Math.PI * 40 * dt));
    const gRaw = w + 1.5 * randn() + k.vib * Math.sin(2 * Math.PI * 72 * t);
    g1 += a120 * (gRaw - g1); g2 += a120 * (g1 - g2);                // PT2 120 Hz như FC
    const e = sp - g2; I = Math.max(-0.3, Math.min(0.3, I + ki * e * dt));
    const dr = (g2 - prev) / dt; prev = g2; d1 += a50 * (dr - d1); d2 += a50 * (d1 - d2);
    const u = Math.max(-0.6, Math.min(0.6, kp * e + I - kd * d2));
    pipe.push(u); const ud = pipe.shift();
    m += (ud - m) * dt / (k.tau + dt);
    turbS += (-turbS * 8 + k.turb * randn() / Math.sqrt(dt)) * dt;
    w += (k.A * m - k.c * w + turbS) * dt;
    if (i % log === 0) { U.push(u); Wg.push(g2); }
  }
  return { u: Float64Array.from(U), w: Float64Array.from(Wg) };
}
const di0 = p => ({ p, yaw: false, dType: 1, dHz: 50, d2Hz: 150, tpa: 1, msMax: 1.65, mtMax: 1.10, iRatio: 1.65, dminRatio: 1, ffGain: 0.6, dMax: 60, pMax: 200, extraDelay: 0.5 / 3200 + 0.0002 });
let fail = 0;
console.log("Máy                                   | thật A / τ / trễ        | đo được (r²)                    | P/I/D thiết kế: mô hình thật → từ log");
for (const k of crafts) {
  const L = fly(k), pl = atIdentify([{ u: L.u, w: L.w }], fs / log, 20, 40);
  const dTrue = k.dEsc + 0.0021;                                      // + trễ lọc PT2 120 Hz ở tần số thấp
  const gT = atDesign(di0({ A: k.A, tau: k.tau, d: dTrue, c: k.c, ok: true })), gL = pl.ok ? atDesign(di0(pl)) : null;
  const okA = pl.ok && Math.abs(pl.A / k.A - 1) < 0.25, okP = gL && Math.abs(gL.P / gT.P - 1) < 0.25;
  if (!okA || !okP) fail++;
  console.log(`${k.name.padEnd(38)}| ${String(k.A).padStart(5)} / ${(k.tau * 1000).toFixed(0).padStart(2)} ms / ${(dTrue * 1000).toFixed(1).padStart(4)} ms | ${pl.A ? `${Math.round(pl.A)} / ${(pl.tau * 1000).toFixed(0)} ms / ${(pl.d * 1000).toFixed(1)} ms (${pl.r2.toFixed(2)})` : pl.why}`.padEnd(100) +
    `| ${gT.P.toFixed(0)}/${gT.I.toFixed(0)}/${gT.D.toFixed(0)} → ${gL ? `${gL.P.toFixed(0)}/${gL.I.toFixed(0)}/${gL.D.toFixed(0)}` : "—"} ${okA && okP ? "ĐÚNG" : "SAI"}`);
}
console.log(fail ? `\n${fail} máy SAI (A lệch > 25 % hoặc P thiết kế lệch > 25 %)` : "\nMọi máy: A trong ±25 %, P thiết kế từ log trong ±25 % so với thiết kế từ mô hình thật");
process.exit(fail ? 1 : 0);
