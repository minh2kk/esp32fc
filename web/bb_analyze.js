// Phân tích blackbox tự động — chạy trong Web Worker (không chặn giao diện; FC không phải làm gì thêm).
// Nhúng vào trang lúc build (tools/embed_web.py thay /*__BB_ANALYZE__*/). Kiểm tra bằng Node: test/bb_analyze_check.js
//
// Đầu vào: { hz, odr, params, n, cols: { tên: Float32Array (đã chia thang) } }
// Đầu ra: { airS, areas: {...}, findings: [{sev, area, title, text}], fixes: [{p, from, to, why}], metrics, ms }
"use strict";

// ---------------- FFT radix-2 có bảng tính sẵn (twiddle, đảo bit, cửa sổ Hann) ----------------
const PLANS = new Map();
function plan(n) {
  let p = PLANS.get(n); if (p) return p;
  const bits = Math.log2(n) | 0, rev = new Uint32Array(n), cs = new Float64Array(n >> 1), sn = new Float64Array(n >> 1), win = new Float64Array(n);
  for (let i = 0; i < n; i++) { let r = 0, x = i; for (let b = 0; b < bits; b++) { r = (r << 1) | (x & 1); x >>= 1; } rev[i] = r; }
  for (let i = 0; i < n >> 1; i++) { cs[i] = Math.cos(2 * Math.PI * i / n); sn[i] = -Math.sin(2 * Math.PI * i / n); }
  for (let i = 0; i < n; i++) win[i] = 0.5 - 0.5 * Math.cos(2 * Math.PI * i / (n - 1));
  p = { rev, cs, sn, win, re: new Float64Array(n), im: new Float64Array(n), re2: new Float64Array(n), im2: new Float64Array(n) };
  PLANS.set(n, p); return p;
}
function fft(re, im, inv) {
  const n = re.length, { rev, cs, sn } = plan(n);
  for (let i = 0; i < n; i++) { const j = rev[i]; if (i < j) { let t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; } }
  for (let len = 2; len <= n; len <<= 1) {
    const h = len >> 1, st = n / len;
    for (let i = 0; i < n; i += len)
      for (let j = 0, k = 0; j < h; j++, k += st) {
        const wr = cs[k], wi = inv ? -sn[k] : sn[k], u = i + j, v = u + h;
        const tr = re[v] * wr - im[v] * wi, ti = re[v] * wi + im[v] * wr;
        re[v] = re[u] - tr; im[v] = im[u] - ti; re[u] += tr; im[u] += ti;
      }
  }
  if (inv) { const k = 1 / n; for (let i = 0; i < n; i++) { re[i] *= k; im[i] *= k; } }
}

// ---------------- tiện ích ----------------
const clamp = (v, a, b) => v < a ? a : v > b ? b : v;
const r10 = v => Math.round(v / 10) * 10;
function median(a) { const b = Float64Array.from(a).sort(); return b.length ? b[b.length >> 1] : 0; }
// Các đoạn đang bay [a, b): ARM + đã cất cánh + chưa chạm đất; bỏ 1 s đầu sau khi cất cánh và 0,5 s cuối
function airRuns(c, hz, i0, i1) {
  const fl = c.flags, runs = []; if (!fl) return [[i0, i1]];
  let s = -1;
  for (let i = i0; i <= i1; i++) {
    const f = i < i1 ? fl[i] : 0, air = (f & 8) && (f & 128) && !(f & 2048);
    if (air && s < 0) s = i;
    if (!air && s >= 0) { const a = s + Math.round(hz), b = i - Math.round(hz / 2); if (b - a > hz) runs.push([a, b]); s = -1; }
  }
  return runs;
}
function eachWin(runs, N, step, fn) { let k = 0; for (const [a, b] of runs) for (let s = a; s + N <= b; s += step) { fn(s); k++; } return k; }
function lp1(x, fc, hz) { const y = new Float32Array(x.length), k = 1 - Math.exp(-2 * Math.PI * fc / hz); let v = x[0] || 0; for (let i = 0; i < x.length; i++) { v += k * (x[i] - v); y[i] = v; } return y; }

// Welch PSD (dB) trên các cửa sổ đang bay; sel(s) = true để chọn cửa sổ (vd theo mức ga)
function psd(col, runs, N, sel) {
  const p = plan(N), out = new Float64Array(N >> 1); let segs = 0;
  eachWin(runs, N, N >> 1, s => {
    if (sel && !sel(s)) return;
    let m = 0; for (let i = 0; i < N; i++) m += col[s + i]; m /= N;
    for (let i = 0; i < N; i++) { p.re[i] = (col[s + i] - m) * p.win[i]; p.im[i] = 0; }
    fft(p.re, p.im, false);
    for (let k = 0; k < N >> 1; k++) out[k] += p.re[k] * p.re[k] + p.im[k] * p.im[k];
    segs++;
  });
  if (!segs) return null;
  for (let k = 0; k < N >> 1; k++) out[k] = 10 * Math.log10(out[k] / segs / N + 1e-12);
  return out;
}
// Đỉnh nổi trên nền >= minDb trong [f0, f1], cách nhau >= sepHz; trả về tối đa 3 đỉnh cao nhất
function peaks(db, binHz, f0, f1, minDb, sepHz) {
  const k0 = Math.max(2, Math.ceil(f0 / binHz)), k1 = Math.min(db.length - 2, Math.floor(f1 / binHz));
  const floor = median(db.subarray(k0, k1)), cand = [];
  for (let k = k0; k <= k1; k++) if (db[k] >= db[k - 1] && db[k] >= db[k + 1] && db[k] - floor >= minDb) cand.push({ f: k * binHz, k, db: db[k], rel: db[k] - floor });
  cand.sort((a, b) => b.db - a.db);
  const out = []; for (const c of cand) { if (out.every(o => Math.abs(o.f - c.f) >= sepHz)) out.push(c); if (out.length >= 3) break; }
  return { floor, list: out };
}

// Đáp ứng bước bằng giải chập Wiener (giống PIDtoolbox) trên các cửa sổ có gạt cần
function stepResp(sp, gy, runs, hz) {
  const N = 1 << Math.ceil(Math.log2(Math.max(64, hz))), p = plan(N), outN = Math.round(hz * 0.5), sum = new Float64Array(outN);
  let segs = 0;
  eachWin(runs, N, N >> 2, st => {
    let mx = 0; for (let i = 0; i < N; i++) { const v = Math.abs(sp[st + i]); if (v > mx) mx = v; }
    if (mx < 20) return;                                       // gạt cần < 20 °/s: không đủ kích thích
    for (let i = 0; i < N; i++) { p.re[i] = sp[st + i] * p.win[i]; p.im[i] = 0; p.re2[i] = gy[st + i] * p.win[i]; p.im2[i] = 0; }
    fft(p.re, p.im, false); fft(p.re2, p.im2, false);
    let pw = 0; for (let k = 0; k < N; k++) pw += p.re[k] * p.re[k] + p.im[k] * p.im[k];
    const reg = pw / N * 1e-4;
    for (let k = 0; k < N; k++) {
      const d = p.re[k] * p.re[k] + p.im[k] * p.im[k] + reg;
      const r = (p.re2[k] * p.re[k] + p.im2[k] * p.im[k]) / d, im = (p.im2[k] * p.re[k] - p.re2[k] * p.im[k]) / d;
      p.re2[k] = r; p.im2[k] = im;
    }
    fft(p.re2, p.im2, true);
    let c = 0; for (let i = 0; i < outN; i++) { c += p.re2[i]; sum[i] += c; }
    segs++;
  });
  if (segs < 3) return { segs };
  for (let i = 0; i < outN; i++) sum[i] /= segs;
  let peak = 0, kPeak = 0, t50 = null;
  for (let i = 0; i < outN; i++) { if (sum[i] > peak) { peak = sum[i]; kPeak = i; } if (t50 == null && sum[i] >= 0.5) t50 = i / hz; }
  const a = Math.round(0.2 * hz), b = Math.min(outN, Math.round(0.4 * hz)); let ss = 0; for (let i = a; i < b; i++) ss += sum[i]; ss /= Math.max(1, b - a);
  // dao động sau đỉnh: số lần cắt qua mức ổn định với biên độ > 4 % trong 250 ms
  let ring = 0, last = 0;
  for (let i = kPeak; i < Math.min(outN, kPeak + Math.round(0.25 * hz)); i++) {
    const e = sum[i] - ss, sgn = e > 0.04 ? 1 : e < -0.04 ? -1 : 0;
    if (sgn && sgn !== last) { if (last) ring++; last = sgn; }
  }
  return { segs, y: Array.from(sum, v => Math.round(v * 1000) / 1000), peak, tPeak: kPeak / hz, t50, steady: ss, ring };
}



// ---------------- ngân sách trễ: bộ lọc gyro + ESC (tính từ tham số) ----------------
// Trễ nhóm ở 10–14 Hz (dải bám lệnh) của chuỗi lọc gyro mà PID nhìn thấy: notch tĩnh, notch động, notch theo ga, lọc
// thông thấp. Mô hình liên tục, đủ chính xác khi tần số cắt << tần số vòng lặp.
// Tần số cắt lọc động theo ga (GYRO_LPF_DYN / DTERM_LPF_DYN, firmware từ 01/11/2026) ở ga treo: như firmware,
// k = t + 0,5·t·(1−t) với t = ga đã chuẩn hóa giữa idle và max
function dynLpfHz(P, base, max) {
  if (!(max > base)) return base;
  const idle = P.MOT_IDLE ?? 0.05, top = P.MOT_MAX ?? 1, t = Math.min(1, Math.max(0, ((P.ALT_HOVER ?? 0.4) - idle) / Math.max(0.05, top - idle)));
  return Math.round(base + (max - base) * (t + 0.5 * t * (1 - t)));
}
function filterDelayMs(P, notchHz) {
  const tf = w => {                               // trả về pha (rad) tại ω
    let ph = 0;
    const pt1 = fc => { ph -= Math.atan(w / (2 * Math.PI * fc)); };
    const bq = (w0, Q, notch) => { const re = w0 * w0 - w * w, im = w0 / Q * w; ph -= Math.atan2(im, re); };   // tử số (LPF: ω0², notch: ω0² − ω² > 0 khi ω < ω0) không đổi pha
    const t = P.GYRO_LPF_TYPE ?? 1, f = dynLpfHz(P, P.GYRO_LPF_HZ ?? 120, P.GYRO_LPF_DYN ?? 0);
    const hw = Math.round(P.GYRO_HW_LPF ?? 0);                 // lọc trong chip ICM45686 (firmware từ 26/10/2026)
    if (hw > 0) pt1(((P.IMU_ODR ?? 1) > 0.5 ? 3200 : 1600) / (2 << hw));
    if (t === 0) pt1(f); else if (t === 1) { pt1(f * 1.5538); pt1(f * 1.5538); } else bq(2 * Math.PI * f, 0.7071, false);
    const nc = P.GYRO_NOTCH_HZ ?? 0, cut = P.GYRO_NOTCH_CUT ?? 0;
    if (nc > 0 && cut > 0 && cut < nc) bq(2 * Math.PI * nc, nc * cut / (nc * nc - cut * cut), true);
    const cnt = Math.round(P.DYN_NOTCH_CNT ?? 0), q = P.DYN_NOTCH_Q ?? 3;
    for (let i = 0; i < cnt; i++) bq(2 * Math.PI * (notchHz[i] || notchHz[0] || P.DYN_NOTCH_MIN || 100), q, true);
    if ((P.THR_NOTCH ?? 0) > 0.5 && cnt > 0) bq(2 * Math.PI * (notchHz[0] || 150), P.THR_NOTCH_Q ?? 4, true);
    return ph;
  };
  const w1 = 2 * Math.PI * 10, w2 = 2 * Math.PI * 14;
  return -(tf(w2) - tf(w1)) / (w2 - w1) * 1000;
}
const ESC_MS = [2.5, 0.3, 0.1, 0.05, 1.5];        // PWM 400 Hz, OneShot125, DShot300, DShot600, PWM đồng bộ (ước lượng)
const ESC_N = ["PWM 400 Hz", "OneShot125", "DShot300", "DShot600", "PWM đồng bộ"];

// ---------------- chẩn đoán theo chế độ bay ----------------
// Đoạn con [a, b) của runs mà ok(i) đúng liên tục >= minLen mẫu
function subRuns(runs, ok, minLen) {
  const out = [];
  for (const [a, b] of runs) { let s = -1; for (let i = a; i <= b; i++) { const g = i < b && ok(i); if (g && s < 0) s = i; if (!g && s >= 0) { if (i - s >= minLen) out.push([s, i]); s = -1; } } }
  return out;
}
// Giảm mẫu bằng trung bình khối D (lọc chống chồng phổ đơn giản) — tín hiệu chậm (độ cao, vị trí, góc)
function dec(col, a, b, D) { const n = ((b - a) / D) | 0, o = new Float32Array(n); for (let k = 0; k < n; k++) { let s = 0; const i0 = a + k * D; for (let i = i0; i < i0 + D; i++) s += col[i]; o[k] = s / D; } return o; }
function decF(fn, a, b, D) { const n = ((b - a) / D) | 0, o = new Float32Array(n); for (let k = 0; k < n; k++) { let s = 0; const i0 = a + k * D; for (let i = i0; i < i0 + D; i++) s += fn(i); o[k] = s / D; } return o; }
// Welch PSD (dB) trên danh sách mảng đã giảm mẫu
function psdArr(arrs, N) {
  const p = plan(N), out = new Float64Array(N >> 1); let segs = 0;
  for (const x of arrs) for (let s = 0; s + N <= x.length; s += N >> 1) {
    let m = 0; for (let i = 0; i < N; i++) m += x[s + i]; m /= N;
    for (let i = 0; i < N; i++) { p.re[i] = (x[s + i] - m) * p.win[i]; p.im[i] = 0; }
    fft(p.re, p.im, false);
    for (let k = 0; k < N >> 1; k++) out[k] += p.re[k] * p.re[k] + p.im[k] * p.im[k];
    segs++;
  }
  if (!segs) return null;
  for (let k = 0; k < N >> 1; k++) out[k] = 10 * Math.log10(out[k] / segs / N + 1e-12);
  return out;
}
// Hằng số thời gian bám lệnh: coi y bám x như bậc 1, y' = (x − y)/τ; τ theo bình phương tối thiểu trên các đoạn
// mục tiêu đang thay đổi. Trả về {tau (s), fit (0..1 độ khớp)} hoặc null.
function tauFit(pairs, fs) {
  let se = 0, sd = 0, see = 0;
  for (const [x, y] of pairs) for (let i = 1; i + 1 < x.length; i++) {
    const dy = (y[i + 1] - y[i - 1]) * fs / 2, e = x[i] - y[i];
    se += e * dy; sd += dy * dy; see += e * e;
  }
  if (sd <= 0 || se <= 0 || see <= 0) return null;
  const tau = se / sd;
  return { tau, fit: se * se / (sd * see) };                     // fit = tương quan² giữa τ·y' và (x − y)
}
const sumLen = rs => rs.reduce((s, [a, b]) => s + b - a, 0);
const MODE_N = ["ACRO", "ANGLE", "ALTHOLD", "HORIZON", "POSHOLD", "RTH", "AUTO", "MISSION"];

function modeDiag(c, hz, runs, P, find, fix, metrics) {
  const fl = c.flags; if (!fl) return;
  const mode = i => fl[i] & 7;
  // Thời gian bay ở từng chế độ
  const tm = new Float64Array(8); let alt = 0, pos = 0;
  for (const [a, b] of runs) for (let i = a; i < b; i++) { tm[mode(i)]++; if (fl[i] & 32) alt++; if (fl[i] & 64) pos++; }
  metrics.modes = {}; MODE_N.forEach((n, k) => { if (tm[k]) metrics.modes[n] = +(tm[k] / hz).toFixed(1); });
  const has = n => c[n] != null, newLog = has("angTgt[0]");
  const list = MODE_N.map((n, k) => tm[k] > hz ? `${n} ${(tm[k] / hz).toFixed(0)} s` : "").filter(Boolean).join(" · ");
  if (list) find(0, "angle", "Chế độ đã bay", list + (newLog ? "" : ". Log ghi bằng firmware cũ: chưa có trường để chẩn đoán vòng góc / giữ vị trí — nạp firmware mới rồi bay lại."));
  const P_ = (k, d) => P[k] ?? d;

  // ---------- A. Vòng góc (ANGLE và mọi chế độ tự cân bằng, trừ ACRO / HORIZON) ----------
  if (newLog) {
    const D = Math.max(1, Math.round(hz / 100)), fs = hz / D;          // 100 Hz
    const angOk = i => { const m = mode(i); return m !== 0 && m !== 3; };
    const rs = subRuns(runs, angOk, Math.round(3 * hz));
    const angS = sumLen(rs) / hz;
    if (angS >= 5) {
      const AX = ["Roll", "Pitch"], att = [c.roll, c.pitch], tg = [c["angTgt[0]"], c["angTgt[1]"]], ai = [c["angI[0]"], c["angI[1]"]];
      const angP = P_("ANG_P", 6), rMax = P_("ANG_RATE_MAX", 300);
      let worstOsc = null, lagMax = 0, holdRms = 0;
      metrics.angle = { s: +angS.toFixed(0), ax: [] };
      for (let a = 0; a < 2; a++) {
        const ea = [], pairs = [];
        for (const [x, y] of rs) { ea.push(decF(i => tg[a][i] - att[a][i], x, y, D)); pairs.push([dec(tg[a], x, y, D), dec(att[a], x, y, D)]); }
        // 1) Lắc của vòng góc: đỉnh trên phổ sai lệch góc 1,5–15 Hz
        const N = 256, db = psdArr(ea, N); let osc = null;
        if (db) { const pk = peaks(db, fs / N, 1.5, Math.min(15, fs * 0.4), 12, 1); if (pk.list.length) osc = pk.list[0]; }
        // 2) Bám góc mục tiêu: độ trễ khi mục tiêu thay đổi (gạt cần / bộ giữ vị trí ra lệnh)
        const moving = pairs.filter(([t]) => { let mn = Infinity, mx = -Infinity; for (const v of t) { if (v < mn) mn = v; if (v > mx) mx = v; } return mx - mn > 6; });
        const tf = moving.length ? tauFit(moving, fs) : null;
        const lagMs = tf && tf.fit > 0.3 ? tf.tau * 1000 : null;
        // 3) Sai lệch khi giữ góc (mục tiêu gần như đứng yên)
        let s2 = 0, k2 = 0;
        for (const [x, y] of rs) for (let i = x + 1; i < y; i += 4) if (Math.abs(tg[a][i] - tg[a][i - 1]) * hz < 5) { const e = tg[a][i] - att[a][i]; s2 += e * e; k2++; }
        const rmsHold = k2 ? Math.sqrt(s2 / k2) : 0;
        // 4) I vòng góc: góc máy phải tự bù để đứng yên (lệch trọng tâm / hiệu chuẩn mặt phẳng sai)
        let iSum = 0, iN = 0; for (const [x, y] of rs) for (let i = x; i < y; i += 8) if (mode(i) === 1 && Math.abs(tg[a][i]) < 3) { iSum += ai[a][i]; iN++; }
        const iMean = iN ? iSum / iN : 0;
        metrics.angle.ax.push({ axis: AX[a], oscHz: osc ? +osc.f.toFixed(1) : null, oscDb: osc ? +osc.rel.toFixed(0) : null, lagMs: lagMs != null ? Math.round(lagMs) : null, holdRms: +rmsHold.toFixed(2), iMean: +iMean.toFixed(1) });
        if (osc && (!worstOsc || osc.rel > worstOsc.rel)) worstOsc = { ...osc, ax: AX[a] };
        if (lagMs != null) lagMax = Math.max(lagMax, lagMs);
        holdRms = Math.max(holdRms, rmsHold);
        const trimDeg = iMean / Math.max(angP, 0.5);
        if (Math.abs(iMean) > 0.7 * P_("ANG_I_MAX", 20)) {
          find(1, "angle", `${AX[a]}: I vòng góc gần chạm giới hạn`, `Máy phải bù liên tục ~${Math.abs(trimDeg).toFixed(1)}° để đứng yên ở ANGLE (I ${iMean.toFixed(0)} / ANG_I_MAX ${P_("ANG_I_MAX", 20)}): lệch trọng tâm hoặc chưa hiệu chuẩn mặt phẳng accel. Hiệu chuẩn lại (Thiết lập → Cảm biến), dời pin; tạm thời nới ANG_I_MAX.`);
          fix("ANG_I_MAX", Math.min(100, Math.round(P_("ANG_I_MAX", 20) * 1.5)), `${AX[a]} I vòng góc gần giới hạn`);
        } else if (Math.abs(trimDeg) > 2) find(0, "angle", `${AX[a]}: máy tự bù ${trimDeg.toFixed(1)}° khi treo`, "I vòng góc đang giữ máy thẳng — thường do trọng tâm lệch hoặc mặt phẳng accel chưa chuẩn. Hiệu chuẩn mặt phẳng trên bàn phẳng.");
      }
      // 5) Tốc độ tự cân bằng chạm ANG_RATE_MAX
      let sat = 0, tot = 0; for (const [x, y] of rs) for (let i = x; i < y; i += 4) { tot++; if (Math.abs(c["setpoint[0]"][i]) > 0.97 * rMax || Math.abs(c["setpoint[1]"][i]) > 0.97 * rMax) sat++; }
      const satPct = tot ? sat / tot * 100 : 0;
      Object.assign(metrics.angle, { lagMs: Math.round(lagMax), holdRms: +holdRms.toFixed(2), rateSatPct: +satPct.toFixed(1) });
      if (worstOsc && worstOsc.f >= 3) {
        find(2, "angle", `Vòng góc lắc ${worstOsc.f.toFixed(1)} Hz (${worstOsc.ax})`, `Sai lệch góc có đỉnh ${worstOsc.rel.toFixed(0)} dB: ANG_P quá cao so với tốc độ đáp ứng của vòng rate. Giảm ANG_P ~20 %; nếu vòng rate còn chậm (đáp ứng bước) thì tune rate trước.`);
        fix("ANG_P", +(angP * 0.8).toFixed(1), `vòng góc lắc ${worstOsc.f.toFixed(1)} Hz`);
      } else if (worstOsc) {
        const weak = (metrics.rateLoop || []).some(r => r.fcHz < 4 || r.iZeroHz > 0.3 * r.fcHz);
        find(1, "angle", `Máy lắc chậm ${worstOsc.f.toFixed(1)} Hz ở chế độ tự cân bằng (${worstOsc.ax})`, weak
          ? "Nguyên nhân chính là vòng rate quá yếu / I lấn át P (xem mục Bay ổn định): vòng góc ra lệnh nhưng vòng rate bám không kịp. Sửa P trước, đừng giảm ANG_P."
          : "Dao động chậm thường do vòng ngoài (giữ vị trí / gió) hoặc ANG_P hơi cao. Nếu chỉ xảy ra khi giữ vị trí, xem mục Giữ vị trí.");
      }
      if (lagMax > 130 && !worstOsc) {
        find(1, "angle", `Vòng góc bám chậm (${lagMax.toFixed(0)} ms)`, `Góc thật cần ~${lagMax.toFixed(0)} ms để đi 63 % quãng tới góc mục tiêu: máy "ì" khi gạt cần và giữ vị trí kém nhạy. Tăng ANG_P ~20 %${P_("ANG_FF", 1) < 0.8 ? ", tăng ANG_FF lên 1" : ""}.`);
        fix("ANG_P", +Math.min(15, angP * 1.2).toFixed(1), `vòng góc trễ ${lagMax.toFixed(0)} ms`);
        if (P_("ANG_FF", 1) < 0.8) fix("ANG_FF", 1, "bám góc mục tiêu nhanh hơn");
      } else if (!worstOsc && lagMax > 0) find(0, "angle", "Vòng góc tốt", `Bám góc mục tiêu với hằng số thời gian ${lagMax.toFixed(0)} ms, sai lệch khi giữ góc ${holdRms.toFixed(1)}° RMS, không lắc.`);
      if (satPct > 5) {
        find(1, "angle", `Tự cân bằng chạm giới hạn tốc độ ${satPct.toFixed(0)} % thời gian`, `Lệnh quay của vòng góc bị cắt ở ANG_RATE_MAX = ${rMax} °/s: trở về thẳng chậm sau khi gạt mạnh. Tăng ANG_RATE_MAX.`);
        fix("ANG_RATE_MAX", Math.min(1000, Math.round(rMax * 1.3 / 10) * 10), "vòng góc chạm giới hạn tốc độ");
      }
      if (holdRms > 3) find(1, "angle", `Giữ góc kém (${holdRms.toFixed(1)}° RMS)`, "Khi không gạt cần, góc vẫn lệch mục tiêu nhiều: gió giật, rung (AHRS sai), hoặc vòng rate yếu. Xem mục rung và đáp ứng bước.");
    }
  }

  // ---------- B. Giữ độ cao (AltHold, và các chế độ có giữ độ cao) ----------
  const altCol = c.altCtrl || c.alt;
  if (altCol && c.altTarget) {
    const D = Math.max(1, Math.round(hz / 25)), fs = hz / D;           // 25 Hz
    const rs = subRuns(runs, i => (fl[i] & 32) !== 0, Math.round(3 * hz));
    const altS = sumLen(rs) / hz;
    if (altS >= 5) {
      let s = 0, m = 0, k = 0; const errs = [];
      for (const [x, y] of rs) { errs.push(decF(i => altCol[i] - c.altTarget[i], x, y, D)); for (let i = x; i < y; i += 4) { const e = altCol[i] - c.altTarget[i]; s += e * e; m += e; k++; } }
      const rms = Math.sqrt(s / k), bias = m / k;
      const db = psdArr(errs, 128); let osc = null;
      if (db) { const pk = peaks(db, fs / 128, 0.25, 3, 10, 0.2); if (pk.list.length) osc = pk.list[0]; }
      const MA = metrics.alt = { s: +altS.toFixed(0), rms: +rms.toFixed(2), bias: +bias.toFixed(2), oscHz: osc ? +osc.f.toFixed(2) : null };
      const surfaceAll = rs.every(([x, y]) => (fl[x] & 16384) && (fl[y - 1] & 16384));
      // vận tốc đứng: bám vzSp
      let vlag = null, vbias = 0, vn = 0;
      if (c.vzSp) {
        const pairs = rs.map(([x, y]) => [dec(c.vzSp, x, y, D), dec(c.vz, x, y, D)]).filter(([t]) => { let mx = 0; for (const v of t) mx = Math.max(mx, Math.abs(v)); return mx > 0.3; });
        const tf = pairs.length ? tauFit(pairs, fs) : null; if (tf && tf.fit > 0.3) vlag = tf.tau;
        for (const [x, y] of rs) for (let i = x; i < y; i += 8) if (Math.abs(c.vzSp[i]) < 0.1) { vbias += c.vz[i] - c.vzSp[i]; vn++; }
        vbias = vn ? vbias / vn : 0; MA.vzLagS = vlag != null ? +vlag.toFixed(2) : null; MA.vzBias = +vbias.toFixed(2);
      }
      if (osc && rms > 0.15) {
        const fast = osc.f >= 0.8;
        find(rms > 0.5 ? 2 : 1, "alt", `AltHold nhấp nhô ${osc.f.toFixed(2)} Hz (±${(rms * 1.4).toFixed(2)} m)`,
          fast ? "Dao động nhanh của vòng vận tốc đứng: VEL_P (hoặc ALT_ACC_P) quá cao, hoặc rung làm accel sai. Giảm VEL_P ~20 %." : "Dao động chậm của vòng độ cao: ALT_P quá cao so với vòng vận tốc. Giảm ALT_P ~20 %.");
        if (fast) fix("VEL_P", +(P_("VEL_P", 0.12) * 0.8).toFixed(3), `AltHold nhấp nhô ${osc.f.toFixed(2)} Hz`);
        else fix("ALT_P", +(P_("ALT_P", 1.2) * 0.8).toFixed(2), `AltHold nhấp nhô ${osc.f.toFixed(2)} Hz`);
      } else if (vlag != null && vlag > 0.6) {
        find(1, "alt", `Vận tốc đứng bám chậm (${(vlag * 1000).toFixed(0)} ms)`, "Leo / hạ trễ so với lệnh, máy hụt độ cao khi đổi ga. Tăng VEL_P ~20 %.");
        fix("VEL_P", +Math.min(1, P_("VEL_P", 0.12) * 1.2).toFixed(3), "vận tốc đứng bám chậm");
      } else if (rms < 0.3) find(0, "alt", "Giữ độ cao tốt", `Sai số ${rms.toFixed(2)} m RMS trong ${altS.toFixed(0)} s${surfaceAll ? " (theo laser)" : ""}.`);
      if (Math.abs(vbias) > 0.15 && vn > fs * 3) {
        find(1, "alt", `AltHold trôi ${vbias > 0 ? "lên" : "xuống"} ${Math.abs(vbias).toFixed(2)} m/s khi giữ`, "I vòng vận tốc bù ga treo chưa kịp (pin sụt, ga treo sai). Tăng VEL_I ~30 % hoặc bật tự học ga treo.");
        fix("VEL_I", +Math.min(1, P_("VEL_I", 0.06) * 1.3).toFixed(3), "AltHold trôi khi giữ");
      }
      if (Math.abs(bias) > 0.3 && !osc) find(1, "alt", `Độ cao lệch mục tiêu ${bias.toFixed(2)} m`, "Lệch kéo dài: ga treo sai hoặc I vận tốc nhỏ.");
      // ga chạm biên khi AltHold
      const thr = c.throttle, idle = P_("MOT_IDLE", 0.05), tmx = P_("MOT_MAX", 1);
      let lo = 0, hi = 0, kk = 0;
      for (const [x, y] of rs) for (let i = x; i < y; i += 4) { kk++; if (thr[i] <= idle + 0.02) lo++; if (thr[i] >= tmx - 0.02) hi++; }
      if (hi > kk * 0.02) find(1, "alt", `AltHold đẩy ga tối đa ${(hi / kk * 100).toFixed(0)} % thời gian`, "Máy thiếu lực đẩy khi leo / chống gió: giảm ALT_CLIMB_MAX, giảm tải hoặc pin mạnh hơn.");
      if (lo > kk * 0.02) {
        find(1, "alt", `AltHold cắt ga về idle ${(lo / kk * 100).toFixed(0)} % thời gian`, "Hạ quá nhanh làm ga chạm đáy (mất điều khiển tư thế, rơi vào luồng xoáy). Giảm ALT_DESC_MAX.");
        fix("ALT_DESC_MAX", +Math.max(0.3, P_("ALT_DESC_MAX", 1.2) * 0.75).toFixed(2), "ga chạm idle khi hạ");
      }
      // baro nhiễu (gió cánh): phần > 1 Hz của độ cao baro thô, khi không dùng laser
      if (c.baroAlt && !surfaceAll) {
        let sb = 0, kb = 0;
        for (const [x, y] of rs) { const d = dec(c.baroAlt, x, y, D), l = lp1(d, 1, fs); for (let i = 0; i < d.length; i++) { const e = d[i] - l[i]; sb += e * e; kb++; } }
        const bn = kb ? Math.sqrt(sb / kb) : 0; MA.baroNoise = +bn.toFixed(2);
        if (bn > 0.25) {
          find(1, "alt", `Baro nhiễu ${bn.toFixed(2)} m khi bay`, "Gió cánh / ánh sáng làm áp suất dao động: che baro bằng xốp mỏng, tránh lỗ thoáng hướng xuống. Tạm giảm ALT_EST_W để tin accel nhiều hơn.");
          fix("ALT_EST_W", +Math.max(0.2, P_("ALT_EST_W", 0.5) * 0.7).toFixed(2), "baro nhiễu do gió cánh");
        }
      }
      // laser: mất tín hiệu khi đang dùng
      if (c.rfAgl) {
        let lost = 0, kl = 0;
        for (const [x, y] of rs) for (let i = x; i < y; i += 8) if (fl[i] & 16384) { kl++; if (c.rfAgl[i] < 0) lost++; }
        if (kl > fs * 3 && lost > kl * 0.1) find(1, "alt", `Laser mất tín hiệu ${(lost / kl * 100).toFixed(0)} % thời gian khi đang dùng`, "Mặt đất tối / bóng / nắng gắt, hoặc ống kính bẩn. Giảm RF_MAX hoặc RF_HOLD_ALT.");
      }
    }
  }

  // ---------- C. Giữ vị trí / điều hướng (POSHOLD, RTH, AUTO, MISSION) ----------
  if (newLog && c.tgtN && c.velN) {
    const nf = c.navF, D = Math.max(1, Math.round(hz / 25)), fs = hz / D;
    const holding = i => (nf[i] & 32) !== 0, still = i => holding(i) && !(nf[i] & 128);
    const rsNav = subRuns(runs, holding, Math.round(3 * hz)), rsHold = subRuns(runs, still, Math.round(4 * hz));
    const navS = sumLen(rsNav) / hz, holdS = sumLen(rsHold) / hz;
    if (navS >= 5) {
      const MP = metrics.pos = { s: +navS.toFixed(0), holdS: +holdS.toFixed(0) };
      const flow = rsNav.every(([x]) => (fl[x] & 32768) && (!c.gpsSats || c.gpsSats[x] < 5));
      // 0) góc nghiêng do giữ vị trí bị giật (dải 3–20 Hz của góc mục tiêu): GPS / flow sửa vận tốc theo bước -> motor rung
      if (c["angTgt[0]"] && holdS >= 5) {
        const D2 = Math.max(1, Math.round(hz / 100)), f2 = hz / D2; let jit = 0;
        for (const ax of [c["angTgt[0]"], c["angTgt[1]"]]) {          // trục giật nhiều nhất
          let js = 0, jn = 0;
          for (const [x, y] of rsHold) {
            const d = dec(ax, x, y, D2), a = lp1(d, 20, f2), b = lp1(d, 3, f2);
            for (let i = Math.round(f2); i < d.length; i++) { const e = a[i] - b[i]; js += e * e; jn++; }
          }
          if (jn) jit = Math.max(jit, Math.sqrt(js / jn));
        }
        MP.angJitDeg = +jit.toFixed(2);
        if (jit > 0.5) {
          const oh = P_("NAV_OUT_HZ", 0);
          find(1, "pos", `Giữ vị trí làm góc nghiêng giật (${jit.toFixed(1)}° ở 3–20 Hz)`, `Góc mục tiêu thay đổi giật theo nhịp GPS / flow: nhìn thấy máy rung, lắc lẹt xẹt khi bật giữ vị trí dù tự cân bằng tốt. ${oh > 0 ? "Hạ NAV_OUT_HZ" : "Bật lọc NAV_OUT_HZ"} để làm mượt; nếu vẫn còn, giảm NAV_VEL_P ~20 %.`);
          if (P.NAV_OUT_HZ != null) fix("NAV_OUT_HZ", oh > 2.5 ? 2 : oh > 0 ? Math.max(1.5, +(oh * 0.75).toFixed(1)) : 3, `góc giữ vị trí giật ${jit.toFixed(1)}°`);
          else fix("NAV_VEL_P", +(P_("NAV_VEL_P", 3) * 0.8).toFixed(1), `góc giữ vị trí giật ${jit.toFixed(1)}°`);
        }
      }
      // 1) sai số giữ vị trí + 2) bay xoáy vòng (la bàn lệch) + 3) dao động
      let s = 0, k = 0, mN = 0, mE = 0, eMax = 0, turns = 0;
      const eN = [], eE = [];
      for (const [x, y] of rsHold) {
        const n = dec(c.tgtN, x, y, D), e = dec(c.tgtE, x, y, D), pn = dec(c.posN, x, y, D), pe = dec(c.posE, x, y, D);
        const an = new Float32Array(n.length), ae = new Float32Array(n.length); let prevAng = null, rot = 0;
        for (let i = 0; i < n.length; i++) {
          const dn = pn[i] - n[i], de = pe[i] - e[i], r = Math.hypot(dn, de);
          an[i] = dn; ae[i] = de; s += r * r; k++; mN += dn; mE += de; if (r > eMax) eMax = r;
          if (r > 0.6) { const ang = Math.atan2(de, dn); if (prevAng != null) { let d = ang - prevAng; if (d > Math.PI) d -= 2 * Math.PI; if (d < -Math.PI) d += 2 * Math.PI; rot += d; } prevAng = ang; } else prevAng = null;
        }
        turns = Math.max(turns, Math.abs(rot) / (2 * Math.PI)); eN.push(an); eE.push(ae);
      }
      const rms = k ? Math.sqrt(s / k) : 0, bias = k ? Math.hypot(mN / k, mE / k) : 0;
      Object.assign(MP, { rms: +rms.toFixed(2), max: +eMax.toFixed(2), bias: +bias.toFixed(2), circles: +turns.toFixed(1), flow });
      let osc = null;
      const dN = psdArr(eN, 256), dE = psdArr(eE, 256);
      if (dN && dE) { const sum = dN.map((v, i) => 10 * Math.log10(10 ** (v / 10) + 10 ** (dE[i] / 10))); const pk = peaks(sum, fs / 256, 0.08, 1.5, 10, 0.05); if (pk.list.length) osc = pk.list[0]; }
      const lim = flow ? 0.5 : 1.5;
      if (holdS >= 5) {
        if (turns >= 1.5 && rms > lim * 0.6) {
          find(2, "pos", `Giữ vị trí bay xoáy vòng (${turns.toFixed(1)} vòng)`, "Sai số vị trí quay tròn đều một chiều — dấu hiệu kinh điển của la bàn lệch hướng (hiệu chuẩn sai, nhiễu dây nguồn, lắp xoay). Hiệu chuẩn la bàn ngoài trời, chạy compassmot, kiểm tra MAG_ALIGN.");
        } else if (osc && rms > lim * 0.5) {
          const slow = osc.f < 0.3;
          find(1, "pos", `Giữ vị trí dao động ${osc.f.toFixed(2)} Hz`, slow ? "Lắc qua lại chậm quanh điểm giữ: NAV_POS_P cao so với vòng vận tốc. Giảm NAV_POS_P ~20 %." : "Dao động của vòng vận tốc ngang: NAV_VEL_P cao (hoặc trễ GPS sai). Giảm NAV_VEL_P ~20 %, kiểm tra GPS_DELAY_MS.");
          if (slow) fix("NAV_POS_P", +(P_("NAV_POS_P", 1) * 0.8).toFixed(2), `giữ vị trí dao động ${osc.f.toFixed(2)} Hz`);
          else fix("NAV_VEL_P", +(P_("NAV_VEL_P", 3) * 0.8).toFixed(2), `giữ vị trí dao động ${osc.f.toFixed(2)} Hz`);
        } else if (bias > lim * 0.6) {
          find(1, "pos", `Giữ vị trí bị gió đẩy lệch ${bias.toFixed(1)} m`, "Lệch đều về một phía: I vận tốc bù gió chậm. Tăng NAV_VEL_I ~30 %.");
          fix("NAV_VEL_I", +Math.min(4, P_("NAV_VEL_I", 1) * 1.3).toFixed(2), "bị gió đẩy lệch khi giữ vị trí");
        } else if (rms <= lim) find(0, "pos", "Giữ vị trí tốt", `Sai số ${rms.toFixed(2)} m RMS (xa nhất ${eMax.toFixed(1)} m) trong ${holdS.toFixed(0)} s${flow ? " — optical flow" : ""}.`);
        else find(1, "pos", `Giữ vị trí lỏng (${rms.toFixed(1)} m RMS)`, flow ? "Flow: sàn ít hoa văn / thiếu sáng, hoặc chưa hiệu chuẩn flow." : "GPS kém (xem số vệ tinh, hAcc) hoặc gió giật mạnh.");
      }
      // 4) bám vận tốc mong muốn (cả lúc bay về / mission)
      if (c.velSpN) {
        const pairs = [];
        for (const [x, y] of rsNav) { pairs.push([dec(c.velSpN, x, y, D), dec(c.velN, x, y, D)]); pairs.push([dec(c.velSpE, x, y, D), dec(c.velE, x, y, D)]); }
        const mv = pairs.filter(([t]) => { let mx = 0; for (const v of t) mx = Math.max(mx, Math.abs(v)); return mx > 1; });
        const tf = mv.length ? tauFit(mv, fs) : null;
        if (tf && tf.fit > 0.3) {
          const lagS = tf.tau; MP.velLagS = +lagS.toFixed(2);
          if (lagS > 0.9 && !osc) { find(1, "pos", `Vận tốc ngang bám chậm (${(lagS * 1000).toFixed(0)} ms)`, "Máy chậm đạt tốc độ lệnh, phanh dài, vượt qua điểm dừng. Tăng NAV_VEL_P ~20 %."); fix("NAV_VEL_P", +Math.min(8, P_("NAV_VEL_P", 3) * 1.2).toFixed(2), "vận tốc ngang bám chậm"); }
        }
      }
      // 5) góc nghiêng chạm giới hạn khi điều hướng
      const bank = Math.min(P_("NAV_MAX_BANK", 25), P_("ANG_MAX", 35));
      let bs = 0, bk = 0; for (const [x, y] of rsNav) for (let i = x; i < y; i += 8) { bk++; if (Math.hypot(c["angTgt[0]"][i], c["angTgt[1]"][i]) > 0.95 * bank) bs++; }
      if (bk && bs > bk * 0.05) {
        find(1, "pos", `Điều hướng chạm góc nghiêng tối đa ${(bs / bk * 100).toFixed(0)} % thời gian`, `Gió mạnh hoặc NAV_MAX_BANK (${bank}°) thấp: máy không đủ nghiêng để giữ / bay tới đích.`);
        if (P_("NAV_MAX_BANK", 25) + 5 <= P_("ANG_MAX", 35)) fix("NAV_MAX_BANK", P_("NAV_MAX_BANK", 25) + 5, "chạm góc nghiêng tối đa khi điều hướng");
      }
      // 6) chất lượng GPS
      if (c.gpsSats && !flow) {
        const sv = [], ha = []; for (const [x, y] of rsNav) for (let i = x; i < y; i += Math.round(hz)) { sv.push(c.gpsSats[i]); ha.push(c.gpsHacc[i]); }
        const sMed = median(sv), hMed = median(ha); MP.sats = sMed; MP.hAcc = +hMed.toFixed(1);
        if (sMed < 9 || hMed > P_("NAV_MAX_HACC", 3) * 0.7) find(1, "pos", `GPS yếu (${sMed} vệ tinh, sai số ${hMed.toFixed(1)} m)`, "Vị trí GPS kém thì giữ vị trí trôi dù PID đúng. Đặt GPS cao, xa dây nguồn / camera; chờ đủ vệ tinh trước khi cất cánh.");
      }
    }
    // 7) tự quay mũi (RTH / mission / orbit)
    if (c.yawSp) {
      let s = 0, k = 0; for (const [x, y] of runs) for (let i = x; i < y; i += 8) if (c.yawSp[i] >= 0) { let d = c.yawSp[i] - ((c.yaw[i] % 360) + 360) % 360; d = ((d + 540) % 360) - 180; s += d * d; k++; }
      if (k > hz / 8 * 5) { const r = Math.sqrt(s / k); metrics.yawHdgRms = +r.toFixed(1); if (r > 20) find(1, "pos", `Mũi không bám hướng (${r.toFixed(0)}° RMS)`, "Khi điều hướng tự quay mũi, hướng lệch nhiều: yaw yếu (RATE_YAW_P/I thấp) hoặc la bàn nhiễu."); }
    }
  }
}

// ---------------- mô hình trục: độ nhạy A và độ lợi bộ điều khiển ----------------
// Phổ chéo lệnh PID (u = P+I+D+F) -> gyro trên các cửa sổ đang bay
function xspec(u, y, runs, N) {
  const p = plan(N), h = N >> 1, Suu = new Float64Array(h), Syy = new Float64Array(h), Sr = new Float64Array(h), Si = new Float64Array(h);
  let segs = 0;
  eachWin(runs, N, N >> 1, s => {
    let mu = 0, my = 0; for (let i = 0; i < N; i++) { mu += u[s + i]; my += y[s + i]; } mu /= N; my /= N;
    for (let i = 0; i < N; i++) { p.re[i] = (u[s + i] - mu) * p.win[i]; p.im[i] = 0; p.re2[i] = (y[s + i] - my) * p.win[i]; p.im2[i] = 0; }
    fft(p.re, p.im, false); fft(p.re2, p.im2, false);
    for (let k = 0; k < h; k++) {
      Suu[k] += p.re[k] * p.re[k] + p.im[k] * p.im[k]; Syy[k] += p.re2[k] * p.re2[k] + p.im2[k] * p.im2[k];
      Sr[k] += p.re[k] * p.re2[k] + p.im[k] * p.im2[k]; Si[k] += p.re[k] * p.im2[k] - p.im[k] * p.re2[k];
    }
    segs++;
  });
  return segs ? { Suu, Syy, Sr, Si, segs, bin: 0 } : null;
}
// Độ nhạy trục A (°/s² trên 1 đơn vị lệnh PID): máy cứng ω' ≈ A·u -> |G(f)| ≈ A / 2πf ở 3–8 Hz (do lệnh của phi công
// kích thích). Trả về {A, coh}; coh < 0,5 = không đủ gạt cần để tin.
function plantA(X, bin) {
  const v = [], ch = [];
  for (let k = Math.ceil(3 / bin); k <= 8 / bin; k++) {
    const g = Math.hypot(X.Sr[k], X.Si[k]) / X.Suu[k];
    v.push(g * 2 * Math.PI * k * bin);
    ch.push((X.Sr[k] * X.Sr[k] + X.Si[k] * X.Si[k]) / (X.Suu[k] * X.Syy[k]));
  }
  return v.length ? { A: median(v), coh: median(ch) } : null;
}


// ---------------- Nhận dạng mô hình trục + thiết kế PID (cùng thuật toán AutoTune: src/autotune.h) ----------------
// Mô hình: ω' = A·m(t − d) − c·ω + b, m = u qua PT1(τ). u = tổng lệnh PID (P+I+D+F) trong log, ω = gyro đã lọc
// (FC nhìn thấy gì thì mô hình gồm cả cái đó: trễ lọc gyro, ESC, motor). Dữ liệu: đoạn đang bay, bỏ mẫu mixer bão hòa.
// Khác AutoTune trên FC: dùng toàn bộ log (nhiều đoạn), lọc 40 Hz thay vì 70 Hz (rung cơ khí ~70 Hz không lọt vào).
const AT = { NT: 24, ND: 25, W: 8, P: 1 / 20000, D: 1 / 1500000, FF: 1 / 5000000 };
const atTau = i => 0.006 * Math.pow(200 / 6, i / (AT.NT - 1));
function atLp2(x, fc, fs) {
  const w = 2 * Math.PI * fc / fs, sn = Math.sin(w), cs = Math.cos(w), al = sn / Math.SQRT2, a0 = 1 + al;
  const b0 = (1 - cs) * 0.5 / a0, b1 = (1 - cs) / a0, b2 = b0, a1 = -2 * cs / a0, a2 = (1 - al) / a0;
  let z1 = x[0] * (1 - b0), z2 = x[0] * (b2 - a2);
  for (let i = 0; i < x.length; i++) { const v = x[i], y = b0 * v + z1; z1 = b1 * v - a1 * y + z2; z2 = b2 * v - a2 * y; x[i] = y; }
}
function solve3(M, v) {
  const a = M.map((r, i) => [...r, v[i]]);
  for (let c = 0; c < 3; c++) {
    let p = c; for (let r = c + 1; r < 3; r++) if (Math.abs(a[r][c]) > Math.abs(a[p][c])) p = r;
    if (Math.abs(a[p][c]) < 1e-30) return null;
    if (p !== c) [a[p], a[c]] = [a[c], a[p]];
    for (let r = 0; r < 3; r++) if (r !== c) { const f = a[r][c] / a[c][c]; for (let k = c; k < 4; k++) a[r][k] -= f * a[c][k]; }
  }
  return [a[0][3] / a[0][0], a[1][3] / a[1][1], a[2][3] / a[2][2]];
}
// segs: [{u: Float64Array, w: Float64Array}] (đã cắt theo đoạn liên tục). Trả về Plant hoặc {ok:false, why}
function atIdentify(segs, hz, fcLP = 40, ND = AT.ND) {
  const dt = 1 / hz, W = AT.W, K0 = ND + 2;
  segs = segs.filter(g => g.u.length > K0 + 4 * W);
  let n = 0, su = 0, sw = 0;
  for (const g of segs) { atLp2(g.u, fcLP, hz); atLp2(g.w, fcLP, hz); n += g.u.length; for (let i = 0; i < g.u.length; i++) { su += g.u[i] * g.u[i]; sw += g.w[i] * g.w[i]; } }
  const P = { ok: false, uRms: Math.sqrt(su / Math.max(1, n)), wRms: Math.sqrt(sw / Math.max(1, n)), n, s: n / hz };
  if (n < hz * 3) return { ...P, why: "chưa đủ dữ liệu bay ổn (cần ≥ 3 s không bão hòa)" };
  if (P.uRms < 0.004) return { ...P, why: "lệnh quá ít thay đổi — cần vài cú gạt cần dứt khoát" };
  // tổng không phụ thuộc τ, d
  let s11 = 0, s1 = 0, s1y = 0, sy = 0, syy = 0, nW = 0;
  for (const g of segs) {
    // cửa sổ cuối kết thúc trước mẫu cuối (w[e] phải tồn tại)
    const m = ((g.u.length - K0 - 1) / W) | 0; g.nW = Math.max(0, m); g.C1 = new Float64Array(g.nW); g.Cy = new Float64Array(g.nW);
    for (let j = 0; j < g.nW; j++) {
      const st = K0 + j * W, e = st + W; let x1 = 0; for (let i = st; i < e; i++) x1 -= g.w[i] * dt;
      const yv = g.w[e] - g.w[st]; g.C1[j] = x1; g.Cy[j] = yv;
      s11 += x1 * x1; s1 += x1; s1y += x1 * yv; sy += yv; syy += yv * yv;
    }
    nW += g.nW; g.M = new Float64Array(g.u.length);
  }
  if (nW < 100) return { ...P, why: "chưa đủ dữ liệu" };
  const x2 = W * dt; let best = Infinity, bi = -1, bd = -1, bx = null;
  for (let ti = 0; ti < AT.NT; ti++) {
    const tau = atTau(ti), k = dt / (tau + dt);
    for (const g of segs) { let y = g.u[0], acc = 0; for (let i = 0; i < g.u.length; i++) { y += k * (g.u[i] - y); acc += y * dt; g.M[i] = acc; } }
    for (let d = 0; d < ND; d++) {
      let s00 = 0, s01 = 0, s0 = 0, s0y = 0;
      for (const g of segs) for (let j = 0; j < g.nW; j++) { const st = K0 + j * W, x0 = g.M[st + W - d] - g.M[st - d]; s00 += x0 * x0; s01 += x0 * g.C1[j]; s0 += x0; s0y += x0 * g.Cy[j]; }
      const v = [s0y, s1y, x2 * sy], x = solve3([[s00, s01, x2 * s0], [s01, s11, x2 * s1], [x2 * s0, x2 * s1, x2 * x2 * nW]], v);
      if (!x) continue;
      const res = syy - (x[0] * v[0] + x[1] * v[1] + x[2] * v[2]);
      if (res < best) { best = res; bi = ti; bd = d; bx = x; }
    }
  }
  if (bi < 0) return { ...P, why: "không giải được" };
  Object.assign(P, { tau: atTau(bi), d: bd * dt, A: bx[0], c: Math.max(0, bx[1]), b: bx[2] });
  // độ khớp trên đoạn 20 ms
  { const tau = P.tau, k = dt / (tau + dt), W2 = 32; let res = 0, yy = 0, ys = 0, m = 0;
    for (const g of segs) {
      let y = g.u[0], acc = 0; for (let i = 0; i < g.u.length; i++) { y += k * (g.u[i] - y); acc += y * dt; g.M[i] = acc; }
      const nW2 = ((g.u.length - K0 - 1) / W2) | 0;
      for (let j = 0; j < nW2; j++) {
        const s0 = K0 + j * W2, e = s0 + W2; let x1 = 0; for (let i = s0; i < e; i++) x1 -= g.w[i] * dt;
        const pred = bx[0] * (g.M[e - bd] - g.M[s0 - bd]) + bx[1] * x1 + bx[2] * W2 * dt, yv = g.w[e] - g.w[s0];
        res += (yv - pred) ** 2; yy += yv * yv; ys += yv; m++;
      }
    }
    P.r2 = 1 - res / Math.max(1e-12, yy - ys * ys / Math.max(1, m)); }
  if (P.A <= 0) return { ...P, why: "dấu điều khiển ngược (sai MIX / hướng motor?)" };
  if (P.r2 < 0.75) return { ...P, why: `mô hình khớp kém (r² ${P.r2.toFixed(2)}): rung / gió / ít gạt cần` };
  P.ok = true; return P;
}
const cx = (r, i) => ({ r, i }), cmul = (a, b) => cx(a.r * b.r - a.i * b.i, a.r * b.i + a.i * b.r);
const cdiv = (a, b) => { const d = b.r * b.r + b.i * b.i; return cx((a.r * b.r + a.i * b.i) / d, (a.i * b.r - a.r * b.i) / d); };
function atDFilter(di, w) {
  let h = cx(1, 0); const w1 = 2 * Math.PI * di.dHz;
  if (di.dHz > 0) {
    if (di.dType === 0) h = cdiv(cx(1, 0), cx(1, w / w1));
    else if (di.dType === 1) { const a = cdiv(cx(1, 0), cx(1, w / (w1 * 1.553774))); h = cmul(a, a); }
    else { const x = w / w1; h = cdiv(cx(1, 0), cx(1 - x * x, Math.SQRT2 * x)); }
  }
  if (di.d2Hz > 0) h = cmul(h, cdiv(cx(1, 0), cx(1, w / (2 * Math.PI * di.d2Hz))));
  return h;
}
const AT_NF = 160, atFreq = i => 2 * Math.pow(2000, i / (AT_NF - 1));
function atLoopEval(di, kp, ki, kd) {
  const p = di.p, dly = p.d + di.extraDelay; let ms = 0, mt = 0, wc = 0, pm = 180, found = false;
  for (let i = 0; i < AT_NF; i++) {
    const w = atFreq(i), Dp = cmul(cx(0, w * kd), atDFilter(di, w)), C = cx(kp + Dp.r, Dp.i - ki / w);
    const G = cdiv(cx(p.A * Math.cos(w * dly), -p.A * Math.sin(w * dly)), cmul(cx(p.c, w), cx(1, w * p.tau)));
    const L = cmul(C, G), S = cdiv(cx(1, 0), cx(1 + L.r, L.i)), sm = Math.hypot(S.r, S.i);
    if (sm > ms) ms = sm; const tm = Math.hypot(L.r, L.i) * sm; if (tm > mt) mt = tm;
    if (!found && L.r * L.r + L.i * L.i < 1) { found = true; wc = w; const ph = Math.atan2(L.i, L.r) * 180 / Math.PI; pm = 180 + (ph > 0 ? ph - 360 : ph); }
  }
  return { ms, mt, wc, pm };
}
function atDesign(di) {
  const p = di.p; if (!p.ok || p.A <= 0) return null;
  let best = -1, g = null; const nr = di.yaw ? 1 : 15;
  for (let ri = 0; ri < nr; ri++) {
    const r = ri * 0.1;
    const feas = kp => {
      const kd = r * p.tau * kp, ki = kp * di.iRatio, e = atLoopEval(di, kp, ki, kd), mtLim = di.mtMax + (di.yaw ? 0.1 : 0);
      if (e.ms > di.msMax || e.mt > mtLim) return null;
      if (e.wc < 6 * di.iRatio) return null;
      let ms2 = e.ms;
      if (r > 0 && di.dminRatio < 0.999) { const e2 = atLoopEval(di, kp, ki, kd * di.dminRatio); if (e2.ms > di.msMax + 0.15 || e2.mt > mtLim + 0.1) return null; ms2 = e2.ms; }
      return { ...e, ms2 };
    };
    let hi = di.pMax * AT.P, lo = -1; const NG = 32, kMin = 2 * AT.P; let prev = hi;
    for (let i = 0; i <= NG; i++) { const kp = hi * Math.pow(kMin / hi, i / NG); if (feas(kp)) { lo = kp; hi = prev; break; } prev = kp; }
    if (lo < 0) continue;
    if (lo < hi) for (let it = 0; it < 10; it++) { const mid = Math.sqrt(lo * hi); if (feas(mid)) lo = mid; else hi = mid; }
    const kp = lo, kd = r * p.tau * kp, D = kd / (AT.D * Math.max(di.tpa, 0.3));
    if (D > di.dMax) continue;
    const e = feas(kp);
    if (kp > best * 1.03) { best = kp; g = { P: kp / AT.P, D, wcHz: e.wc / (2 * Math.PI), pmDeg: e.pm, ms: e.ms, msDmin: e.ms2 }; }
  }
  if (!g) return null;
  g.I = g.P * di.iRatio; g.Dmin = g.D * di.dminRatio;
  g.F = di.ffGain > 0 ? clamp(di.ffGain / (p.A * AT.FF), 0, 500) : -1;
  g.P = clamp(g.P, 5, di.pMax); g.I = clamp(g.I, 0, 200);
  return g;
}

// Mô hình + thiết kế cho roll, pitch, yaw. Trả về [g0, g1, g2] (null nếu không lập được mô hình tin cậy).
function modelDesign(c, hz, runs, P, odr, find, fix, metrics) {
  const out = [null, null, null], fl = c.flags, AXN = ["Roll", "Pitch", "Yaw"], PKN = ["RLL", "PIT", "YAW"];
  // đoạn liên tục không bão hòa, ≥ 1 s
  const segR = subRuns(runs, i => !fl || !(fl[i] & 4096), Math.round(hz));
  const thrV = []; if (c.throttle) for (const [x, y] of segR) for (let i = x; i < y; i += 32) thrV.push(c.throttle[i]);
  const hov = thrV.length ? median(thrV) : 0.5;
  const tpa = (P.TPA_MODE ?? 1) >= 0 && hov > (P.TPA_BP ?? 0.35) ? 1 - (P.TPA_RATE ?? 0.65) * clamp((hov - (P.TPA_BP ?? 0.35)) / (1 - (P.TPA_BP ?? 0.35)), 0, 1) : 1;
  const aggr = clamp(P.AT_AGGR ?? 0.5, 0, 1);
  metrics.model = [];
  for (let a = 0; a < 3; a++) {
    const k = `RATE_${PKN[a]}`, P0 = P[`${k}_P`], I0 = P[`${k}_I`], D0 = P[`${k}_D`] ?? 0, Dm0 = a < 2 ? (P[`${k}_DMIN`] ?? D0) : 0, F0 = P[`${k}_F`];
    const cols = ["P", "I", "D", "F"].map(n => c[`${n}[${a}]`]), gy = c[`gyro[${a}]`];
    if (!gy || !cols[0]) continue;
    const segs = segR.map(([x, y]) => {
      const u = new Float64Array(y - x), w = new Float64Array(y - x);
      for (let i = x; i < y; i++) { let s = 0; for (const cc of cols) if (cc) s += cc[i]; u[i - x] = s; w[i - x] = gy[i]; }
      return { u, w };
    });
    // lọc 20 Hz cả u lẫn ω (giữ nguyên quan hệ, bỏ rung cơ khí ~70 Hz khỏi phép hồi quy); trễ tìm tới 25 ms (ESC PWM)
    const pl = atIdentify(segs, hz, 20, Math.min(64, Math.round(0.025 * hz)));
    const m = { axis: AXN[a], ok: pl.ok, s: +(pl.s || 0).toFixed(1), why: pl.why };
    if (pl.A != null) Object.assign(m, { A: Math.round(pl.A), tauMs: +(pl.tau * 1000).toFixed(1), dMs: +(pl.d * 1000).toFixed(1), r2: +pl.r2.toFixed(2) });
    metrics.model.push(m);
    if (!pl.ok) { if (a < 2) find(0, "step", `${AXN[a]}: chưa lập được mô hình để thiết kế PID`, `${pl.why}. Bay đoạn treo 1–2 m, gạt ${AXN[a].toLowerCase()} dứt khoát qua lại 6–10 lần (không giữ cần lâu), tránh gió giật — hoặc chạy AutoTune.`); continue; }
    if (P0 == null) continue;
    // D tối đa theo nhiễu: phần cao tần (> 30 Hz) của D-term tỉ lệ thuận với D; giữ dưới 0,025 (2,5 % ga RMS)
    let dCapNoise = Infinity;
    if (a < 2 && D0 > 0 && c[`D[${a}]`]) {
      const Dc = c[`D[${a}]`], l = lp1(Dc, 30, hz); let s2 = 0, k2 = 0;
      for (const [x, y] of runs) for (let i = x; i < y; i += 2) { const e = Dc[i] - l[i]; s2 += e * e; k2++; }
      const hf = Math.sqrt(s2 / Math.max(1, k2)); if (hf > 1e-4) dCapNoise = D0 * 0.025 / hf;
      m.dHf = +hf.toFixed(4);
    }
    const di = {
      p: pl, yaw: a === 2, dType: Math.round(P.DTERM_LPF_TYPE ?? 1), dHz: dynLpfHz(P, P.DTERM_LPF_HZ ?? 75, P.DTERM_LPF_DYN ?? 0), d2Hz: P.DTERM_LPF2_HZ ?? 150,
      tpa: clamp(tpa, 0.3, 1), msMax: 1.45 + 0.4 * aggr, mtMax: 1.03 + 0.14 * aggr,
      iRatio: P0 > 1 && I0 / P0 <= 3 ? clamp(I0 / P0, 0.8, 3) : 1.65,
      dminRatio: a < 2 && D0 > 0 && Dm0 > 0 && Dm0 < D0 ? clamp(Dm0 / D0, 0.4, 1) : 1,
      ffGain: P.AT_FF ?? 0.6, dMax: Math.max(3, Math.min(P.AT_DMAX ?? 60, dCapNoise)), pMax: 200, extraDelay: 0.5 / odr + 0.0002,
    };
    const g = atDesign(di);
    if (!g) { find(1, "step", `${AXN[a]}: mô hình có nhưng không thiết kế được PID`, "Trễ quá lớn so với độ nhạy trục (motor / ESC chậm, lọc nhiều) — giảm lọc, kiểm tra ESC_PROTO, hoặc tăng AT_DMAX."); continue; }
    if ((P.TPA_MODE ?? 1) < 0.5) g.P /= di.tpa;
    if (g.F < 0 && F0 != null) g.F = F0;
    if (a === 2) { g.D = D0; g.Dmin = 0; }
    // τ chạm cận dưới lưới (6 ms) khi trễ lớn: τ chưa tách được khỏi trễ -> D thiết kế không tin được, giữ D hiện tại
    const tauUnsure = a < 2 && pl.tau < 0.0066 && pl.d > 0.006;
    if (tauUnsure) { g.D = D0; g.Dmin = Dm0 || D0; }
    // an toàn như AutoTune: mỗi lần chỉ tăng tối đa ×2,5 (P, I, D cùng tỉ lệ); FF tối đa ×3
    const full = { P: Math.round(g.P), I: Math.round(g.P * di.iRatio), D: Math.round(g.D) };
    let kcap = 1;
    if (P0 > 1 && g.P > 2.5 * P0) kcap = Math.min(kcap, 2.5 * P0 / g.P);
    if (a < 2 && !tauUnsure && D0 > 1 && g.D > 2.5 * D0) kcap = Math.min(kcap, 2.5 * D0 / g.D);
    g.P *= kcap; g.I *= kcap; if (a < 2 && !tauUnsure) { g.D *= kcap; g.Dmin *= kcap; }
    if (F0 != null && F0 > 1) g.F = Math.min(g.F, 3 * F0);
    const ev = atLoopEval(di, g.P * AT.P * (di.tpa && (P.TPA_MODE ?? 1) < 0.5 ? di.tpa : 1), g.I * AT.P, (a < 2 ? g.D : D0) * AT.D * di.tpa);
    const cur = atLoopEval(di, P0 * AT.P * ((P.TPA_MODE ?? 1) < 0.5 ? di.tpa : 1), (I0 ?? 0) * AT.P, D0 * AT.D * di.tpa);
    const R = { P: Math.round(g.P), I: Math.round(g.I), D: Math.round(g.D), Dmin: Math.round(g.Dmin), F: Math.round(g.F) };
    Object.assign(m, { design: R, capped: kcap < 0.999, now: { wcHz: +(cur.wc / 2 / Math.PI).toFixed(1), pm: Math.round(cur.pm), ms: +cur.ms.toFixed(2) }, next: { wcHz: +(ev.wc / 2 / Math.PI).toFixed(1), pm: Math.round(ev.pm), ms: +ev.ms.toFixed(2) } });
    out[a] = R;
    const rel = (x, y) => y > 0 ? Math.abs(x - y) / y : x > 0 ? 1 : 0;
    const big = rel(R.P, P0) > 0.15 || (a < 2 && rel(R.D, D0) > 0.2) || rel(R.I, I0 ?? 0) > 0.25;
    const conf = pl.r2 >= 0.88 ? "cao" : "trung bình";
    find(big ? 1 : 0, "step", `${AXN[a]}: PID thiết kế từ mô hình đo được${big ? "" : " — gần với hiện tại"}`,
      `Mô hình: A ${Math.round(pl.A)} °/s² mỗi đơn vị lệnh, motor τ ${(pl.tau * 1000).toFixed(0)} ms, trễ ${(pl.d * 1000).toFixed(1)} ms (khớp r² ${pl.r2.toFixed(2)}, ${pl.s.toFixed(0)} s dữ liệu, độ tin ${conf}). ` +
      `Hiện tại P ${P0}/I ${I0}/D ${D0}: cắt ${(cur.wc / 2 / Math.PI).toFixed(1)} Hz, dự trữ pha ${Math.round(cur.pm)}°, Ms ${cur.ms.toFixed(2)}. ` +
      `Đề xuất P ${R.P}/I ${R.I}${a < 2 ? `/D ${R.D}/D min ${R.Dmin}` : ""}/FF ${R.F}: cắt ${(ev.wc / 2 / Math.PI).toFixed(1)} Hz, dự trữ pha ${Math.round(ev.pm)}°, Ms ${ev.ms.toFixed(2)} (độ gắt AT_AGGR ${aggr}).` +
      (kcap < 0.999 ? ` Đích cuối ước tính P ${full.P}/I ${full.I}${a < 2 ? `/D ${full.D}` : ""}; lần này giới hạn tăng ×2,5 — bay lại rồi phân tích tiếp.` : "") +
      (I0 != null && P0 > 1 && I0 / P0 > 3 ? ` I/P hiện tại ${(I0 / P0).toFixed(1)} bất thường nên đặt lại tỉ lệ mặc định 1,65.` : "") +
      (Number.isFinite(dCapNoise) && dCapNoise < (P.AT_DMAX ?? 60) ? ` D bị giới hạn ≤ ${Math.round(dCapNoise)} vì D-term đang ồn (rung) — giảm rung thì thiết kế cho D cao hơn, P cao hơn.` : "") +
      (tauUnsure ? " Chưa tách được hằng số thời gian motor khỏi độ trễ nên giữ nguyên D (chạy AutoTune để đo D chính xác)." : "") +
      (pl.d > 0.008 ? ` Trễ ${(pl.d * 1000).toFixed(0)} ms là lớn (ESC / motor phản hồi chậm) — đây là giới hạn chính của độ cứng; ESC DShot / motor nhẹ hơn sẽ cho phép PID cao hơn.` : ""));
    if (big) {
      const why = `thiết kế từ mô hình (r² ${pl.r2.toFixed(2)})`;
      fix(`${k}_P`, R.P, why); fix(`${k}_I`, R.I, why);
      if (a < 2) { fix(`${k}_D`, R.D, why); if (P[`${k}_DMIN`] != null) fix(`${k}_DMIN`, R.Dmin, why); }
      if (F0 != null && rel(R.F, F0) > 0.2) fix(`${k}_F`, R.F, why);
    }
  }
  return out;
}

// ---------------- phân tích ----------------
// ---------------- chẩn đoán cảm biến phụ: accel cho bộ ước lượng, laser, optical flow, GPS, la bàn ----------------
// Đọc sẵn mọi thứ ở ~100 Hz (trung bình khối = lọc chống chồng phổ đơn giản).
const G0 = 9.80665;
// Thông cao bậc 1 (tau, s) rồi thông thấp bậc 1 (fc, Hz): dải dùng để so vận tốc với tích phân gia tốc
function bandV(x, fs, tau, fc) {
  const y = new Float32Array(x.length), a = tau / (tau + 1 / fs), k = 1 - Math.exp(-2 * Math.PI * fc / fs);
  let hp = 0, prev = x[0] || 0, lp = 0;
  for (let i = 0; i < x.length; i++) { hp = a * (hp + x[i] - prev); prev = x[i]; lp += k * (hp - lp); y[i] = lp; }
  return y;
}
// Thông cao bậc 1 (tau, s)
function hp1(x, fs, tau) { const y = new Float32Array(x.length), a = tau / (tau + 1 / fs); let h = 0, p = x[0] || 0; for (let i = 0; i < x.length; i++) { h = a * (h + x[i] - p); p = x[i]; y[i] = h; } return y; }
// Vận tốc đo (flow / GPS) qua đúng chuỗi lọc của vận tốc tích phân từ gia tốc (tích phân rò = tích phân × thông cao)
const measV = (v, fs) => bandV(hp1(v, fs, 3), fs, 3, 2);
// Tích phân gia tốc (m/s²) -> vận tốc, rò (tau) để không trôi
function leakInt(a, fs, tau) { const y = new Float32Array(a.length), r = Math.exp(-1 / (fs * tau)); let v = 0; for (let i = 0; i < a.length; i++) { v = v * r + a[i] / fs; y[i] = v; } return y; }
// Tìm trễ k (mẫu, x chậm hơn y) làm tương quan lớn nhất giữa các cặp kênh {x, y}; trả về trễ (mẫu, nội suy), hệ số tương quan, tỉ lệ x/y, rms y
function lagFit(pairs, kMax, skip) {
  let best = -2, bk = 0; const cs = [];
  const at = k => { let sxy = 0, sxx = 0, syy = 0; for (const [x, y] of pairs) for (let i = skip; i + k < x.length; i++) { const u = x[i + k], v = y[i]; sxy += u * v; sxx += u * u; syy += v * v; } return { r: sxy / Math.sqrt(sxx * syy + 1e-12), s: sxy / (syy + 1e-12), syy }; };
  for (let k = 0; k <= kMax; k++) { const r = at(k).r; cs.push(r); if (r > best) { best = r; bk = k; } }
  let frac = 0; if (bk > 0 && bk < kMax) { const a = cs[bk - 1], b = cs[bk], c = cs[bk + 1], d = a - 2 * b + c; if (d < 0) frac = clamp(0.5 * (a - c) / d, -0.5, 0.5); }
  const f = at(bk); let n = 0; for (const [x] of pairs) n += Math.max(0, x.length - skip - bk);
  return { k: bk + frac, r: best, scale: f.s, rmsY: Math.sqrt(f.syy / Math.max(1, n)) };
}
// Gia tốc ngang hệ Bắc-Đông (m/s²) từ accel thân FLU (g) + roll/pitch/yaw (độ) đã giảm mẫu
function accNE(ax, ay, az, ro, pi, ya) {
  const n = ax.length, aN = new Float32Array(n), aE = new Float32Array(n), r = Math.PI / 180;
  for (let i = 0; i < n; i++) {
    const fx = ax[i], fy = -ay[i], fz = -az[i];                      // FLU -> FRD
    const sp = Math.sin(ro[i] * r), cp = Math.cos(ro[i] * r), st = Math.sin(pi[i] * r), ct = Math.cos(pi[i] * r), ss = Math.sin(ya[i] * r), cs = Math.cos(ya[i] * r);
    aN[i] = G0 * (ct * cs * fx + (sp * st * cs - cp * ss) * fy + (cp * st * cs + sp * ss) * fz);
    aE[i] = G0 * (ct * ss * fx + (sp * st * ss + cp * cs) * fy + (cp * st * ss - sp * cs) * fz);
  }
  return [aN, aE];
}
// yaw có thể nhảy 360 -> 0: trung bình khối phải mở vòng trước
function decYaw(col, a, b, D) { const n = ((b - a) / D) | 0, o = new Float32Array(n); let off = 0, prev = col[a]; for (let k = 0; k < n; k++) { let s = 0; for (let i = a + k * D; i < a + (k + 1) * D; i++) { const d = col[i] - prev; if (d > 180) off -= 360; else if (d < -180) off += 360; prev = col[i]; s += col[i] + off; } o[k] = s / D; } return o; }
// Tần số cập nhật thật của một trường (log ghi giá trị giữ nguyên giữa 2 lần cảm biến báo): đếm số lần đổi giá trị
function updHz(col, rs, hz) { let ch = 0, k = 0; for (const [a, b] of rs) for (let i = a + 1; i < b; i++) { k++; if (col[i] !== col[i - 1]) ch++; } return k ? ch / k * hz : 0; }
function pt2(x, fc, hz) { return lp1(lp1(x, fc * 1.5538, hz), fc * 1.5538, hz); }

function sensorDiag(c, hz, runs, P, find, fix, metrics) {
  const fl = c.flags, P_ = (k, d) => P[k] ?? d;
  const D = Math.max(1, Math.round(hz / 100)), fs = hz / D, M = metrics.sensors = {};

  // ---------- 1. Accel cho bộ ước lượng độ cao / vị trí: rung lọt qua ACC_LPF_HZ ----------
  // Phần accel trên 4 Hz sau bộ lọc PT2 ACC_LPF_HZ là nhiễu đi thẳng vào vận tốc đứng / ngang (chuyển động thật của máy < 3 Hz).
  if (c["acc[2]"] && hz >= 200 && !metrics.accClip) {
    const fc0 = P_("ACC_LPF_HZ", 20);
    const leak = fc => {
      let worst = 0;
      for (let a = 0; a < 3; a++) {
        const col = c[`acc[${a}]`]; if (!col) continue; let s = 0, k = 0;
        for (const [x, y] of runs) { const seg = col.subarray(x, y), f = pt2(seg, fc, hz), sl = lp1(f, 4, hz); for (let i = Math.round(hz); i < f.length; i++) { const e = f[i] - sl[i]; s += e * e; k++; } }
        if (k) worst = Math.max(worst, Math.sqrt(s / k) * (a === 2 ? 1 : 0.7));   // trục đứng quan trọng hơn
      }
      return worst;
    };
    const l0 = leak(fc0); M.accLeakG = +l0.toFixed(3);
    // Log của firmware trước 26/10/2026: accel không có lọc chống chồng phổ trong chip, và log ghi 1 trên N mẫu —
    // rung tần số cao gập xuống tần số thấp NGAY TRONG LOG (firmware ở 3,2 kHz không bị như vậy) => chỉ báo, không đề xuất.
    const oldAlias = P.ACC_HW_LPF == null && hz < 3000;
    if (l0 > 0.05 && oldAlias) find(0, "noise", `Accel trong log dao động ${(l0 * G0).toFixed(1)} m/s² trên 4 Hz`, "Log ghi bằng firmware cũ: accel chưa có lọc chống chồng phổ trong chip và log chỉ ghi 1 trên vài mẫu, nên rung tần số cao có thể hiện thành dao động chậm giả trong log. Nạp firmware mới (bật ACC_HW_LPF) rồi bay lại để đo đúng phần rung lọt vào ước lượng độ cao.");
    else if (l0 > 0.05) {
      let fcNew = 0;
      for (let fc = Math.min(fc0 - 1, 30); fc >= 8; fc -= 1) if (leak(fc) <= 0.03) { fcNew = fc; break; }
      const why = `rung ${(l0 * G0).toFixed(1)} m/s² lọt qua lọc accel ${fc0} Hz vào ước lượng độ cao / vị trí`;
      if (fcNew) {
        find(1, "noise", `Rung lọt vào ước lượng độ cao (${(l0 * G0).toFixed(1)} m/s²)`, `Accel sau bộ lọc ${fc0} Hz còn ${(l0 * G0).toFixed(1)} m/s² dao động trên 4 Hz (chuyển động thật của máy chậm hơn nhiều): AltHold nhấp nhô / trôi, giữ vị trí lắc. Hạ ACC_LPF_HZ xuống ${fcNew} Hz chặn được phần này (trễ thêm ~${(1000 * Math.SQRT2 / (2 * Math.PI) * (1 / fcNew - 1 / fc0)).toFixed(0)} ms, không ảnh hưởng vòng tư thế).`);
        fix("ACC_LPF_HZ", fcNew, why);
      } else find(1, "noise", `Rung tần số thấp / dải rộng lọt vào ước lượng độ cao (${(l0 * G0).toFixed(1)} m/s²)`, "Rung nằm quá thấp hoặc trải rộng nhiều tần số (khung / tay đòn lắc, cánh mất cân bằng nặng, FC bắt cứng vào khung): hạ lọc accel không chặn nổi mà không làm trễ ước lượng. Cần sửa cơ khí: siết tay đòn, cân cánh, kê đệm cao su cho FC.");
    }
  }

  // Chuẩn bị chuỗi 100 Hz cho các phép so vận tốc
  const haveAtt = c.roll && c.pitch && c.yaw && c["acc[0]"];
  const seg100 = (rs) => rs.map(([x, y]) => {
    const o = { x, y };
    o.ax = dec(c["acc[0]"], x, y, D); o.ay = dec(c["acc[1]"], x, y, D); o.az = dec(c["acc[2]"], x, y, D);
    o.ro = dec(c.roll, x, y, D); o.pi = dec(c.pitch, x, y, D); o.ya = decYaw(c.yaw, x, y, D);
    [o.aN, o.aE] = accNE(o.ax, o.ay, o.az, o.ro, o.pi, o.ya);
    o.vN = bandV(leakInt(o.aN, fs, 3), fs, 3, 2); o.vE = bandV(leakInt(o.aE, fs, 3), fs, 3, 2);
    return o;
  });
  const SKIP = Math.round(fs * 3);                       // bỏ 3 s đầu mỗi đoạn (bộ lọc ổn định)

  // ---------- 2. Laser (ToF): nhiễu đo -> RF_W ----------
  if (c.rfAgl && fl) {
    const ok = i => (fl[i] & 16384) && c.rfAgl[i] >= 0;
    const rs = subRuns(runs, ok, Math.round(4 * hz));
    if (sumLen(rs) > 5 * hz) {
      let s = 0, k = 0, jumps = 0;
      for (const [x, y] of rs) { const d = dec(c.rfAgl, x, y, D), l = lp1(d, 2, fs); for (let i = 1; i < d.length; i++) { if (Math.abs(d[i] - d[i - 1]) > 0.15) { jumps++; continue; } if (i < fs) continue; const e = d[i] - l[i]; s += e * e; k++; } }
      const nz = k ? Math.sqrt(s / k) : 0; M.rfNoise = +nz.toFixed(3); M.rfJumps = jumps;
      if (nz > 0.03) {
        find(1, "alt", `Laser nhiễu ${(nz * 100).toFixed(1)} cm`, "Đo khoảng cách dao động (mặt đất cỏ / gồ ghề, ánh nắng, máy rung). Bộ ước lượng bám laser chặt nên nhiễu thành nhấp nhô ga.");
        if (P_("RF_W", 3) > 1.5) fix("RF_W", +Math.max(1.5, P_("RF_W", 3) * 0.7).toFixed(1), `laser nhiễu ${(nz * 100).toFixed(1)} cm`);
      } else find(0, "alt", "Laser sạch", `Nhiễu ${(nz * 100).toFixed(1)} cm khi đang dùng${jumps ? `, ${jumps} lần đổi bậc (bay qua vật)` : ""}.`);
    }
  }

  // ---------- 3. Optical flow: trễ, tỉ lệ, nhiễu, bù xoay gyro ----------
  if (haveAtt && c.flowVx && fl) {
    const ok = i => (fl[i] & 32768) !== 0;
    const rs = subRuns(runs, ok, Math.round(8 * hz));
    if (sumLen(rs) > 10 * hz) {
      const segs = seg100(rs), pairs = [];
      let ns = 0, nk = 0, cR = [0, 0, 0], cG = [0, 0, 0];
      for (const o of segs) {
        const fx = dec(c.flowVx, o.x, o.y, D), fy = dec(c.flowVy, o.x, o.y, D), n = fx.length, fN = new Float32Array(n), fE = new Float32Array(n);
        for (let i = 0; i < n; i++) { const r = o.ya[i] * Math.PI / 180, cs = Math.cos(r), sn = Math.sin(r); fN[i] = fx[i] * cs - fy[i] * sn; fE[i] = fx[i] * sn + fy[i] * cs; }
        pairs.push([measV(fN, fs), o.vN], [measV(fE, fs), o.vE]);
        // nhiễu: phần trên 3 Hz của vận tốc flow
        for (const v of [fx, fy]) { const l = lp1(v, 3, fs); for (let i = Math.round(fs); i < n; i++) { const e = v[i] - l[i]; ns += e * e; nk++; } }
        // bù xoay: tương quan dải 3–15 Hz giữa flow ngang và tốc độ quay tương ứng (tiến <-> pitch, phải <-> roll)
        const g0 = dec(c["gyro[0]"], o.x, o.y, D), g1 = dec(c["gyro[1]"], o.x, o.y, D);
        const hb = v => { const a = lp1(v, 15, fs), b = lp1(v, 3, fs); return a.map((u, i) => u - b[i]); };
        const X = hb(fx), Y = hb(fy), Q = hb(g1), R = hb(g0);
        for (let i = Math.round(fs); i < n; i++) { cR[0] += Y[i] * R[i]; cR[1] += Y[i] * Y[i]; cR[2] += R[i] * R[i]; cG[0] += X[i] * Q[i]; cG[1] += X[i] * X[i]; cG[2] += Q[i] * Q[i]; }
      }
      const noise = nk ? Math.sqrt(ns / nk) : 0, corrR = cR[0] / Math.sqrt(cR[1] * cR[2] + 1e-12), corrP = cG[0] / Math.sqrt(cG[1] * cG[2] + 1e-12);
      // giữ giá trị giữa 2 mẫu flow làm log trễ thêm nửa chu kỳ — bộ ước lượng nhận mẫu đúng lúc đến nên trừ ra
      const fHz = Math.max(updHz(c.flowVx, rs, hz), 1), lf = lagFit(pairs, Math.round(0.2 * fs), SKIP), lagMs = lf.k / fs * 1000 - Math.min(500 / fHz, 50);
      M.flow = { noise: +noise.toFixed(3), lagMs: Math.round(lagMs), r: +lf.r.toFixed(2), scale: +lf.scale.toFixed(2), excite: +lf.rmsY.toFixed(2), rotCorr: [+corrR.toFixed(2), +corrP.toFixed(2)] };
      if (noise > 0.12) {
        find(1, "pos", `Optical flow nhiễu ${noise.toFixed(2)} m/s`, "Vận tốc flow dao động nhanh: mặt đất ít hoa văn / tối, bay quá cao so với cảm biến, hoặc rung. Bộ giữ vị trí tin flow ít hơn sẽ êm hơn.");
        if (P_("FLOW_VEL_W", 4) > 1.5) fix("FLOW_VEL_W", +Math.max(1.5, P_("FLOW_VEL_W", 4) * 0.7).toFixed(1), `flow nhiễu ${noise.toFixed(2)} m/s`);
      }
      if (Math.max(Math.abs(corrR), Math.abs(corrP)) > 0.5)
        find(1, "pos", "Flow chưa bù hết chuyển động xoay", `Vận tốc flow còn đi theo tốc độ quay của máy (tương quan roll ${corrR.toFixed(2)}, pitch ${corrP.toFixed(2)}): khi máy lắc, bộ giữ vị trí tưởng máy đang trôi. Chạy lại hiệu chuẩn flow (Thiết lập → Laser & Flow).`);
      if (lf.rmsY < 0.08) find(0, "pos", "Flow: chưa đủ chuyển động để đo trễ / tỉ lệ", "Bay qua lại vài lần (0,5–1 m/s) ở chế độ giữ vị trí để bộ phân tích so được vận tốc flow với gia tốc kế.");
      else if (lf.r < 0.6) find(1, "pos", `Flow không khớp gia tốc kế (tương quan ${lf.r.toFixed(2)})`, "Vận tốc flow không đi cùng chuyển động thật: cảm biến lắp lệch hướng, hiệu chuẩn sai, hoặc mặt đất không đủ hoa văn.");
      else {
        const cur = P_("FLOW_DELAY_MS", 10), want = clamp(Math.round(lagMs - 5), 0, 60);
        if (Math.abs(want - cur) >= 12) {
          find(1, "pos", `Trễ optical flow thật ${lagMs.toFixed(0)} ms`, `So với gia tốc kế, flow trễ ${lagMs.toFixed(0)} ms (tương quan ${lf.r.toFixed(2)}), nhưng bộ ước lượng đang bù ${cur + 5} ms: giữ vị trí lắc / vọt khi phanh.`);
          fix("FLOW_DELAY_MS", want, `trễ flow đo được ${lagMs.toFixed(0)} ms`);
        }
        if (Math.abs(lf.scale - 1) > 0.12 && lf.r > 0.75) {
          const k = 1 / lf.scale, why = `flow báo vận tốc ${lf.scale < 1 ? "thấp" : "cao"} hơn thật ${(Math.abs(lf.scale - 1) * 100).toFixed(0)} %`;
          find(1, "pos", `Tỉ lệ optical flow sai ${((lf.scale - 1) * 100).toFixed(0)} %`, `Vận tốc từ flow bằng ${(lf.scale * 100).toFixed(0)} % vận tốc thật (đo bằng gia tốc kế): máy phanh quá / thiếu, giữ vị trí lắc chậm. Nhân ma trận flow với ${k.toFixed(2)} (hoặc hiệu chuẩn lại); nếu laser đo sai độ cao thì cũng ra lỗi này.`);
          for (const p of ["FLOW_MXX", "FLOW_MXY", "FLOW_MYX", "FLOW_MYY"]) if (P[p]) fix(p, +(P[p] * k).toFixed(1), why);
        }
        if (Math.abs(want - cur) < 12 && Math.abs(lf.scale - 1) <= 0.12) find(0, "pos", "Optical flow khớp gia tốc kế", `Trễ ${lagMs.toFixed(0)} ms, tỉ lệ ${(lf.scale * 100).toFixed(0)} %, tương quan ${lf.r.toFixed(2)}, nhiễu ${noise.toFixed(2)} m/s.`);
      }
    }
  }

  // ---------- 4. GPS: trễ vận tốc thật -> GPS_DELAY_MS ----------
  if (haveAtt && c.gpsVn && c.gpsSats) {
    const ok = i => c.gpsSats[i] >= 8 && (!c.gpsHacc || c.gpsHacc[i] < 2.5);
    const rs = subRuns(runs, ok, Math.round(10 * hz));
    if (sumLen(rs) > 15 * hz) {
      const segs = seg100(rs), pairs = [];
      for (const o of segs) pairs.push([measV(dec(c.gpsVn, o.x, o.y, D), fs), o.vN], [measV(dec(c.gpsVe, o.x, o.y, D), fs), o.vE]);
      const gHz = Math.max(updHz(c.gpsVn, rs, hz), 1), lf = lagFit(pairs, Math.round(0.4 * fs), SKIP), lagMs = lf.k / fs * 1000 - Math.min(500 / gHz, 100);
      M.gps = { hz: +gHz.toFixed(1), lagMs: Math.round(lagMs), r: +lf.r.toFixed(2), scale: +lf.scale.toFixed(2), excite: +lf.rmsY.toFixed(2) };
      if (lf.rmsY < 0.15) find(0, "pos", "GPS: chưa đủ chuyển động để đo trễ", "Bay qua lại vài lần (1–3 m/s) để bộ phân tích đo trễ GPS và đề xuất GPS_DELAY_MS.");
      else if (lf.r < 0.6) find(1, "pos", `Vận tốc GPS không khớp gia tốc kế (tương quan ${lf.r.toFixed(2)})`, "GPS nhiễu (ít vệ tinh, che chắn, nhiễu từ ESC / camera) hoặc đang chạy NMEA không có vận tốc Doppler. Đặt GPS xa nguồn nhiễu, dùng u-blox chế độ UBX.");
      else {
        const cur = P_("GPS_DELAY_MS", 100), want = clamp(Math.round(lagMs / 10) * 10, 0, 300);
        if (Math.abs(want - cur) >= 30) {
          find(1, "pos", `Trễ GPS thật ${lagMs.toFixed(0)} ms (đang đặt ${cur} ms)`, `Vận tốc GPS chậm hơn gia tốc kế ${lagMs.toFixed(0)} ms (tương quan ${lf.r.toFixed(2)}). Bù trễ sai làm giữ vị trí lắc qua lại và vọt khi phanh.`);
          fix("GPS_DELAY_MS", want, `trễ GPS đo được ${lagMs.toFixed(0)} ms`);
        } else find(0, "pos", "Trễ GPS khớp", `Đo được ${lagMs.toFixed(0)} ms, đang bù ${cur} ms (tương quan ${lf.r.toFixed(2)}).`);
      }
    }
  }

  // ---------- 5. La bàn: nhiễu từ motor (độ lớn từ trường đổi theo ga) ----------
  if (c["mag[0]"] && fl && c.throttle) {
    const nm = i => Math.hypot(c["mag[0]"][i], c["mag[1]"][i], c["mag[2]"][i]);
    const gnd = [], air = [], at = [];
    for (let i = 0; i < c.flags.length; i += D) { const f = fl[i]; if (!(f & 8)) continue; const v = nm(i); if (v < 0.05) continue; if (!(f & 128) && c.throttle[i] < 0.15) gnd.push(v); }
    for (const [x, y] of runs) for (let i = x; i < y; i += D) { const v = nm(i); if (v >= 0.05) { air.push(v); at.push(c.throttle[i]); } }
    if (air.length > fs * 5) {
      const mA = median(air);
      // độ lệch theo ga trong lúc bay (hồi quy) + so với lúc nằm đất chạy idle
      let sx = 0, sy = 0, sxx = 0, sxy = 0; const n = air.length;
      for (let i = 0; i < n; i++) { sx += at[i]; sy += air[i]; sxx += at[i] * at[i]; sxy += at[i] * air[i]; }
      const vx = sxx / n - (sx / n) ** 2, slope = vx > 1e-4 ? (sxy / n - sx / n * sy / n) / vx : 0;
      let res = 0; for (let i = 0; i < n; i++) { const e = air[i] - (sy / n + slope * (at[i] - sx / n)); res += e * e; } res = Math.sqrt(res / n) / mA;
      const thrSpan = Math.sqrt(Math.max(vx, 0)) * 4;                         // ~ khoảng ga thường dùng
      const dGnd = gnd.length > fs ? (mA - median(gnd)) / median(gnd) : null, dThr = slope * thrSpan / mA;
      const motPct = Math.max(Math.abs(dGnd ?? 0), Math.abs(dThr)) * 100;
      const compDone = ["MAG_MOT_X", "MAG_MOT_Y", "MAG_MOT_Z"].some(k => Math.abs(P_(k, 0)) > 1e-4);
      M.mag = { normG: +mA.toFixed(3), gndPct: dGnd == null ? null : +(dGnd * 100).toFixed(1), thrPct: +(dThr * 100).toFixed(1), spreadPct: +(res * 100).toFixed(1) };
      if (motPct > 8) find(motPct > 20 ? 2 : 1, "pos", `Motor làm lệch la bàn ${motPct.toFixed(0)} %`,
        `Độ lớn từ trường đổi ${motPct.toFixed(0)} % ${dGnd != null && Math.abs(dGnd) * 100 >= Math.abs(dThr) * 100 ? "giữa lúc nằm đất và lúc bay" : "theo mức ga"}: dòng điện motor / ESC / dây pin làm sai hướng, giữ vị trí bay xoáy vòng. ${compDone ? "Đã có bù compassmot nhưng chưa đủ: chạy lại compassmot, hoặc đưa la bàn ra xa dây nguồn (cột GPS cao hơn)." : "Chạy compassmot (Thiết lập → La bàn) để FC bù theo ga, tốt hơn nữa là đưa la bàn ra xa dây nguồn."}`);
      else find(0, "pos", "La bàn ít bị motor ảnh hưởng", `Độ lớn từ trường đổi ${motPct.toFixed(0)} % theo ga.`);
      if (res > 0.1) find(1, "pos", `Từ trường dao động ${(res * 100).toFixed(0)} % khi bay`, "Độ lớn từ trường phải gần như không đổi khi máy xoay. Dao động lớn: hiệu chuẩn la bàn chưa tốt (xoay chưa đủ các hướng) hoặc có vật sắt / nam châm gần la bàn. Hiệu chuẩn lại la bàn ngoài trời, xa xe / sắt thép.");
    }
  }
}

function analyze(L) {
  const t0 = Date.now(), c = L.cols, hz = L.hz, P = L.params || {}, n = L.n;
  const runs = airRuns(c, hz, L.i0 || 0, L.i1 || n);
  const airN = runs.reduce((s, [a, b]) => s + b - a, 0), airS = airN / hz;
  const F = [], fixes = new Map(), metrics = {}, areas = { step: 0, noise: 0, motor: 0, power: 0, cpu: 0, angle: 0, alt: 0, pos: 0 };
  const find = (sev, area, title, text) => { F.push({ sev, area, title, text }); areas[area] = Math.max(areas[area], sev); };
  // Gợi ý tham số. Theo thứ tự ưu tiên: tham số đã có gợi ý (lý do quan trọng hơn) thì bỏ gợi ý sau.
  const fix = (p, to, why) => {
    if (P[p] == null || fixes.has(p)) return;
    const from = P[p]; if (Math.abs(to - from) < 1e-6) return;
    fixes.set(p, { p, from, to, why });
  };
  if (airS < 4) {
    find(1, "step", "Chưa đủ dữ liệu bay", `Chỉ có ${airS.toFixed(1)} s đang bay trong đoạn này (cần ≥ 4 s). Chọn đoạn dài hơn hoặc bay lâu hơn.`);
    return { airS, areas, findings: F, fixes: [], metrics, ms: Date.now() - t0 };
  }
  const AX = ["Roll", "Pitch", "Yaw"], PK = ["RLL", "PIT", "YAW"];
  if (!Object.keys(P).length) find(0, "step", "Phiên này không có bảng tham số", "Đầu phiên đã bị ghi đè (log vòng) nên chỉ có chẩn đoán, không tính được giá trị tham số đề xuất. Xem phiên sau hoặc tăng dung lượng log.");
  const odr = L.odr || 3200, budget = 1e6 / odr;
  const isAir = new Uint8Array(n); for (const [a, b] of runs) isAir.fill(1, a, b);
  const avgAir = (col, pred) => { let s = 0, k = 0; for (const [a, b] of runs) for (let i = a; i < b; i++) if (!pred || pred(i)) { s += col[i]; k++; } return k ? s / k : NaN; };

  // ===== 1. Rung & bộ lọc =====
  const N = hz >= 1200 ? 512 : 256, bin = hz / N, fmax = hz / 2;
  // ===== M. Mô hình từng trục + thiết kế PID (thuật toán AutoTune, chạy trên log) — ưu tiên cao nhất =====
  const mdl = modelDesign(c, hz, runs, P, L.odr || 3200, find, fix, metrics);

  // ===== 0. Đỉnh nhọn 30–150 Hz trên sai lệch bám (setpoint − gyro): PID tự dao động hay rung cơ khí? =====
  // Làm trước: đỉnh do vòng tự dao động thì KHÔNG phải cộng hưởng khung (notch ở đó chỉ thêm trễ), còn rung cơ khí thì
  // giảm P/D vô ích (blackbox 14/10 và 19/10/2026: đỉnh ~70 Hz giữ nguyên khi P giảm 20 -> 5, D 35 -> 9).
  // Phân biệt bằng độ lợi vòng hở tại đỉnh: |L(f)| = |C(f)|·|G(f)|, |C| đo từ phổ lệnh PID / gyro tại f, |G| ≤ A/2πf
  // với A (độ nhạy trục) đo ở 3–8 Hz. Vòng chỉ tự duy trì dao động khi |L| ≈ 1; cận trên |L| < 0,7 => rung từ ngoài vào.
  const oscF = [null, null, null], mechF = [null, null, null], axA = [null, null, null];
  const NX = 1 << Math.round(Math.log2(hz * 0.64));
  for (let a = 0; a < 2; a++) {
    const sp = c[`setpoint[${a}]`], gy = c[`gyro[${a}]`]; if (!sp || !gy) continue;
    let X = null;
    if (c[`P[${a}]`]) {
      const u = new Float32Array(n);
      for (const k of ["P", "I", "D", "F"]) { const col = c[`${k}[${a}]`]; if (col) for (const [x, y] of runs) for (let i = x; i < y; i++) u[i] += col[i]; }
      X = xspec(u, gy, runs, NX);
      if (X) { const pa = plantA(X, hz / NX); if (pa && pa.coh >= 0.5 && pa.A > 0) axA[a] = { ...pa, X }; }
    }
    const err = new Float32Array(n); for (const [x, y] of runs) for (let i = x; i < y; i++) err[i] = sp[i] - gy[i];
    const e = psd(err, runs, N); if (!e) continue;
    const pk = peaks(e, bin, 30, Math.min(150, fmax * 0.9), 10, 20);   // ngưỡng thấp: độ lợi vòng mới là thứ quyết định
    if (!pk.list.length) continue;
    const q = pk.list[0], f = Math.round(q.f);
    let L = null;
    if (axA[a]) { const bx = hz / NX, k = Math.round(q.f / bx), Xs = axA[a].X; let best = k; for (let j = k - 2; j <= k + 2; j++) if (Xs.Syy[j] > Xs.Syy[best]) best = j; L = Math.sqrt(Xs.Suu[best] / Xs.Syy[best]) * axA[a].A / (2 * Math.PI * best * bx); }
    metrics[`loopPeak${a}`] = { f, rel: +q.rel.toFixed(0), L: L != null ? +L.toFixed(2) : null, A: axA[a] ? Math.round(axA[a].A) : null };
    if (L != null && L < 0.7) {
      mechF[a] = q.f;
      find(2, "noise", `${AX[a]}: rung cơ khí ${f} Hz (không phải PID tự dao động)`,
        `Đỉnh ${q.rel.toFixed(0)} dB ở ${f} Hz nhưng độ lợi vòng tại đó chỉ ≤ ${L.toFixed(2)} (cần ≈ 1 mới tự dao động được): rung đi từ motor / cánh / khung vào gyro, PID chỉ "nhìn thấy" nó. Giảm P/D KHÔNG hết — chỉ làm máy yếu đi. Cân cánh, thay cánh mẻ, kiểm tra trục / chuông motor, ốc tay đòn, kê đệm cao su cho FC; bộ lọc xử lý phần còn lại.`);
    } else if (L != null) {
      oscF[a] = q.f;
      find(2, "step", `${AX[a]} tự dao động ${f} Hz`,
        `Sai lệch bám lệnh có đỉnh ${q.rel.toFixed(0)} dB ở ${f} Hz và độ lợi vòng tại đó ≈ ${L.toFixed(2)}: vòng PID tự dao động — D (hoặc P) quá cao so với trễ bộ lọc. Giảm D và P ~10–15 %, bay lại rồi phân tích tiếp. Không đặt notch ở tần số này.`);
      if (!mdl[a]) {                              // có mô hình thì thiết kế ở mục M đã tính đúng P/D
        fix(`RATE_${PK[a]}_D`, Math.round((P[`RATE_${PK[a]}_D`] ?? 30) * 0.85), `tự dao động ${f} Hz`);
        fix(`RATE_${PK[a]}_P`, Math.round((P[`RATE_${PK[a]}_P`] ?? 45) * 0.9), `tự dao động ${f} Hz`);
      }
      const dm = `RATE_${PK[a]}_DMIN`; if (P[dm] != null && P[dm] > Math.round((P[`RATE_${PK[a]}_D`] ?? 30) * 0.85)) fix(dm, Math.round((P[`RATE_${PK[a]}_D`] ?? 30) * 0.85), "D min không vượt D mới");
    } else {
      mechF[a] = q.f;   // chưa chắc: xử lý như rung (không đề xuất giảm P)
      find(1, "noise", `${AX[a]}: đỉnh ${f} Hz trên sai lệch bám — chưa xác định nguồn`,
        "Thiếu đoạn gạt cần rõ để đo độ nhạy trục nên chưa biết là PID tự dao động hay rung cơ khí. Bay thêm vài cú gạt roll/pitch dứt khoát. Chưa nên giảm P.");
    }
  }

  // ===== 0b. Vòng rate có đủ mạnh không? Tần số cắt fc ≈ kp·A/2π; I quá lớn so với P -> lắc chậm 1–3 Hz =====
  // Blackbox 19/10/2026: P 5, I 69 -> fc ~2,8 Hz, điểm không của PI ~2,2 Hz: máy lắc chậm, cách đất 15–20 cm thì rung lắc mạnh.
  const P_SC = 1 / 20000;
  metrics.rateLoop = [];
  // mixer bão hòa nhiều thì tăng P mạnh chỉ làm bão hòa thêm: giới hạn ×1,5
  let satN = 0; if (c.flags) for (const [x, y] of runs) for (let i = x; i < y; i += 4) if (c.flags[i] & 4096) satN++;
  const satHigh = satN * 4 > airN * 0.05, pMul = satHigh ? 1.5 : 2.5;
  for (let a = 0; a < 2; a++) {
    const pk = `RATE_${PK[a]}`, Pv = P[`${pk}_P`], Iv = P[`${pk}_I`];
    if (!axA[a] || Pv == null || mdl[a]) continue;   // mô hình đầy đủ (mục M) thay cho ước lượng thô này
    const A = axA[a].A, fc = Pv * P_SC * A / (2 * Math.PI), fz = (Iv ?? 0) / Math.max(Pv, 0.1) / (2 * Math.PI);
    metrics.rateLoop.push({ axis: AX[a], A: Math.round(A), coh: +axA[a].coh.toFixed(2), fcHz: +fc.toFixed(1), iZeroHz: +fz.toFixed(2) });
    const target = 6;                                                        // Hz — đủ cứng, còn dư pha với motor chậm
    const pNeed = Math.round(2 * Math.PI * target / (A * P_SC));
    if (fc < 4) {
      const pTo = Math.max(Pv + 1, Math.min(Math.round(Pv * pMul), pNeed));
      find(2, "step", `${AX[a]}: vòng rate quá yếu (cắt ~${fc.toFixed(1)} Hz)`,
        `Với độ nhạy đo được A ≈ ${Math.round(A)} °/s² mỗi đơn vị lệnh, P = ${Pv} chỉ cho vòng rate cắt ở ~${fc.toFixed(1)} Hz (nên ~5–8 Hz). Máy phản ứng ì, lắc chậm, gió / hiệu ứng mặt đất đẩy đi dễ dàng. Tăng P (lên ~${pNeed} để cắt ~${target} Hz; mỗi lần tối đa ×2,5), rồi chạy AutoTune ở độ cao ≥ 1 m để tinh chỉnh.${satHigh ? " Mixer đang bão hòa nhiều nên lần này chỉ tăng ×1,5 — xử lý thiếu lực / rates trước." : ""} (A là ước lượng từ các cú gạt cần, sai số có thể ±50 %.)`);
      fix(`${pk}_P`, pTo, `vòng rate yếu (cắt ${fc.toFixed(1)} Hz)`);
    }
    // I so với P: điểm không của PI (I/P rad/s) phải nằm dưới ~1/4 tần số cắt, nếu không I gây lắc chậm 1–3 Hz
    const pNew = fc < 4 ? Math.max(Pv + 1, Math.min(Math.round(Pv * pMul), pNeed)) : Pv;
    const fcNew = pNew * P_SC * A / (2 * Math.PI), fzNew = (Iv ?? 0) / pNew / (2 * Math.PI);
    if (Iv != null && fz > 0.3 * fc) {
      if (fzNew > 0.3 * fcNew) {
        const iTo = Math.max(1, Math.round(0.25 * fcNew * 2 * Math.PI * pNew));
        find(2, "step", `${AX[a]}: I quá lớn so với P (I/P = ${(Iv / Pv).toFixed(1)})`,
          `Điểm không của PI ~${fz.toFixed(1)} Hz nằm sát tần số cắt (~${fc.toFixed(1)} Hz): I phản ứng chậm hơn P mà lại lấn át P, gây lắc qua lại 1–3 Hz và lớn dần. Giảm I để điểm không ≤ 1/4 tần số cắt.`);
        if (iTo < Iv) fix(`${pk}_I`, iTo, "I/P cao gây lắc chậm");
      } else find(1, "step", `${AX[a]}: I đang lấn át P (I/P = ${(Iv / Pv).toFixed(1)})`,
        `Với P hiện tại, điểm không của PI (~${fz.toFixed(1)} Hz) sát tần số cắt (~${fc.toFixed(1)} Hz) nên máy lắc chậm 1–3 Hz. Tăng P như gợi ý là đủ đưa tỉ lệ về ổn (sau đó ~${fzNew.toFixed(1)} / ${fcNew.toFixed(1)} Hz) — không cần đổi I.`);
    }
  }
  const isOscF = f => oscF.some(o => o && Math.abs(o - f) < f * 0.12);

  // ngưỡng ga để tách phổ ga thấp / ga cao (tìm đỉnh không đổi theo ga = cộng hưởng khung)
  const thr = c.throttle;
  const thrMed = (() => { const a = []; for (const [x, y] of runs) for (let i = x; i < y; i += 16) a.push(thr[i]); return median(a); })();
  const winThr = s => { let t = 0; for (let i = 0; i < N; i += 8) t += thr[s + i]; return t / (N / 8); };
  const notchAvg = [0, 1, 2].map(k => c[`notch[${k}]`] ? avgAir(c[`notch[${k}]`], i => c[`notch[${k}]`][i] > 0) : NaN).filter(v => v > 0);
  const dynMin = P.DYN_NOTCH_MIN ?? 80, dynMax = P.DYN_NOTCH_MAX ?? 600, dynCnt = P.DYN_NOTCH_CNT ?? 0;
  metrics.noise = [];
  let leaks = 0, worstLeak = null, quiet = 0;
  for (let a = 0; a < 3; a++) {
    const raw = psd(c[`gyroRaw[${a}]`], runs, N), filt = psd(c[`gyro[${a}]`], runs, N);
    if (!raw || !filt) continue;
    const pk = peaks(raw, bin, 40, fmax * 0.95, 10, 25), fFloor = median(filt.subarray(Math.ceil(40 / bin), filt.length - 2));
    // nhiễu còn lại sau lọc trên 80 Hz (độ/s RMS)
    let e = 0; for (let k = Math.ceil(80 / bin); k < filt.length; k++) e += Math.pow(10, filt[k] / 10);
    const resid = Math.sqrt(e * 2 / N);
    if (resid < 0.6) quiet++;
    const m = { axis: AX[a], resid: +resid.toFixed(2), peaks: [] };
    // theo ga hay cố định: phổ riêng lúc ga thấp / ga cao (tính 1 lần mỗi trục, chỉ khi có đỉnh)
    const lo = pk.list.length ? psd(c[`gyroRaw[${a}]`], runs, N, s => winThr(s) < thrMed) : null;
    const hi = pk.list.length ? psd(c[`gyroRaw[${a}]`], runs, N, s => winThr(s) >= thrMed) : null;
    for (const q of pk.list) {
      const att = raw[q.k] - filt[q.k], left = filt[q.k] - fFloor;
      const near = d => { if (!d) return null; let best = -1; for (let k = Math.max(2, Math.round(q.k * 0.6)); k < Math.min(d.length - 1, Math.round(q.k * 1.6)); k++) if (best < 0 || d[k] > d[best]) best = k; return best * bin; };
      const fLo = near(lo), fHi = near(hi), fixed = fLo && fHi && Math.abs(fHi - fLo) / q.f < 0.08;
      const covered = notchAvg.some(f => Math.abs(f - q.f) < q.f * 0.12);
      const leak = left > 8 && att < 20 && !isOscF(q.f);
      m.peaks.push({ f: Math.round(q.f), rel: +q.rel.toFixed(0), att: +att.toFixed(0), fixed: !!fixed, covered, leak });
      if (leak) { leaks++; if (!worstLeak || left > worstLeak.left) worstLeak = { a, f: q.f, left, fixed, covered }; }
    }
    metrics.noise.push(m);
  }
  if (worstLeak) {
    const f = Math.round(worstLeak.f), ax = AX[worstLeak.a];
    if (worstLeak.fixed && !worstLeak.covered) {
      find(2, "noise", `Cộng hưởng khung ${f} Hz lọt qua bộ lọc (${ax})`,
        `Đỉnh rung này không đổi theo ga nên không phải motor mà là khung / đế FC / dây. Notch động bám theo motor nên bỏ sót. Đặt notch tĩnh tại ${f} Hz; kiểm tra ốc khung, tay đòn, đế cao su của FC.`);
      // Không dời notch tĩnh đang chặn một đỉnh mạnh khác (tránh đổi qua lại mỗi lần phân tích)
      const nc = P.GYRO_NOTCH_HZ ?? 0, guarding = nc > 0 && metrics.noise.some(m => m.peaks.some(pp => pp.rel >= 18 && Math.abs(pp.f - nc) < nc * 0.15));
      if (guarding && Math.abs(nc - f) > f * 0.1) find(0, "noise", `Giữ notch tĩnh ${nc} Hz`, `Notch tĩnh hiện tại đang chặn đỉnh rung mạnh nhất quanh ${nc} Hz nên không dời sang ${f} Hz. Đỉnh ${f} Hz để notch động xử lý; nếu vẫn lọt, giảm DYN_NOTCH_Q.`);
      else if (!(nc > 0) || Math.abs(nc - f) > f * 0.1) { fix("GYRO_NOTCH_HZ", f, `notch tĩnh cho cộng hưởng khung ${f} Hz`); fix("GYRO_NOTCH_CUT", Math.round(f * 0.7), "dải notch tĩnh"); }
    } else {
      const below = f < dynMin, above = f > dynMax;
      find(2, "noise", `Rung motor ${f} Hz lọt qua bộ lọc (${ax})`,
        below ? `Đỉnh nằm dưới DYN_NOTCH_MIN (${dynMin} Hz) nên notch động không bắt. Hạ DYN_NOTCH_MIN.` :
        above ? `Đỉnh trên DYN_NOTCH_MAX (${dynMax} Hz). Nâng DYN_NOTCH_MAX.` :
        dynCnt < 1 ? "Notch động đang tắt. Bật 2 notch." : `Notch động chưa bám đủ đỉnh này (${dynCnt} notch). Thêm 1 notch hoặc giảm Q để notch rộng hơn. Kiểm tra cánh mẻ / lệch tâm.`);
      if (dynCnt < 1) fix("DYN_NOTCH_CNT", 2, "bật notch động");
      else if (below) fix("DYN_NOTCH_MIN", Math.max(40, r10(f * 0.8)), `đỉnh ${f} Hz dưới dải tìm`);
      else if (above) fix("DYN_NOTCH_MAX", Math.min(800, r10(f * 1.2)), `đỉnh ${f} Hz trên dải tìm`);
      else if (dynCnt < 3) fix("DYN_NOTCH_CNT", dynCnt + 1, `thêm notch cho đỉnh ${f} Hz`);
      else if ((P.DYN_NOTCH_Q ?? 3.5) > 2.5) fix("DYN_NOTCH_Q", +((P.DYN_NOTCH_Q ?? 3.5) * 0.8).toFixed(1), "notch rộng hơn");
    }
  } else if (oscF[0] || oscF[1]) {
    find(1, "noise", "Chưa đánh giá được bộ lọc", "Đỉnh rung lớn nhất trùng tần số máy đang tự dao động. Xử lý dao động trước (giảm D, P), bay lại rồi phân tích phần rung.");
  } else if (quiet === 3 && (P.GYRO_LPF_HZ ?? 120) < 200) {
    find(0, "noise", "Gyro sạch sau lọc", "Nhiễu còn lại sau lọc rất thấp trên cả 3 trục. Có thể nâng tần số lọc gyro để giảm trễ (bay đầm, bám lệnh hơn).");
    fix("GYRO_LPF_HZ", Math.min(200, r10((P.GYRO_LPF_HZ ?? 120) * 1.2)), "gyro sạch: bớt trễ lọc");
  } else find(0, "noise", "Không có đỉnh rung lọt qua bộ lọc", `Các đỉnh rung đều bị lọc ≥ 20 dB hoặc nằm dưới mức nền.`);

  // rung accel (cánh, motor, ốc) — phần trên 20 Hz
  // dải accel: firmware từ 15/10/2026 đặt ±32 g (log cũ ±16 g) — nhận ra qua giá trị lớn nhất có trong phiên
  let aMax = 0;
  for (let a = 0; a < 3; a++) { const col = c[`acc[${a}]`]; if (col) for (let i = 0; i < n; i++) { const v = Math.abs(col[i]); if (v > aMax) aMax = v; } }
  const aRange = aMax > 16.5 ? 32 : 16, aLim = aRange - 0.6;
  let vib = 0, clip = 0;
  const flagClip = P.ACC_HW_LPF != null && !!c.flags;
  for (let a = 0; a < 3; a++) {
    const col = c[`acc[${a}]`]; if (!col) continue;
    const l = lp1(col, 20, hz); let s = 0, k = 0;
    for (const [x, y] of runs) for (let i = x; i < y; i++) { const d = col[i] - l[i]; s += d * d; k++; if (!flagClip && Math.abs(col[i]) > aLim) clip++; }
    vib = Math.max(vib, Math.sqrt(s / Math.max(1, k)));
  }
  // firmware từ 27/10/2026 ghi accel trung bình giữa 2 khung log (không còn thấy đỉnh bão hòa) + cờ 262144 khi accel chạm giới hạn
  if (flagClip) for (const [x, y] of runs) for (let i = x; i < y; i++) if (c.flags[i] & 262144) clip++;
  metrics.vibG = +vib.toFixed(2); metrics.accClip = clip;
  if (clip > airN * 0.001) find(2, "noise", `Accel bị bão hòa (±${aRange} g)`, `Rung quá mạnh làm accel chạm giới hạn ${clip} lần: độ cao, tư thế bị sai. Cân bằng cánh, thay cánh mẻ, kê đệm chống rung cho FC.`);
  else if (vib > 1.5) find(1, "noise", `Rung accel cao (${vib.toFixed(1)} g RMS)`, "Rung lớn làm độ cao và giữ vị trí kém chính xác. Kiểm tra cánh, ốc motor, đệm chống rung FC.");
  if (aRange === 16 && clip > airN * 0.001) find(0, "noise", "Firmware mới đo accel tới ±32 g", "Log này ghi bằng firmware cũ (±16 g). Nạp firmware mới thì accel không còn bị bão hòa vì rung; vẫn nên giảm rung.");
  // gyro chạm ±2000 °/s (cờ 131072 từ firmware 15/10/2026, hoặc giá trị gyro thô)
  let gclip = 0; const gfl = c.flags;
  for (const [x, y] of runs) for (let i = x; i < y; i++) {
    let hit = gfl && (gfl[i] & 131072);
    if (!hit) for (let a = 0; a < 3; a++) { const g = c[`gyroRaw[${a}]`]; if (g && Math.abs(g[i]) > 1990) { hit = true; break; } }
    if (hit) gclip++;
  }
  metrics.gyroClip = gclip;
  if (gclip) find(gclip > hz * 0.05 ? 2 : 1, "noise", "Gyro chạm giới hạn ±2000 °/s", `${gclip} mẫu: lúc đó PID và tư thế đều sai. Giảm rates (lật quá nhanh) hoặc rung cực mạnh làm gyro bão hòa.`);

  // ===== 2. D-term & dao động =====
  const dHf = [], pRms = [];
  for (let a = 0; a < 2; a++) {
    const D = c[`D[${a}]`], Pp = c[`P[${a}]`]; if (!D || !Pp) continue;
    const l = lp1(D, 30, hz); let s = 0, sp = 0, k = 0;
    for (const [x, y] of runs) for (let i = x; i < y; i++) { const d = D[i] - l[i]; s += d * d; sp += Pp[i] * Pp[i]; k++; }
    dHf[a] = Math.sqrt(s / k); pRms[a] = Math.sqrt(sp / k);
  }
  metrics.dNoise = dHf.map(v => +v.toFixed(3));
  const dWorst = Math.max(...dHf.filter(v => v != null), 0);
  const dLoud = dWorst > 0.025;
  if (dLoud) {
    find(dWorst > 0.05 ? 2 : 1, "noise", `D-term ồn (${(dWorst * 100).toFixed(1)}% ga RMS)`,
      "Phần cao tần của D đẩy thẳng ra motor: motor nóng, rung, có thể gây dao động. Hạ lọc D-term; nếu đã thấp thì giảm D.");
    const dl = P.DTERM_LPF_HZ ?? 75;
    if (dl > 55) fix("DTERM_LPF_HZ", Math.max(50, r10(dl * 0.85)), "D-term ồn");
    else for (let a = 0; a < 2; a++) fix(`RATE_${PK[a]}_D`, Math.round((P[`RATE_${PK[a]}_D`] ?? 30) * 0.85), "D-term ồn, lọc D đã thấp");
  }
  // ===== 3. Đáp ứng bước =====
  metrics.step = [];
  for (let a = 0; a < 3; a++) {
    const r = stepResp(c[`setpoint[${a}]`], c[`gyro[${a}]`], runs, hz);
    metrics.step.push({ axis: AX[a], ...r });
    if (r.segs < 3) { if (a < 2) find(0, "step", `${AX[a]}: chưa đủ cú gạt cần`, "Cần vài cú gạt cần dứt khoát (> 20 °/s) để đo đáp ứng bước. Bay vài cú lắc / lật từng trục."); continue; }
    // Phép đo chỉ tin được khi máy không tự dao động và kết quả trong khoảng hợp lý
    const valid = !oscF[a] && r.peak > 0.5 && r.peak < 2 && r.steady > 0.6 && r.steady < 1.4 && (r.t50 ?? 0) >= 0.002;
    metrics.step[a].valid = valid;
    if (!valid) { find(0, "step", `${AX[a]}: đáp ứng bước chưa đo được`, oscF[a] ? "Máy đang tự dao động nên phép đo đáp ứng bước không có nghĩa. Xử lý dao động trước." : `Kết quả bất thường (đỉnh ${r.peak.toFixed(2)}, ổn định ${r.steady.toFixed(2)}) — thường do rung lớn hoặc ít cú gạt cần rõ ràng.`); continue; }
    const ov = r.peak - 1, t50 = (r.t50 ?? 0.5) * 1000, k = `RATE_${PK[a]}`, Pv = P[`${k}_P`], Iv = P[`${k}_I`], Dv = P[`${k}_D`], Fv = P[`${k}_F`];
    const slowMs = a < 2 ? 32 : 60;
    const txt = `đỉnh ${r.peak.toFixed(2)}, lên 50 % sau ${t50.toFixed(0)} ms, ổn định ${r.steady.toFixed(2)}${r.ring ? `, ${r.ring} lần dao động sau đỉnh` : ""} (${r.segs} đoạn).`;
    if (ov > 0.2) {
      find(ov > 0.35 ? 2 : 1, "step", `${AX[a]} vọt lố ${(ov * 100).toFixed(0)} %`, `Đáp ứng bước: ${txt} Giảm P${!dLoud && a < 2 ? " hoặc tăng D" : ""}.`);
      if (Pv != null) fix(`${k}_P`, Math.round(Pv * (ov > 0.35 ? 0.85 : 0.9)), `vọt lố ${(ov * 100).toFixed(0)} %`);
      if (!dLoud && a < 2 && Dv != null && r.ring >= 1) fix(`${k}_D`, Math.round(Dv * 1.1), "vọt lố kèm dao động, D còn dư địa");
    } else if (r.ring >= 2 && a < 2) {
      find(1, "step", `${AX[a]} lăn tăn sau khi đổi hướng`, `Đáp ứng bước: ${txt} ${dLoud ? "D đang ồn nên giảm P" : "Tăng D một chút để dập"}.`);
      if (dLoud) { if (Pv != null) fix(`${k}_P`, Math.round(Pv * 0.92), "dao động sau đỉnh"); }
      else if (Dv != null) fix(`${k}_D`, Math.round(Dv * 1.1), "dao động sau đỉnh");
    } else if (ov < 0.03 && t50 > slowMs) {
      find(1, "step", `${AX[a]} bám lệnh chậm`, `Đáp ứng bước: ${txt} Tăng P${Fv != null ? " và feedforward" : ""}.`);
      if (Pv != null) fix(`${k}_P`, Math.round(Pv * 1.1), `lên chậm (${t50.toFixed(0)} ms)`);
      if (Fv != null) fix(`${k}_F`, Math.round(Fv * 1.15), "bám lệnh nhanh hơn");
    } else find(0, "step", `${AX[a]} tốt`, `Đáp ứng bước: ${txt}`);
    if (r.steady < 0.9 && Iv != null) { find(1, "step", `${AX[a]} không bám hết lệnh`, `Mức ổn định ${r.steady.toFixed(2)} < 0,9: phần I yếu.`); fix(`${k}_I`, Math.round(Iv * 1.15), `ổn định ${r.steady.toFixed(2)}`); }
  }

  // ===== 3b. Trễ 50 % đến từ đâu: bộ lọc gyro + ESC (tính từ tham số) và phần còn lại (motor / cánh / P) =====
  {
    const nz = [0, 1, 2].map(i => { const col = c[`notch[${i}]`]; if (!col) return 0; const v = []; for (const [x, y] of runs) for (let j = x; j < y; j += 64) if (col[j] > 0) v.push(col[j]); return v.length ? median(v) : 0; });
    const fMs = filterDelayMs(P, nz), proto = Math.round(P.ESC_PROTO ?? 2), eMs = ESC_MS[proto] ?? 0.5, loopMs = 1000 / (L.odr || 3200);
    const st = metrics.step.filter((x, i) => i < 2 && x.valid && x.t50);
    metrics.latency = { filterMs: +fMs.toFixed(1), escMs: eMs, loopMs: +loopMs.toFixed(2), t50: st.map(x => Math.round(x.t50 * 1000)) };
    if (st.length) {
      const t50 = Math.max(...st.map(x => x.t50 * 1000)), rest = Math.max(0, t50 - fMs - eMs - loopMs);
      const parts = `bộ lọc gyro ~${fMs.toFixed(1)} ms, ESC ${ESC_N[proto] ?? "?"} ~${eMs} ms, vòng lặp ${loopMs.toFixed(1)} ms, còn lại ~${rest.toFixed(0)} ms là motor + cánh tăng tốc (và độ lớn P)`;
      if (fMs > 6 || fMs > 0.25 * t50) {
        const quiet = (metrics.noise || []).every(n => (n.resid ?? 0) < 3);
        find(1, "step", `Bộ lọc gyro chiếm ${(fMs / t50 * 100).toFixed(0)} % độ trễ 50 % (${t50.toFixed(0)} ms)`, `Phân tích: ${parts}. ${quiet ? "Gyro sau lọc đã sạch nên có thể nâng GYRO_LPF_HZ / bớt notch động để bám lệnh nhanh hơn." : "Nhưng nhiễu còn cao: giảm rung cơ khí trước rồi mới nới bộ lọc."}`);
        if (quiet && (P.GYRO_LPF_HZ ?? 120) < 200) fix("GYRO_LPF_HZ", Math.min(200, r10((P.GYRO_LPF_HZ ?? 120) * 1.25)), `bộ lọc gyro trễ ${fMs.toFixed(1)} ms`);
        if (quiet && (P.DYN_NOTCH_CNT ?? 0) > 2) fix("DYN_NOTCH_CNT", 2, "bớt 1 notch động: giảm trễ");
      } else find(0, "step", `Trễ 50 %: ${t50.toFixed(0)} ms`, `Phân tích: ${parts}.`);
    }
    if (proto === 0) find(1, "step", "ESC chạy PWM 400 Hz", "Mỗi lệnh motor trễ trung bình ~2,5 ms, và nhiều ESC chỉ nhận PWM còn tự lọc tín hiệu thêm vài ms — phần trễ này PID không bù được. Nếu ESC hỗ trợ, đổi ESC_PROTO sang DShot300 (hoặc OneShot125); ESC chỉ nhận PWM thì dùng PWM đồng bộ (4).");
    // Đáp ứng theo mức ga: tách đoạn ga thấp / cao để biết chậm ở đâu
    const thr = c.throttle;
    if (thr) {
      const tv = []; for (const [x, y] of runs) for (let i = x; i < y; i += 32) tv.push(thr[i]);
      const srt = Float64Array.from(tv).sort(), q = f => srt.length ? srt[Math.min(srt.length - 1, Math.floor(f * srt.length))] : 0;
      const hov = q(0.5), tLo = q(0.33), tHi = q(0.67), seg = Math.round(hz * 0.3), split = tHi - tLo > 0.08;
      const lowR = split ? subRuns(runs, i => thr[i] <= tLo, seg) : [], highR = split ? subRuns(runs, i => thr[i] >= tHi, seg) : [];
      const band = rs2 => [0, 1].map(a => { const r = stepResp(c[`setpoint[${a}]`], c[`gyro[${a}]`], rs2, hz); return r.segs >= 3 && r.t50 && r.peak < 2 && r.steady > 0.6 && r.steady < 1.4 ? r.t50 * 1000 : null; });
      const lo = band(lowR), hi = band(highR);
      metrics.latency.byThrottle = { hover: +hov.toFixed(2), lowThr: +tLo.toFixed(2), highThr: +tHi.toFixed(2), low: lo.map(v => v && Math.round(v)), high: hi.map(v => v && Math.round(v)) };
      for (let a = 0; a < 2; a++) {
        if (lo[a] && hi[a] && lo[a] > hi[a] * 1.4 && lo[a] - hi[a] > 8) {
          const e = P.MOT_THST_EXPO ?? 0;
          find(1, "step", `${AX[a]} chậm ở ga thấp (${lo[a].toFixed(0)} ms so với ${hi[a].toFixed(0)} ms ở ga cao)`, `Lực đẩy ~ ga²: cùng lệnh PID ở ga thấp tạo ít mô-men hơn. ${e < 0.02 ? "MOT_THST_EXPO đang = 0 nên THR_LIN_PID chưa có tác dụng — đặt ~0,5 (cánh thường 0,4–0,7)." : (P.THR_LIN_PID ?? 1) < 0.5 ? "Bật THR_LIN_PID." : "Tăng MOT_THST_EXPO thêm ~0,1."}`);
          if (e < 0.02) fix("MOT_THST_EXPO", 0.5, "đáp ứng chậm ở ga thấp");
          else if ((P.THR_LIN_PID ?? 1) < 0.5) fix("THR_LIN_PID", 1, "đáp ứng chậm ở ga thấp");
          else fix("MOT_THST_EXPO", +Math.min(0.9, e + 0.1).toFixed(2), "đáp ứng chậm ở ga thấp");
        } else if (lo[a] && hi[a] && hi[a] > lo[a] * 1.4 && hi[a] - lo[a] > 8) {
          find(1, "step", `${AX[a]} chậm ở ga cao (${hi[a].toFixed(0)} ms so với ${lo[a].toFixed(0)} ms ở ga thấp)`, (P.TPA_MODE ?? 1) < 0.5 ? "TPA đang giảm cả P khi ga cao: chuyển TPA_MODE = 1 (chỉ giảm D) hoặc giảm TPA_RATE." : "Ở ga cao motor gần bão hòa (ít dư địa) hoặc pin sụt áp. Xem mục mixer bão hòa / pin.");
          if ((P.TPA_MODE ?? 1) < 0.5) fix("TPA_MODE", 1, "chậm ở ga cao do TPA giảm P");
        }
      }
    }
  }

  // ===== 4. Động cơ =====
  const fl = c.flags;
  let sat = 0, top = 0; const mmax = (P.MOT_MAX ?? 1) - 0.01;
  for (const [x, y] of runs) for (let i = x; i < y; i++) {
    if (fl && fl[i] & 4096) sat++;
    for (let m = 0; m < 4; m++) if (c[`motor[${m}]`] && c[`motor[${m}]`][i] >= mmax) { top++; break; }
  }
  const satPct = sat / airN * 100, topPct = top / airN * 100;
  metrics.satPct = +satPct.toFixed(2); metrics.topPct = +topPct.toFixed(2);
  if (satPct > 5) find(2, "motor", `Mixer bão hòa ${satPct.toFixed(1)} % thời gian bay`, "Lệnh PID vượt khả năng motor: máy mất kiểm soát lúc đánh lái mạnh. Giảm rates / PID, hoặc máy thiếu lực (pin yếu, cánh nhỏ, nặng).");
  else if (satPct > 1) find(1, "motor", `Mixer bão hòa ${satPct.toFixed(1)} % thời gian bay`, "Thỉnh thoảng hết dư địa điều khiển (thường lúc lật nhanh hoặc ga tối đa). Chấp nhận được nếu chỉ khi bay mạnh.");
  // máy treo ổn định: cần gần giữa, ít xoay
  const sp0 = c["setpoint[0]"], sp1 = c["setpoint[1]"], sp2 = c["setpoint[2]"], vz = c.vz;
  const steady = i => Math.abs(sp0[i]) < 25 && Math.abs(sp1[i]) < 25 && Math.abs(sp2[i]) < 25 && (!vz || Math.abs(vz[i]) < 0.4);
  const mAvg = [0, 1, 2, 3].map(m => c[`motor[${m}]`] ? avgAir(c[`motor[${m}]`], steady) : NaN);
  const hov = avgAir(thr, steady);
  metrics.motorAvg = mAvg.map(v => +v.toFixed(3)); metrics.hover = +hov.toFixed(3);
  if (mAvg.every(v => v > 0.05)) {
    const S = mAvg[0] + mAvg[1] + mAvg[2] + mAvg[3];
    const fb = (mAvg[0] + mAvg[1] - mAvg[2] - mAvg[3]) / S, lr = (mAvg[0] + mAvg[3] - mAvg[1] - mAvg[2]) / S;
    let yw = (mAvg[0] + mAvg[2] - mAvg[1] - mAvg[3]) / S; if ((P.MOT_YAW_REV ?? 0) > 0.5) yw = -yw;
    metrics.balance = { fb: +fb.toFixed(3), lr: +lr.toFixed(3), yaw: +yw.toFixed(3) };
    if (Math.abs(fb) > 0.04) find(1, "motor", `Trọng tâm lệch về ${fb > 0 ? "trước" : "sau"}`, `Motor ${fb > 0 ? "trước (M1, M2)" : "sau (M3, M4)"} phải chạy mạnh hơn ${(Math.abs(fb) * 200).toFixed(0)} % khi treo. Dời pin về ${fb > 0 ? "sau" : "trước"} cho cân.`);
    if (Math.abs(lr) > 0.04) find(1, "motor", `Trọng tâm lệch sang ${lr > 0 ? "trái" : "phải"}`, `Motor bên ${lr > 0 ? "trái (M1, M4)" : "phải (M2, M3)"} chạy mạnh hơn ${(Math.abs(lr) * 200).toFixed(0)} %. Dời pin / GPS / camera sang ${lr > 0 ? "phải" : "trái"}.`);
    if (Math.abs(yw) > 0.05) find(1, "motor", "Mất cân bằng yaw khi treo", `Cặp motor ${yw > 0 ? "quay ngược kim (M1, M3)" : "quay thuận kim (M2, M4)"} phải chạy mạnh hơn ${(Math.abs(yw) * 200).toFixed(0)} % để giữ hướng: motor bị xoắn lệch trên tay đòn, cánh khác loại, hoặc 1 motor yếu. Chỉnh thẳng motor, dùng cánh cùng lô.`);
    const dev = mAvg.map(v => (v - S / 4) / (S / 4)), wi = dev.reduce((b, v, i) => Math.abs(v) > Math.abs(dev[b]) ? i : b, 0);
    if (Math.abs(dev[wi]) > 0.12 && Math.abs(fb) < 0.04 && Math.abs(lr) < 0.04) find(1, "motor", `M${wi + 1} chạy lệch ${(dev[wi] * 100).toFixed(0)} % so với trung bình`, `Riêng M${wi + 1} ${dev[wi] > 0 ? "phải chạy mạnh hơn: motor / cánh / ESC đó yếu" : "chạy nhẹ hơn: motor đối diện yếu hoặc cánh M" + (wi + 1) + " mạnh hơn"}. Đổi cánh, kiểm tra ổ bi motor.`);
  }
  if (hov > 0.62) find(1, "motor", `Ga treo cao (${(hov * 100).toFixed(0)} %)`, "Máy nặng so với lực đẩy: ít dư địa để giữ thăng bằng khi gió / pin yếu. Giảm tải hoặc dùng cánh / motor lớn hơn.");
  if (hov > 0.1 && P.ALT_HOVER != null && (P.ALT_HOVER_LRN ?? 1) < 0.5 && Math.abs(P.ALT_HOVER - hov) > 0.04) fix("ALT_HOVER", +hov.toFixed(3), `ga treo đo được ${(hov * 100).toFixed(0)} %`);
  // I-term chạm giới hạn
  const iMax = P.PID_I_MAX ?? 0.3; let iSat = 0;
  for (const [x, y] of runs) for (let i = x; i < y; i++) for (let a = 0; a < 2; a++) if (c[`I[${a}]`] && Math.abs(c[`I[${a}]`][i]) > iMax * 0.9) { iSat++; break; }
  if (iSat > airN * 0.02) find(1, "motor", "Phần I chạm giới hạn", `${(iSat / airN * 100).toFixed(0)} % thời gian I gần PID_I_MAX: máy lệch trọng tâm nhiều, motor yếu, hoặc gió mạnh liên tục.`);

  // ===== 5. Pin =====
  const vb = c.vbat;
  if (vb) {
    let vmin = Infinity, vmax = 0;
    for (const [x, y] of runs) for (let i = x; i < y; i++) { if (vb[i] < vmin) vmin = vb[i]; if (vb[i] > vmax) vmax = vb[i]; }
    // số cell: tham số, hoặc số nhỏ nhất để điện áp cao nhất ≤ 4,35 V/cell (pin đã xả vẫn đếm đúng)
    let cells = (P.BATT_CELLS ?? 0) > 0 ? P.BATT_CELLS : 1; if (!((P.BATT_CELLS ?? 0) > 0)) while (vmax / cells > 4.35 && cells < 12) cells++;
    // sụt áp theo ga: hồi quy điện áp theo ga trong từng cửa sổ 2 s (tách khỏi xả dài hạn)
    let sxy = 0, sxx = 0; const W = Math.round(2 * hz);
    for (const [x, y] of runs) for (let s = x; s + W <= y; s += W) {
      let mt = 0, mv = 0; for (let i = s; i < s + W; i += 4) { mt += thr[i]; mv += vb[i]; } mt /= W / 4; mv /= W / 4;
      for (let i = s; i < s + W; i += 4) { const dt = thr[i] - mt; sxx += dt * dt; sxy += dt * (vb[i] - mv); }
    }
    const sag = sxx > 1e-3 ? Math.max(0, -sxy / sxx * 0.5 / cells) : 0;      // V/cell khi ga tăng 50 %
    metrics.batt = { cells, vminCell: +(vmin / cells).toFixed(2), sagCell50: +sag.toFixed(3) };
    const bad = vmin / cells < 3.3 || sag > 0.35;
    if (vmin / cells < 3.3) find(2, "power", `Pin xuống ${(vmin / cells).toFixed(2)} V/cell khi bay`, "Xả quá sâu làm pin phồng, giảm tuổi thọ, và motor yếu đi đột ngột. Hạ cánh sớm hơn (BATT_WARN / BATT_CRIT cao hơn).");
    if (sag > 0.35) find(1, "power", `Pin sụt mạnh khi tăng ga (${sag.toFixed(2)} V/cell khi +50 % ga)`, "Nội trở pin cao (pin cũ, C thấp, hoặc dây / jack lỏng). Lực đẩy giảm khi cần nhất.");
    if (!bad) find(0, "power", "Pin ổn", `Thấp nhất ${(vmin / cells).toFixed(2)} V/cell, sụt ${sag.toFixed(2)} V/cell khi tăng 50 % ga.`);
  }

  // ===== 6. CPU (vòng rate) =====
  const lu = c.loopUs;
  if (lu) {
    let s = 0, mx = 0, over = 0, k = 0;
    for (const [x, y] of runs) for (let i = x; i < y; i++) { const v = lu[i]; s += v; k++; if (v > mx) mx = v; if (v > budget) over++; }
    metrics.loop = { mean: +(s / k).toFixed(0), max: mx, overPct: +(over / k * 100).toFixed(2), budget: Math.round(budget) };
    if (s / k > budget * 0.8 || over > k * 0.02) find(2, "cpu", "Vòng rate quá tải", `Trung bình ${(s / k).toFixed(0)} µs / ngân sách ${budget.toFixed(0)} µs, ${(over / k * 100).toFixed(1)} % vòng vượt ngân sách (max ${mx} µs). Nạp firmware mới nhất (vòng rate chạy trong IRAM) hoặc đặt IMU_ODR = 1,6 kHz.`);
    else if (mx > budget) find(1, "cpu", "Vòng rate thỉnh thoảng bị giật", `Trung bình ${(s / k).toFixed(0)} µs nhưng có vòng tới ${mx} µs (> ${budget.toFixed(0)} µs).`);
    else find(0, "cpu", "Vòng rate đủ nhanh", `Trung bình ${(s / k).toFixed(0)} µs, lớn nhất ${mx} µs / ngân sách ${budget.toFixed(0)} µs.`);
  }

  // ===== 7. Theo chế độ bay: vòng góc, giữ độ cao, giữ vị trí / điều hướng =====
  modeDiag(c, hz, runs, P, find, fix, metrics);
  // ===== 8. Cảm biến phụ: rung vào bộ ước lượng, laser, optical flow, GPS, la bàn =====
  sensorDiag(c, hz, runs, P, find, fix, metrics);

  const order = { 2: 0, 1: 1, 0: 2 };
  F.sort((a, b) => order[a.sev] - order[b.sev]);
  return { airS, areas, findings: F, fixes: [...fixes.values()], metrics, ms: Date.now() - t0 };
}

// Worker: giữ cột của phiên gần nhất (key) để đổi đoạn chọn không phải gửi lại cả log.
// Nhận cột thô Int32 + hệ số chia, tự đổi sang Float32 ở đây (không tốn thời gian luồng giao diện).
if (typeof WorkerGlobalScope !== "undefined" && typeof module === "undefined") {
  let key = null, cols = null;
  self.onmessage = e => {
    const d = e.data;
    try {
      if (d.raw) { cols = toCols(d.raw, d.sc); key = d.key; }
      if (d.key !== key || !cols) { self.postMessage({ id: d.id, ok: false, need: true }); return; }
      self.postMessage({ id: d.id, ok: true, r: analyze({ ...d.L, cols }) });
    } catch (err) { self.postMessage({ id: d.id, ok: false, err: String(err && err.stack || err) }); }
  };
}
function toCols(raw, sc) {
  const o = {};
  for (const k in raw) { const a = raw[k], m = 1 / sc[k], f = new Float32Array(a.length); for (let i = 0; i < a.length; i++) f[i] = a[i] * m; o[k] = f; }
  return o;
}
if (typeof module !== "undefined") module.exports = { analyze, toCols, fft, plan, psd, stepResp, atIdentify, atDesign, atLoopEval };
