// Blackbox: giải mã, FFT, phân tích (Web Worker), đồ thị, phổ, đáp ứng bước, tải log
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
/* ======================= BLACKBOX ======================= */
// ---- giải mã ESPBB1 (khớp src/blackbox.cpp) ----
function bbParse(buf) {
  const u8 = new Uint8Array(buf);
  const nl1 = u8.indexOf(10), nl2 = u8.indexOf(10, nl1 + 1);
  const magic = new TextDecoder().decode(u8.subarray(0, Math.max(0, nl1)));
  if (magic !== "ESPBB1" || nl2 < 0) throw new Error("Không phải file blackbox ESPBB1");
  const hdr = JSON.parse(new TextDecoder().decode(u8.subarray(nl1 + 1, nl2)));
  const NF = hdr.fields.length, pred = hdr.fields.map(f => f.p), BMB = (NF + 7) >> 3;
  let p = nl2 + 1, end = u8.length;
  // Log flash: ranh giới từng bản ghi (bản lưu dở do rút pin bị cắt giữa khung — không được ăn sang bản sau)
  const segs = [];
  if (Array.isArray(hdr.recs)) { let q = p; for (const n of hdr.recs) { segs.push([q, Math.min(q + n, u8.length)]); q += n; } }
  else segs.push([p, u8.length]);
  const rv = () => { let r = 0, m = 1, b; do { if (p >= end) throw 0; b = u8[p++]; r += (b & 127) * m; m *= 128; } while (b & 128); return r; };
  const zz = r => { r = r >>> 0; return (r >>> 1) ^ -(r & 1); };
  const sessions = [];
  let cur = null, synced = false;
  const prev1 = new Int32Array(NF), prev2 = new Int32Array(NF), v = new Int32Array(NF);
  const newSess = (params, odr, div) => { cur = { params, odr, div, n: 0, cap: 4096, cols: Array.from({ length: NF }, () => new Int32Array(4096)) }; sessions.push(cur); synced = false; };
  const push = () => {
    if (cur.n >= cur.cap) { cur.cap *= 2; cur.cols = cur.cols.map(c => { const d = new Int32Array(cur.cap); d.set(c); return d; }); }
    for (let i = 0; i < NF; i++) cur.cols[i][cur.n] = v[i];
    cur.n++;
  };
  for (const [s0, s1] of segs) {
  p = s0; end = s1; cur = null; synced = false;
  try {
    while (p < end) {
      const t = u8[p++];
      if (t === 83) {          // 'S'
        const odr = rv(), div = rv(), n = rv();
        const dv = new DataView(u8.buffer, u8.byteOffset + p, n * 4), params = {};
        for (let i = 0; i < n; i++) if (hdr.params[i]) params[hdr.params[i]] = +dv.getFloat32(i * 4, true).toPrecision(6);
        p += n * 4;
        newSess(params, odr, div);
      } else if (t === 75) {   // 'K'
        for (let i = 0; i < NF; i++) v[i] = zz(rv());
        if (!cur) newSess(null, 0, 0);
        prev1.set(v); prev2.set(v); synced = true; push();
      } else if (t === 80) {   // 'P'
        for (let i = 0; i < NF; i++) v[i] = ((pred[i] ? (2 * prev1[i] - prev2[i]) | 0 : prev1[i]) + zz(rv())) | 0;
        if (synced && cur) { prev2.set(prev1); prev1.set(v); push(); }
      } else if (t === 81) {   // 'Q': bitmap trường có sai khác + varint của các trường đó
        if (p + BMB > end) throw 0;
        const b0 = p; p += BMB;
        for (let i = 0; i < NF; i++) {
          const pr = pred[i] ? (2 * prev1[i] - prev2[i]) | 0 : prev1[i];
          v[i] = (u8[b0 + (i >> 3)] >> (i & 7)) & 1 ? (pr + zz(rv())) | 0 : pr;
        }
        if (synced && cur) { prev2.set(prev1); prev1.set(v); push(); }
      } else if (t === 69) { cur = null; synced = false; }   // 'E'
      else synced = false;
    }
  } catch (e) { if (e !== 0) throw e; }    // khung cuối bị cắt
  }
  sessions.forEach(s => { s.cols = s.cols.map(c => c.subarray(0, s.n)); delete s.cap; });
  // Nối phiên bị tách khi lưu flash (phần cuối chuyến lưu trước thành bản ghi riêng, có khung 'S' dựng lại):
  // cùng tham số, thời gian nối tiếp (khoảng cách < 3 chu kỳ log) -> một phiên.
  const merged = [];
  for (const s of sessions) {
    if (!s.n) continue;
    const a = merged[merged.length - 1];
    if (a && a.n > 1 && a.odr === s.odr && a.div === s.div && JSON.stringify(a.params) === JSON.stringify(s.params)) {
      const tc = a.cols[0], per = ((tc[a.n - 1] - tc[0]) >>> 0) / (a.n - 1), gap = (s.cols[0][0] - tc[a.n - 1]) >>> 0;
      if (gap > 0 && gap < 3 * per + 200) {
        a.cols = a.cols.map((c, i) => { const d = new Int32Array(a.n + s.n); d.set(c); d.set(s.cols[i], a.n); return d; });
        a.n += s.n; continue;
      }
    }
    merged.push(s);
  }
  return bbPrepare({ hdr, sessions: merged.filter(s => s.n > 20) });
}
// Thêm chỉ số trường, trục thời gian (s), tần số log thực
function bbPrepare(log) {
  const idx = {}; log.hdr.fields.forEach((f, i) => idx[f.n] = i); log.idx = idx;
  log.sessions.forEach(s => {
    const tc = s.cols[idx.time], t = new Float64Array(s.n), t0 = tc[0];
    for (let i = 0; i < s.n; i++) t[i] = ((tc[i] - t0) >>> 0) / 1e6;
    s.t = t; s.dur = t[s.n - 1];
    s.hz = s.n > 1 ? (s.n - 1) / s.dur : 1;
  });
  return log;
}

// ---- FFT phức radix-2 tại chỗ ----
function fftC(re, im, inv) {
  const n = re.length;
  for (let i = 1, j = 0; i < n; i++) { let b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; } }
  for (let len = 2; len <= n; len <<= 1) {
    const a = (inv ? 2 : -2) * Math.PI / len, wr = Math.cos(a), wi = Math.sin(a);
    for (let i = 0; i < n; i += len) {
      let cr = 1, ci = 0;
      for (let j = 0; j < len / 2; j++) {
        const u = i + j, v = u + len / 2, tr = re[v] * cr - im[v] * ci, ti = re[v] * ci + im[v] * cr;
        re[v] = re[u] - tr; im[v] = im[u] - ti; re[u] += tr; im[u] += ti;
        const nr = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = nr;
      }
    }
  }
  if (inv) for (let i = 0; i < n; i++) { re[i] /= n; im[i] /= n; }
}
const hann = n => Float64Array.from({ length: n }, (_, i) => 0.5 - 0.5 * Math.cos(2 * Math.PI * i / (n - 1)));

const BB = { log: null, raw: null, name: "", si: 0, a0: 0, a1: 1, ax: 0, tr: "Gyro & SP", spec: "Phổ", dirty: false, drag: null, hover: null };
const BB_TR = {
  "Gyro & SP": a => [[`setpoint[${a}]`, "Setpoint", "--s4"], [`gyroRaw[${a}]`, "Gyro thô", "--line"], [`gyro[${a}]`, "Gyro lọc", "--s3"]],
  "PID": a => [[`P[${a}]`, "P", "--s1"], [`I[${a}]`, "I", "--s2"], [`D[${a}]`, "D", "--s3"], [`F[${a}]`, "FF", "--s4"]],
  "Động cơ": () => [["motor[0]", "M1", "--s1"], ["motor[1]", "M2", "--s2"], ["motor[2]", "M3", "--s3"], ["motor[3]", "M4", "--s4"], ["throttle", "Ga", "--mute"]],
  "Độ cao": () => [["alt", "Ước lượng", "--s3"], ["altTarget", "Mục tiêu", "--s4"], ["baroAlt", "Baro thô", "--line"], ["gpsAlt", "GPS", "--s1"], ["vz", "Vận tốc đứng", "--s2"]],
  "Baro & nhiệt": () => [["baroAlt", "Baro thô m", "--s3"], ["baroT", "Nhiệt baro °C", "--s1"], ["throttle", "Ga", "--mute"], ["rcThr", "Cần ga", "--s4"]],
  "Tư thế": () => [["roll", "Roll", "--s1"], ["pitch", "Pitch", "--s2"]],
  "Notch động": () => [["notch[0]", "Notch 1", "--s1"], ["notch[1]", "Notch 2", "--s2"], ["notch[2]", "Notch 3", "--s3"]],
  "Gia tốc": () => [["acc[0]", "X", "--s1"], ["acc[1]", "Y", "--s2"], ["acc[2]", "Z", "--s3"]],
  "Vị trí": () => [["posN", "Bắc", "--s1"], ["posE", "Đông", "--s2"]],
  "Pin & CPU": () => [["vbat", "Pin V", "--s4"], ["loopUs", "Vòng rate µs", "--s3"]],
  "Laser & flow": () => [["rfAgl", "Laser cách đất", "--s3"], ["altCtrl", "Độ cao AltHold dùng", "--s4"], ["flowVx", "Flow tiến m/s", "--s1"], ["flowVy", "Flow phải m/s", "--s2"]],
  "La bàn": () => [["mag[0]", "X G", "--s1"], ["mag[1]", "Y G", "--s2"], ["mag[2]", "Z G", "--s3"], ["throttle", "Ga", "--mute"]],
  "Vận tốc": () => [["velN", "Ước lượng Bắc", "--s1"], ["gpsVn", "GPS Bắc", "--s3"], ["velE", "Ước lượng Đông", "--s2"], ["gpsVe", "GPS Đông", "--s4"]],
};
$("#bbAx").innerHTML = ["Roll", "Pitch", "Yaw"].map((n, i) => `<button class="chip${i ? "" : " act"}" data-bax="${i}">${n}</button>`).join("");
$("#bbTr").innerHTML = Object.keys(BB_TR).map(k => `<button class="chip${k === BB.tr ? " act" : ""}" data-btr="${k}">${k}</button>`).join("");
$("#bbSpecMode").innerHTML = ["Phổ", "Theo ga"].map(k => `<button class="chip${k === BB.spec ? " act" : ""}" data-bsm="${k}">${k}</button>`).join("");
$("#bbAx").onclick = e => { const b = e.target.closest("[data-bax]"); if (!b) return; BB.ax = +b.dataset.bax; $$("#bbAx .chip").forEach(x => x.classList.toggle("act", x === b)); BB.cache = null; BB.dirty = true; };
$("#bbTr").onclick = e => { const b = e.target.closest("[data-btr]"); if (!b) return; BB.tr = b.dataset.btr; $$("#bbTr .chip").forEach(x => x.classList.toggle("act", x === b)); BB.dirty = true; };
$("#bbSpecMode").onclick = e => { const b = e.target.closest("[data-bsm]"); if (!b) return; BB.spec = b.dataset.bsm; $$("#bbSpecMode .chip").forEach(x => x.classList.toggle("act", x === b)); BB.cache = null; BB.dirty = true; };
$("#bbSess").onclick = e => { const b = e.target.closest("[data-bs]"); if (!b) return; bbSelect(+b.dataset.bs); };

function bbCol(s, name) { const i = BB.log.idx[name]; return i == null ? null : s.cols[i]; }
function bbScale(name) { const i = BB.log.idx[name]; return i == null ? 1 : BB.log.hdr.fields[i].s; }
function bbVal(s, name, i) { const c = bbCol(s, name); return c ? c[i] / bbScale(name) : NaN; }
function bbRange(s) { const n = s.n; return [Math.max(0, Math.floor(BB.a0 * n)), Math.min(n, Math.ceil(BB.a1 * n))]; }

function bbLoad(buf, name) {
  let log;
  try { log = bbParse(buf); } catch (e) { toast("Không đọc được log: " + e.message, 2); return; }
  if (!log.sessions.length) { toast("Log không có phiên bay nào đủ dài", 1); return; }
  BB.log = log; BB.raw = buf; BB.name = name;
  $("#bbDl").disabled = !buf;
  $("#bbLoadTxt").textContent = `${name} · ${(buf ? buf.byteLength / 1024 : 0).toFixed(0)} KB · ${log.hdr.fw || ""} · ${log.sessions.length} phiên`;
  // thời gian đang bay của từng phiên (cờ airborne) — phiên chỉ ARM trên đất thì ghi rõ, không chọn mặc định
  const fi = log.idx.flags;
  log.sessions.forEach(s => { const f = fi != null ? s.cols[fi] : null; let k = 0; if (f) for (let i = 0; i < s.n; i++) if (f[i] & 128) k++; s.airS = k / s.hz; });
  $("#bbSess").innerHTML = log.sessions.map((s, i) => `<button class="chip" data-bs="${i}" title="${fx(s.airS, 1)} s đang bay">Phiên ${i + 1} · ${fx(s.dur, 1)} s${s.airS < 1 ? " · không bay" : ""}${s.params ? "" : " · thiếu tham số"}</button>`).join("");
  $("#bbView").hidden = false;
  let pick = log.sessions.length - 1;
  for (let i = log.sessions.length - 1; i >= 0; i--) if (log.sessions[i].airS >= 4) { pick = i; break; }
  bbSelect(pick);
}
function bbSelect(i) {
  BB.si = i; BB.a0 = 0; BB.a1 = 1; BB.cache = null;
  $$("#bbSess .chip").forEach((x, k) => x.classList.toggle("act", k === i));
  const s = BB.log.sessions[i];
  // tóm tắt
  let mSat = 0, vMin = Infinity, lMax = 0, lSum = 0, thrAir = 0;
  const fl = bbCol(s, "flags"), vb = bbCol(s, "vbat"), lu = bbCol(s, "loopUs"), th = bbCol(s, "throttle");
  for (let k = 0; k < s.n; k++) {
    if (fl && fl[k] & 4096) mSat++;
    if (vb && vb[k] > 100) vMin = Math.min(vMin, vb[k] / 100);
    if (lu) { lMax = Math.max(lMax, lu[k]); lSum += lu[k]; }
    if (th && th[k] > 250) thrAir++;
  }
  const P = s.params || {}, pr = (a, b, c, d, e) => [a, b, c, d, e].map(n => P[n] != null ? fmtP(P[n]) : "—").join(" / ");
  const rows = [
    ["Thời lượng · tần số", `${fx(s.dur, 1)} s · ${fx(s.hz, 0)} Hz · ${s.n} khung`],
    ["Bão hòa mixer", `${fx(mSat / s.n * 100, 1)} % thời gian`],
    ["Pin thấp nhất", isFinite(vMin) ? fx(vMin, 2) + " V" : "—"],
    ["Vòng rate trung bình / max", lu ? `${fx(lSum / s.n, 0)} / ${lMax} µs` : "—"],
    ["Roll P/I/D/Dmin/FF", pr("RATE_RLL_P", "RATE_RLL_I", "RATE_RLL_D", "RATE_RLL_DMIN", "RATE_RLL_F")],
    ["Pitch P/I/D/Dmin/FF", pr("RATE_PIT_P", "RATE_PIT_I", "RATE_PIT_D", "RATE_PIT_DMIN", "RATE_PIT_F")],
    ["Yaw P/I/D/—/FF", pr("RATE_YAW_P", "RATE_YAW_I", "RATE_YAW_D", "_", "RATE_YAW_F")],
    ["Lọc gyro / D-term", s.params ? `${["PT1", "PT2", "Biquad"][P.GYRO_LPF_TYPE] || "?"} ${fmtP(P.GYRO_LPF_HZ)} Hz · D ${fmtP(P.DTERM_LPF_HZ)}/${fmtP(P.DTERM_LPF2_HZ)} Hz · notch động ${fmtP(P.DYN_NOTCH_CNT ?? 0)}×Q${fmtP(P.DYN_NOTCH_Q ?? 0)}` : "—"],
  ];
  $("#bbSum").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${esc(v)}</dd>`).join("");
  BB.dirty = true; bbAutoSoon(0);
}

// ---- Phân tích tự động: chạy trong Web Worker (web/bb_analyze.js nhúng lúc build) — giao diện không bị khựng ----
const BBA = { w: null, fn: null, id: 0, key: null, sent: null, t: 0, r: null, T0: 0 };
function bbAutoInit() {
  if (BBA.w || BBA.fn) return;
  const src = $("#bbWorkerSrc").textContent;
  try {
    if (src.length < 100) throw 0;
    BBA.w = new Worker(URL.createObjectURL(new Blob([src], { type: "text/javascript" })));
    BBA.w.onmessage = e => bbAutoDone(e.data);
    BBA.w.onerror = e => { e.preventDefault(); BBA.w = null; bbAutoFallback(); };
  } catch (e) { bbAutoFallback(); }
}
function bbAutoFallback() {   // không có Worker (hoặc bị chặn): chạy ngay trên luồng chính
  try { BBA.fn = new Function(`${$("#bbWorkerSrc").textContent};return {analyze,toCols};`)(); } catch (e) { BBA.fn = null; }
  BBA.sent = null; bbAutoSoon(0);
}
function bbAutoSoon(ms = 250) { clearTimeout(BBA.t); if (BB.log) { $("#bbAutoSt").textContent = "· đang phân tích…"; BBA.t = setTimeout(bbAutoRun, ms); } }
function bbAutoRaw(s) {
  const raw = {}, sc = {};
  BB.log.hdr.fields.forEach((f, i) => { raw[f.n] = s.cols[i].slice(0, s.n); sc[f.n] = f.s; });
  return { raw, sc };
}
function bbAutoRun() {
  bbAutoInit();
  const s = BB.log.sessions[BB.si], [i0, i1] = bbRange(s), key = `${BB.name}|${BB.si}|${s.n}`;
  const L = { hz: s.hz, odr: s.odr, params: s.params || {}, n: s.n, i0, i1 };
  BBA.T0 = performance.now(); const id = ++BBA.id;
  if (BBA.w) {
    const m = { id, key, L };
    if (BBA.sent !== key) { Object.assign(m, bbAutoRaw(s)); BBA.sent = key; BBA.w.postMessage(m, Object.values(m.raw).map(a => a.buffer)); }
    else BBA.w.postMessage(m);
  } else if (BBA.fn) {
    try {
      if (BBA.key !== key) { const { raw, sc } = bbAutoRaw(s); BBA.cols = BBA.fn.toCols(raw, sc); BBA.key = key; }
      bbAutoDone({ id, ok: true, r: BBA.fn.analyze({ ...L, cols: BBA.cols }) });
    } catch (e) { bbAutoDone({ id, ok: false, err: String(e) }); }
  } else $("#bbAutoSt").textContent = "· không chạy được bộ phân tích";
}
const BBA_AREA = { step: "Bay ổn định", noise: "Rung & lọc", motor: "Động cơ", power: "Pin", cpu: "CPU", angle: "Tự cân bằng", alt: "Độ cao", pos: "Giữ vị trí" };
function bbAutoDone(d) {
  if (d.id !== BBA.id) return;                                       // kết quả cũ, đã có yêu cầu mới hơn
  if (d.need) { BBA.sent = null; bbAutoRun(); return; }               // worker mất dữ liệu phiên: gửi lại
  if (!d.ok) { $("#bbAutoSt").textContent = "· lỗi phân tích"; console.error(d.err); return; }
  const r = BBA.r = d.r, has = {};
  r.findings.forEach(f => has[f.area] = 1);
  $("#bbAutoSt").textContent = `· ${fx(r.airS, 1)} s đang bay · ${Math.round(performance.now() - BBA.T0)} ms`;
  $("#bbAreas").innerHTML = Object.entries(BBA_AREA).map(([k, n]) => `<span class="chip${has[k] ? " s" + r.areas[k] : " muted"}">${n}${has[k] ? ["", " · chú ý", " · lỗi"][r.areas[k]] : " · —"}</span>`).join("");
  $("#bbFind").innerHTML = r.findings.map(f => `<div class="s${f.sev}"><b>${esc(f.title)}</b>${esc(f.text)}</div>`).join("") || `<div><b>Không có gì bất thường</b></div>`;
  $("#bbFixW").hidden = !r.fixes.length;
  $("#bbFix").innerHTML = r.fixes.map((x, i) => {
    const cur = S.P[x.p] ? S.P[x.p].v : null, diff = cur != null && Math.abs(cur - x.from) > 1e-6;
    return `<tr><td><input type="checkbox" data-bfx="${i}" checked></td><td class="mono">${x.p}</td><td class="num">${fmtP(x.from)}${diff ? `<div class="small warn">FC hiện ${fmtP(cur)}</div>` : ""}</td><td class="num"><b>${fmtP(x.to)}</b></td><td class="small">${esc(x.why)}</td></tr>`;
  }).join("");
  bbCmpRender();
}
$("#bbFixApply").onclick = () => {
  if (!BBA.r) return;
  if (!Object.keys(S.P).length) { toast("Chưa kết nối FC — kết nối rồi bấm lại", 1); return; }
  let n = 0, miss = 0;
  $$("#bbFix [data-bfx]").forEach(c => { if (!c.checked) return; const x = BBA.r.fixes[+c.dataset.bfx]; if (S.P[x.p]) { setPend(x.p, x.to); n++; } else miss++; });
  toast(n ? `Đã thêm ${n} giá trị vào danh sách chờ — bấm Ghi để gửi xuống FC${miss ? ` (${miss} tham số FC không có)` : ""}` : "Không có tham số nào được chọn", n ? 0 : 1);
};

// ---- So sánh 2 lần bay: ghim kết quả phân tích của một phiên làm mốc, mở log / phiên khác để so trước–sau ----
const BBC_M = [   // [nhãn, lấy giá trị, đơn vị, số lẻ, hướng tốt: -1 nhỏ hơn tốt, 0 = gần 1,05 tốt (đỉnh bước), null = chỉ xem]
  ["Rung accel", m => m.vibG, "g", 2, -1],
  ...[0, 1, 2].map(a => [`Nhiễu gyro ${["Roll", "Pitch", "Yaw"][a]}`, m => m.noise && m.noise[a] && m.noise[a].resid, "°/s", 2, -1]),
  ...[0, 1].map(a => [`Nhiễu D ${["Roll", "Pitch"][a]}`, m => m.dNoise && m.dNoise[a], "", 3, -1]),
  ...[0, 1, 2].map(a => [`Bước ${["Roll", "Pitch", "Yaw"][a]}: đỉnh`, m => m.step && m.step[a] && m.step[a].peak, "", 2, 0]),
  ...[0, 1, 2].map(a => [`Bước ${["Roll", "Pitch", "Yaw"][a]}: trễ 50%`, m => m.step && m.step[a] && m.step[a].t50 != null ? m.step[a].t50 * 1000 : null, "ms", 1, -1]),
  ["Giữ góc (RMS)", m => m.angle && m.angle.holdRms, "°", 2, -1],
  ["Giữ độ cao (RMS)", m => m.alt && m.alt.rms, "m", 2, -1],
  ["Giữ vị trí (RMS)", m => m.pos && m.pos.rms, "m", 2, -1],
  ["Mixer bão hòa", m => m.satPct, "%", 2, -1],
  ["Pin sụt khi tăng ga", m => m.batt && m.batt.sagCell50, "V/cell", 3, -1],
  ["Ga treo", m => m.hover, "", 3, null],
  ["Vòng rate trung bình", m => m.loop && m.loop.mean, "µs", 0, -1],
];
const BBC = { pin: null };
try { BBC.pin = JSON.parse(localStorage.getItem("bbPinA") || "null"); } catch (e) { BBC.pin = null; }
function bbPinNow() {
  if (!BB.log || !BBA.r) { toast("Chưa có kết quả phân tích để ghim", 1); return; }
  const s = BB.log.sessions[BB.si], st = (BB.stepCache || []).map(r => r ? { y: Array.from(r.y).filter((_, i) => i % 4 === 0).map(v => +v.toFixed(3)), hz: r.hz / 4 } : null);
  BBC.pin = { name: `${BB.name} · phiên ${BB.si + 1}${BB.a0 > 0 || BB.a1 < 1 ? " (đoạn chọn)" : ""}`, t: Date.now(), params: s.params || {}, m: BBA.r.metrics, step: st };
  try { localStorage.setItem("bbPinA", JSON.stringify(BBC.pin)); } catch (e) {}
  toast("Đã ghim làm mốc — mở log hoặc phiên khác để so sánh"); bbCmpRender(); BB.dirty = true;
}
$("#bbPin").onclick = bbPinNow;
$("#bbCmpClr").onclick = () => { BBC.pin = null; try { localStorage.removeItem("bbPinA"); } catch (e) {} bbCmpRender(); BB.dirty = true; };
function bbCmpRender() {
  const p = BBC.pin, r = BBA.r;
  $("#bbCmpP").hidden = !p || !r;
  if (!p || !r) return;
  $("#bbCmpName").textContent = `· ${p.name}`;
  const rows = [];
  for (const [n, get, u, d, dir] of BBC_M) {
    let a, b; try { a = get(p.m); } catch (e) {} try { b = get(r.metrics); } catch (e) {}
    if (a == null && b == null) continue;
    let cls = "", ch = "—";
    if (a != null && b != null) {
      const diff = b - a; ch = (diff > 0 ? "+" : "") + fx(diff, d);
      if (dir === -1 && Math.abs(diff) > Math.abs(a) * 0.05) cls = diff < 0 ? "ok" : "crit";
      if (dir === 0) { const ea = Math.abs(a - 1.05), eb = Math.abs(b - 1.05); if (Math.abs(eb - ea) > 0.03) cls = eb < ea ? "ok" : "crit"; }
    }
    rows.push(`<tr><td>${n}${u ? ` <span class="small muted">${u}</span>` : ""}</td><td class="num">${a != null ? fx(a, d) : "—"}</td><td class="num">${b != null ? fx(b, d) : "—"}</td><td class="num ${cls}">${ch}</td></tr>`);
  }
  $("#bbCmpM").innerHTML = rows.join("") || `<tr><td colspan="4" class="muted">Không có chỉ số chung</td></tr>`;
  const P0 = p.params || {}, P1 = (BB.log.sessions[BB.si] || {}).params || {}, keys = [...new Set([...Object.keys(P0), ...Object.keys(P1)])];
  const dif = keys.filter(k => P0[k] == null || P1[k] == null || Math.abs(P0[k] - P1[k]) > Math.max(1e-6, Math.abs(P0[k]) * 1e-4)).sort();
  $("#bbCmpP2").innerHTML = dif.length ? dif.map(k => `<tr><td class="mono">${k}</td><td class="num">${P0[k] != null ? fmtP(P0[k]) : "—"}</td><td class="num"><b>${P1[k] != null ? fmtP(P1[k]) : "—"}</b></td></tr>`).join("")
    : `<tr><td colspan="3" class="muted">Tham số giống hệt mốc</td></tr>`;
}

// ---- vẽ đồ thị thời gian (min/max theo cột điểm ảnh) ----
function bbDrawTime() {
  const c = $("#bbCv"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel"); g.fillRect(0, 0, W, H);
  const s = BB.log.sessions[BB.si], [i0, i1] = bbRange(s), tr = BB_TR[BB.tr](BB.ax).filter(t => bbCol(s, t[0]));
  const L = 56, B = 20, w = W - L - 8, h = H - B - 8, t0 = s.t[i0], t1 = s.t[Math.max(i0, i1 - 1)] || t0 + 1;
  let mn = Infinity, mx = -Infinity;
  tr.forEach(([f]) => { const col = bbCol(s, f), sc = bbScale(f); for (let i = i0; i < i1; i++) { const v = col[i] / sc; if (v < mn) mn = v; if (v > mx) mx = v; } });
  if (!isFinite(mn)) { mn = -1; mx = 1; } if (mx - mn < 1e-6) { mx += 1; mn -= 1; }
  const pad = (mx - mn) * 0.06; mn -= pad; mx += pad;
  const X = t => L + (t - t0) / (t1 - t0) * w, Y = v => 8 + h - (v - mn) / (mx - mn) * h;
  g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.font = `11px ${css("--f-ui")}`; g.lineWidth = 1; g.textAlign = "right";
  for (let k = 0; k <= 4; k++) { const v = mn + (mx - mn) * k / 4, y = Y(v); g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(2), L - 6, y + 4); }
  g.textAlign = "center";
  const span = t1 - t0, step = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 30, 60, 120].find(x => span / x <= 8) || 300;
  for (let t = Math.ceil(t0 / step) * step; t <= t1; t += step) g.fillText(t.toFixed(step < 0.1 ? 2 : step < 1 ? 1 : 0) + " s", X(t), H - 4);
  if (mn < 0 && mx > 0) { g.strokeStyle = css("--mute"); g.globalAlpha = 0.5; g.beginPath(); g.moveTo(L, Y(0)); g.lineTo(L + w, Y(0)); g.stroke(); g.globalAlpha = 1; }
  // nền: đoạn ARM có AltHold / PosHold / RTH
  const fl = bbCol(s, "flags");
  if (fl) {
    let runS = i0, runK = -1;
    const kind = i => ((fl[i] >> 8) & 7) >= 1 && ((fl[i] >> 8) & 7) <= 4 ? 3 : fl[i] & 64 ? 2 : fl[i] & 32 ? 1 : 0;
    for (let i = i0; i <= i1; i++) {
      const k = i < i1 ? kind(i) : -2;
      if (k !== runK) {
        if (runK > 0) { g.fillStyle = [null, css("--info"), css("--ok"), css("--crit")][runK]; g.globalAlpha = 0.07; g.fillRect(X(s.t[runS]), 8, X(s.t[i - 1]) - X(s.t[runS]), h); g.globalAlpha = 1; }
        runK = k; runS = i;
      }
    }
  }
  const perPx = (i1 - i0) / w;
  tr.forEach(([f, , cv], ti) => {
    const col = bbCol(s, f), sc = bbScale(f);
    g.strokeStyle = css(cv); g.lineWidth = cv === "--line" ? 1 : 1.4; g.beginPath();
    if (perPx <= 2) {
      for (let i = i0; i < i1; i++) { const x = X(s.t[i]), y = Y(col[i] / sc); i > i0 ? g.lineTo(x, y) : g.moveTo(x, y); }
    } else {
      for (let px = 0; px < w; px++) {
        const a = i0 + Math.floor(px * perPx), b = Math.min(i1, i0 + Math.floor((px + 1) * perPx));
        let lo = Infinity, hi = -Infinity; for (let i = a; i < b; i++) { const v = col[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
        if (!isFinite(lo)) continue;
        if (px === 0) g.moveTo(L + px, Y(lo / sc)); else g.lineTo(L + px, Y(lo / sc));
        g.lineTo(L + px, Y(hi / sc));
      }
    }
    g.stroke();
  });
  // con trỏ
  let leg = tr.map(([f, n, cv]) => `<span><i style="background:var(${cv})"></i>${n}</span>`);
  if (BB.hover != null) {
    const t = t0 + (BB.hover - L) / w * (t1 - t0);
    if (t >= t0 && t <= t1) {
      let lo = i0, hi = i1 - 1; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (s.t[m] < t) lo = m; else hi = m; }
      g.strokeStyle = css("--fg"); g.globalAlpha = 0.5; g.beginPath(); g.moveTo(X(s.t[lo]), 8); g.lineTo(X(s.t[lo]), 8 + h); g.stroke(); g.globalAlpha = 1;
      leg = tr.map(([f, n, cv]) => `<span><i style="background:var(${cv})"></i>${n} <b class="mono">${fx(bbVal(s, f, lo), 2)}</b></span>`);
      leg.unshift(`<span class="mono">t = ${fx(s.t[lo], 3)} s</span>`);
    }
  }
  $("#bbLeg").innerHTML = leg.join("");
}
function bbDrawOverview() {
  const c = $("#bbOv"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const s = BB.log.sessions[BB.si], col = bbCol(s, "throttle"), L = 56, w = W - L - 8;
  if (col) {
    g.strokeStyle = css("--mute"); g.lineWidth = 1; g.beginPath();
    for (let px = 0; px < w; px++) { const i = Math.min(s.n - 1, Math.floor(px / w * s.n)); const y = H - 3 - col[i] / 1000 * (H - 6); px ? g.lineTo(L + px, y) : g.moveTo(L + px, y); }
    g.stroke();
  }
  g.fillStyle = css("--accent"); g.globalAlpha = 0.25; g.fillRect(L + BB.a0 * w, 0, (BB.a1 - BB.a0) * w, H); g.globalAlpha = 1;
  g.strokeStyle = css("--accent"); g.lineWidth = 2; g.strokeRect(L + BB.a0 * w, 1, (BB.a1 - BB.a0) * w, H - 2);
  g.fillStyle = css("--mute"); g.font = `10px ${css("--f-ui")}`; g.textAlign = "right"; g.fillText("ga", L - 6, H / 2 + 3);
}
(() => {
  const ov = $("#bbOv"), pos = e => { const r = ov.getBoundingClientRect(), L = 56, w = r.width - L - 8; return Math.max(0, Math.min(1, (e.clientX - r.left - L) / w)); };
  ov.addEventListener("pointerdown", e => { if (!BB.log) return; ov.setPointerCapture(e.pointerId); BB.drag = pos(e); BB.a0 = BB.a1 = BB.drag; });
  ov.addEventListener("pointermove", e => { if (BB.drag == null) return; const p = pos(e); BB.a0 = Math.min(BB.drag, p); BB.a1 = Math.max(BB.drag, p); bbDrawOverview(); });
  ov.addEventListener("pointerup", () => { if (BB.drag == null) return; BB.drag = null; if (BB.a1 - BB.a0 < 0.002) { BB.a0 = 0; BB.a1 = 1; } BB.cache = null; BB.dirty = true; bbAutoSoon(); });
  ov.addEventListener("dblclick", () => { BB.a0 = 0; BB.a1 = 1; BB.cache = null; BB.dirty = true; bbAutoSoon(); });
  const cv = $("#bbCv");
  cv.addEventListener("pointermove", e => { if (!BB.log) return; BB.hover = e.clientX - cv.getBoundingClientRect().left; bbDrawTime(); });
  cv.addEventListener("pointerleave", () => { BB.hover = null; if (BB.log) bbDrawTime(); });
})();

// ---- phổ Welch (dB) của một trường trên đoạn [i0, i1) ----
function bbPsd(col, sc, i0, i1, N) {
  const win = hann(N), out = new Float64Array(N / 2), re = new Float64Array(N), im = new Float64Array(N);
  let segs = 0;
  for (let a = i0; a + N <= i1; a += N / 2) {
    let m = 0; for (let i = 0; i < N; i++) m += col[a + i]; m /= N;
    for (let i = 0; i < N; i++) { re[i] = (col[a + i] - m) / sc * win[i]; im[i] = 0; }
    fftC(re, im, false);
    for (let k = 0; k < N / 2; k++) out[k] += re[k] * re[k] + im[k] * im[k];
    segs++;
  }
  if (!segs) return null;
  for (let k = 0; k < N / 2; k++) out[k] = 10 * Math.log10(out[k] / segs / N + 1e-9);
  return out;
}
function bbDrawSpec() {
  const c = $("#bbSpec"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const s = BB.log.sessions[BB.si], [i0, i1] = bbRange(s), a = BB.ax, fs = s.hz, fmax = fs / 2;
  const L = 44, B = 20, w = W - L - 8, h = H - B - 8, X = f => L + f / fmax * w;
  g.font = `11px ${css("--f-ui")}`; g.lineWidth = 1;
  const xTicks = () => { g.fillStyle = css("--mute"); g.textAlign = "center"; const st = fmax > 600 ? 200 : 100; for (let f = 0; f <= fmax; f += st) g.fillText(f + " Hz", Math.min(X(f), W - 22), H - 4); };
  const N = i1 - i0 >= 2048 ? 512 : i1 - i0 >= 512 ? 256 : 0;
  if (!N) { g.fillStyle = css("--mute"); g.textAlign = "center"; g.fillText("Đoạn chọn quá ngắn", W / 2, H / 2); return; }
  if (BB.spec === "Phổ") {
    if (!BB.cache) BB.cache = { raw: bbPsd(bbCol(s, `gyroRaw[${a}]`), 10, i0, i1, N), filt: bbPsd(bbCol(s, `gyro[${a}]`), 10, i0, i1, N)};
    const { raw, filt } = BB.cache;
    let mx = -Infinity; raw.forEach((v, k) => { if (k > 1) mx = Math.max(mx, v); }); mx = Math.ceil(mx / 10) * 10 + 5; const mn = mx - 70;
    const Y = db => 8 + (1 - (Math.max(mn, Math.min(mx, db)) - mn) / (mx - mn)) * h;
    g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.textAlign = "right";
    for (let db = Math.ceil(mn / 10) * 10; db <= mx; db += 10) { const y = Y(db); g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); if (db % 20 === 0) g.fillText(db, L - 4, y + 4); }
    xTicks();
    const line = (arr, cv, lw) => { if (!arr) return; g.strokeStyle = css(cv); g.lineWidth = lw; g.beginPath(); arr.forEach((v, k) => { if (k < 1) return; const x = X(k * fs / N), y = Y(v); k > 1 ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); };
    line(raw, "--mute", 1.2); line(filt, "--s3", 2);
    // notch trung bình trong đoạn
    const nf = []; for (let k = 0; k < 3; k++) { const col = bbCol(s, `notch[${k}]`); if (!col) continue; let sum = 0, cnt = 0; for (let i = i0; i < i1; i += 8) if (col[i] > 0) { sum += col[i]; cnt++; } if (cnt) nf.push(sum / cnt); }
    nf.forEach(f => { g.strokeStyle = css("--s1"); g.setLineDash([4, 3]); g.beginPath(); g.moveTo(X(f), 8); g.lineTo(X(f), 8 + h); g.stroke(); g.setLineDash([]); });
    // đỉnh rung lớn nhất của gyro thô (> 50 Hz)
    let pk = Math.ceil(50 * N / fs); for (let k = pk; k < raw.length; k++) if (raw[k] > raw[pk]) pk = k;
    const pkF = pk * fs / N, att = raw[pk] - filt[pk];
    $("#bbSpecLeg").innerHTML = `<span><i style="background:var(--mute)"></i>Gyro thô</span><span><i style="background:var(--s3)"></i>Gyro sau lọc</span><span><i style="background:var(--s1)"></i>Notch động (trung bình)</span>`;
    $("#bbSpecTxt").textContent = `Trục ${["roll", "pitch", "yaw"][a]} · đỉnh rung lớn nhất ${fx(pkF, 0)} Hz, bộ lọc giảm ${fx(att, 0)} dB tại đó. Nhiễu còn lại sau lọc càng thấp thì có thể tăng D hoặc nâng tần số lọc để giảm trễ.`;
  } else {
    // phổ theo ga: hàng = ga 0..100 % (20 mức), cột = tần số
    if (!BB.cache) {
      const col = bbCol(s, `gyroRaw[${a}]`), th = bbCol(s, "throttle"), M = 256, win = hann(M), rows = 20;
      const acc = Array.from({ length: rows }, () => new Float64Array(M / 2)), cnt = new Uint32Array(rows), re = new Float64Array(M), im = new Float64Array(M);
      for (let st = i0; st + M <= i1; st += M / 2) {
        let tsum = 0, m = 0; for (let i = 0; i < M; i++) { tsum += th[st + i]; m += col[st + i]; } m /= M;
        const r = Math.max(0, Math.min(rows - 1, Math.floor(tsum / M / 1000 * rows)));
        for (let i = 0; i < M; i++) { re[i] = (col[st + i] - m) / 10 * win[i]; im[i] = 0; }
        fftC(re, im, false);
        for (let k = 0; k < M / 2; k++) acc[r][k] += re[k] * re[k] + im[k] * im[k];
        cnt[r]++;
      }
      BB.cache = { acc, cnt, M };
    }
    const { acc, cnt, M } = BB.cache, rows = acc.length;
    let mx = -Infinity; acc.forEach((rw, r) => { if (cnt[r]) for (let k = 2; k < M / 2; k++) mx = Math.max(mx, 10 * Math.log10(rw[k] / cnt[r] / M + 1e-9)); });
    const mn = mx - 50, pal = [[13, 8, 135], [126, 3, 168], [204, 71, 120], [248, 149, 64], [240, 249, 33]];
    const color = v => { const x = Math.max(0, Math.min(1, (v - mn) / (mx - mn))) * (pal.length - 1), i = Math.min(pal.length - 2, Math.floor(x)), f = x - i; return pal[i].map((c0, j) => Math.round(c0 + (pal[i + 1][j] - c0) * f)); };
    const cw = w / (M / 2), rh = h / rows;
    for (let r = 0; r < rows; r++) {
      if (!cnt[r]) continue;
      for (let k = 1; k < M / 2; k++) { const [R, G, Bc] = color(10 * Math.log10(acc[r][k] / cnt[r] / M + 1e-9)); g.fillStyle = `rgb(${R},${G},${Bc})`; g.fillRect(L + k * cw, 8 + h - (r + 1) * rh, cw + 0.6, rh + 0.6); }
    }
    g.fillStyle = css("--mute"); g.textAlign = "right"; [0, 25, 50, 75, 100].forEach(pct => g.fillText(pct + "%", L - 4, 8 + h - pct / 100 * h + 4));
    xTicks();
    $("#bbSpecLeg").innerHTML = `<span>Trục dọc: mức ga · màu: cường độ rung gyro thô (vàng = mạnh)</span>`;
    $("#bbSpecTxt").textContent = "Vệt chéo đi lên theo ga là rung motor/cánh (notch động bám theo vệt này). Vệt thẳng đứng không đổi theo ga là cộng hưởng khung: dùng GYRO_NOTCH_HZ cố định.";
  }
}

// ---- đáp ứng bước bằng giải chập Wiener (kiểu PIDtoolbox) ----
function bbStepResp(s, a, i0, i1) {
  const sp = bbCol(s, `setpoint[${a}]`), gy = bbCol(s, `gyro[${a}]`); if (!sp || !gy) return null;
  const N = 1 << Math.ceil(Math.log2(Math.max(64, s.hz * 1.0))), win = hann(N), outN = Math.round(s.hz * 0.5);
  const sum = new Float64Array(outN); let segs = 0;
  const re1 = new Float64Array(N), im1 = new Float64Array(N), re2 = new Float64Array(N), im2 = new Float64Array(N);
  for (let st = i0; st + N <= i1; st += N / 4) {
    let mxs = 0; for (let i = 0; i < N; i++) mxs = Math.max(mxs, Math.abs(sp[st + i]));
    if (mxs < 200) continue;                         // setpoint < 20 °/s: không đủ kích thích
    for (let i = 0; i < N; i++) { re1[i] = sp[st + i] * win[i]; re2[i] = gy[st + i] * win[i]; im1[i] = im2[i] = 0; }
    fftC(re1, im1, false); fftC(re2, im2, false);
    let pw = 0; for (let k = 0; k < N; k++) pw += re1[k] * re1[k] + im1[k] * im1[k]; pw /= N;
    const reg = pw * 0.0001;
    for (let k = 0; k < N; k++) {
      const d = re1[k] * re1[k] + im1[k] * im1[k] + reg;
      const r = (re2[k] * re1[k] + im2[k] * im1[k]) / d, im = (im2[k] * re1[k] - re2[k] * im1[k]) / d;
      re2[k] = r; im2[k] = im;
    }
    fftC(re2, im2, true);
    let c = 0; for (let i = 0; i < outN; i++) { c += re2[i]; sum[i] += c; }
    segs++;
  }
  if (!segs) return null;
  for (let i = 0; i < outN; i++) sum[i] /= segs;
  let peak = 0, peakT = 0, t50 = null;
  for (let i = 0; i < outN; i++) { if (sum[i] > peak) { peak = sum[i]; peakT = i / s.hz; } if (t50 == null && sum[i] >= 0.5) t50 = i / s.hz; }
  return { y: sum, hz: s.hz, segs, peak, peakT, t50 };
}
function bbDrawStep() {
  const c = $("#bbStep"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const s = BB.log.sessions[BB.si], [i0, i1] = bbRange(s);
  if (!BB.stepCache) BB.stepCache = [0, 1, 2].map(a => bbStepResp(s, a, i0, i1));
  const res = BB.stepCache, L = 40, B = 20, w = W - L - 8, h = H - B - 8, mx = 1.6;
  const X = t => L + t / 0.5 * w, Y = v => 8 + h - Math.max(0, Math.min(mx, v)) / mx * h;
  g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.font = `11px ${css("--f-ui")}`; g.lineWidth = 1; g.textAlign = "right";
  [0, 0.5, 1, 1.5].forEach(v => { const y = Y(v); g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(v.toFixed(1), L - 4, y + 4); });
  g.strokeStyle = css("--mute"); g.setLineDash([4, 3]); g.beginPath(); g.moveTo(L, Y(1)); g.lineTo(L + w, Y(1)); g.stroke(); g.setLineDash([]);
  g.textAlign = "center"; [0, 100, 200, 300, 400, 500].forEach(ms => g.fillText(ms + " ms", Math.min(X(ms / 1000), W - 24), H - 4));
  const cols = ["--s1", "--s2", "--s4"], names = ["Roll", "Pitch", "Yaw"];
  if (BBC.pin && BBC.pin.step) {                     // mốc so sánh: nét đứt, mờ hơn
    g.setLineDash([5, 4]); g.globalAlpha = 0.6;
    BBC.pin.step.forEach((r, a) => { if (!r) return; g.strokeStyle = css(cols[a]); g.lineWidth = 1.5; g.beginPath(); r.y.forEach((v, i) => { const x = X(i / r.hz), y = Y(v); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); });
    g.setLineDash([]); g.globalAlpha = 1;
  }
  res.forEach((r, a) => { if (!r) return; g.strokeStyle = css(cols[a]); g.lineWidth = 2; g.beginPath(); r.y.forEach((v, i) => { const x = X(i / r.hz), y = Y(v); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); });
  $("#bbStepLeg").innerHTML = res.map((r, a) => `<span><i style="background:var(${cols[a]})"></i>${names[a]} ${r ? `<b class="mono">đỉnh ${fx(r.peak, 2)} · trễ 50% ${r.t50 != null ? fx(r.t50 * 1000, 0) + " ms" : "—"}</b>` : "(thiếu dữ liệu)"}</span>`).join("");
  const any = res.some(r => r);
  $("#bbStepTxt").textContent = !any ? "Cần đoạn có gạt cần dứt khoát (setpoint > 20 °/s). Bay vài cú lật/gạt nhanh từng trục rồi chọn đoạn đó." :
    "Đường lý tưởng lên nhanh tới 1,0 rồi phẳng. Đỉnh > 1,15: vọt lố — giảm P hoặc tăng D. Lên chậm, đỉnh < 0,95: tăng P/FF. Dao động lăn tăn sau đỉnh: D hoặc lọc chưa ổn.";
}
function bbDrawAll() {
  if (!BB.log) return;
  if (!BB.cache) BB.stepCache = null;
  bbDrawTime(); bbDrawOverview(); bbDrawSpec(); bbDrawStep();
}
addEventListener("resize", () => { BB.dirty = true; });

// ---- tải log từ FC ----
function bbFetch(src) {
  if (S.demo) { toast("Chế độ mô phỏng: bấm 'Log mẫu' để xem thử trình xem blackbox", 1); return; }
  const host = S.ws ? new URL(S.ws.url).host : $("#host").value;
  if (NET.dl) { toast("Đang tải log, chờ xong đã", 1); return; }
  const x = new XMLHttpRequest(); x.open("GET", `http://${host}/bb?src=${src}`); x.responseType = "arraybuffer";
  const t0 = performance.now(); NET.dl = true;
  x.onloadend = () => { NET.dl = false; NET.lastRx = performance.now(); };
  x.onprogress = e => { $("#bbLoadTxt").textContent = `Đang tải log ${src}: ${(e.loaded / 1024).toFixed(0)}${e.lengthComputable ? " / " + (e.total / 1024).toFixed(0) : ""} KB`; };
  x.onload = () => {
    if (x.status !== 200) { const msg = new TextDecoder().decode(x.response || new ArrayBuffer(0)); toast("Không tải được log: " + (msg || x.status), 1); $("#bbLoadTxt").textContent = "Lỗi tải log"; return; }
    toast(`Đã tải ${(x.response.byteLength / 1024).toFixed(0)} KB trong ${((performance.now() - t0) / 1000).toFixed(1)} s`);
    const d = new Date(), stamp = `${d.getFullYear()}${String(d.getMonth() + 1).padStart(2, "0")}${String(d.getDate()).padStart(2, "0")}_${String(d.getHours()).padStart(2, "0")}${String(d.getMinutes()).padStart(2, "0")}`;
    bbLoad(x.response, `esp32fc_${src}_${stamp}.bbl`);
  };
  x.onerror = () => toast("Lỗi kết nối khi tải log", 2);
  x.send();
}
$("#bbGetRam").onclick = () => bbFetch("ram");
$("#bbGetFlash").onclick = () => bbFetch("flash");
$("#bbSave").onclick = () => send({ cmd: "bb_save" });
$("#bbErase").onclick = async () => { if (await ask("Xóa blackbox?", "Xóa log trong RAM và log đã lưu trong flash. Không hoàn tác được.", "Xóa")) send({ cmd: "bb_erase" }); };
$("#bbFile").onchange = e => { const f = e.target.files[0]; if (!f) return; f.arrayBuffer().then(b => bbLoad(b, f.name)); e.target.value = ""; };
$("#bbDl").onclick = () => {
  if (!BB.raw) return;
  const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([BB.raw], { type: "application/octet-stream" })); a.download = BB.name || "esp32fc.bbl"; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
};

// ---- log mẫu (tự sinh, để xem thử khi chưa có FC) ----
$("#bbDemo").onclick = () => {
  const F = [["time", 1], ["gyroRaw[0]", 10], ["gyroRaw[1]", 10], ["gyroRaw[2]", 10], ["gyro[0]", 10], ["gyro[1]", 10], ["gyro[2]", 10], ["setpoint[0]", 10], ["setpoint[1]", 10], ["setpoint[2]", 10],
    ["P[0]", 1e4], ["P[1]", 1e4], ["P[2]", 1e4], ["I[0]", 1e4], ["I[1]", 1e4], ["I[2]", 1e4], ["D[0]", 1e4], ["D[1]", 1e4], ["D[2]", 1e4], ["F[0]", 1e4], ["F[1]", 1e4], ["F[2]", 1e4],
    ["motor[0]", 1000], ["motor[1]", 1000], ["motor[2]", 1000], ["motor[3]", 1000], ["throttle", 1000], ["acc[0]", 1000], ["acc[1]", 1000], ["acc[2]", 1000], ["roll", 100], ["pitch", 100], ["yaw", 10],
    ["alt", 100], ["vz", 100], ["altTarget", 100], ["notch[0]", 1], ["notch[1]", 1], ["notch[2]", 1], ["vbat", 100], ["flags", 1], ["posN", 10], ["posE", 10], ["loopUs", 1]];
  const hz = 1600, n = hz * 40, cols = F.map(() => new Int32Array(n)), C = {}; F.forEach(([nm], i) => C[nm] = cols[i]);
  let y = [0, 0, 0], yd = [0, 0, 0], lp = [0, 0, 0], ph = 0, ph2 = 0, alt = 0, vz = 0, I = [0, 0, 0], prevG = [0, 0, 0], att = [0, 0];
  let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647 - 0.5;
  for (let i = 0; i < n; i++) {
    const t = i / hz, thr = t < 2 ? t / 2 * 0.45 : 0.45 + 0.25 * Math.max(0, Math.sin(t * 0.35)) + (t > 20 && t < 22 ? 0.3 : 0);
    const stepSq = k => (Math.floor(t / 1.3 + k) % 4 === 1 ? 1 : Math.floor(t / 1.3 + k) % 4 === 3 ? -1 : 0);
    const sp = [400 * stepSq(0) * (t > 3 ? 1 : 0), 300 * stepSq(1.7) * (t > 3 ? 1 : 0), 150 * Math.sin(t * 0.9)];
    const fm = 90 + 380 * thr; ph += 2 * Math.PI * fm / hz; ph2 += 2 * Math.PI * 2 * fm / hz;
    for (let a = 0; a < 3; a++) {
      // hệ bậc 2: ωn 55 rad/s, ζ 0,55 (vọt lố nhẹ)
      const wn = a < 2 ? 55 : 35, z = 0.55, acc = wn * wn * (sp[a] - y[a]) - 2 * z * wn * yd[a];
      yd[a] += acc / hz; y[a] += yd[a] / hz;
      const noise = (a < 2 ? 40 : 15) * thr * Math.sin(ph + a) + 12 * thr * Math.sin(ph2 + 2 * a) + 3 * rnd();
      const raw = y[a] + noise; lp[a] += (raw - lp[a]) * 0.25;
      const filt = y[a] + noise * 0.08 + 0.5 * rnd();
      C[`gyroRaw[${a}]`][i] = raw * 10; C[`gyro[${a}]`][i] = filt * 10; C[`setpoint[${a}]`][i] = sp[a] * 10;
      const err = sp[a] - filt; I[a] = Math.max(-0.3, Math.min(0.3, I[a] + err * 2e-6));
      C[`P[${a}]`][i] = err * 0.0022 * 1e4; C[`I[${a}]`][i] = I[a] * 1e4; C[`D[${a}]`][i] = -(filt - prevG[a]) * hz * 1.6e-5 * 1e4; C[`F[${a}]`][i] = 0; prevG[a] = filt;
    }
    for (let k = 0; k < 4; k++) C[`motor[${k}]`][i] = Math.min(1, thr + 0.05 * Math.sin(ph * 0.01 + k)) * 1000;
    C.throttle[i] = thr * 1000; att[0] += y[0] / hz; att[1] += y[1] / hz; att[0] *= 0.999; att[1] *= 0.999;
    C.roll[i] = att[0] * 100; C.pitch[i] = att[1] * 100; C.yaw[i] = ((t * 10) % 360) * 10;
    vz += ((thr - 0.45) * 8 - vz * 0.8) / hz; alt += vz / hz; C.alt[i] = alt * 100; C.vz[i] = vz * 100; C.altTarget[i] = alt * 100;
    C["notch[0]"][i] = fm; C["notch[1]"][i] = 2 * fm; C["notch[2]"][i] = 0;
    for (let a = 0; a < 3; a++) C[`acc[${a}]`][i] = (a === 2 ? 1 : 0) * 1000 + thr * 600 * Math.sin(ph * (1 + a * 0.01));
    C.vbat[i] = (12.4 - thr * 0.6 - t * 0.004) * 100; C.flags[i] = 8 | 128 | (t > 25 ? 32 : 0); C.posN[i] = 0; C.posE[i] = 0; C.loopUs[i] = 70 + 8 * rnd();
    C.time[i] = Math.round(t * 1e6);
  }
  const params = {}; DEMO_PARAMS.forEach(p => params[p.n] = p.d);
  const log = bbPrepare({ hdr: { fw: "log mẫu", fields: F.map(([nm, sc]) => ({ n: nm, s: sc, p: 0 })) }, sessions: [{ params, odr: 3200, div: 2, n, cols }] });
  BB.log = log; BB.raw = null; BB.name = "mau.bbl"; $("#bbDl").disabled = true;
  $("#bbLoadTxt").textContent = "Log mẫu tự sinh (40 s, 1600 Hz) — quad mô phỏng có vọt lố nhẹ và rung motor theo ga";
  $("#bbSess").innerHTML = `<button class="chip act" data-bs="0">Phiên 1 · 40 s</button>`;
  $("#bbView").hidden = false; bbSelect(0);
};

