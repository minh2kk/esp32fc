// Chế độ theo dải kênh, thử motor, trạng thái mở rộng, nhiệm vụ/bản đồ, follow-me, sơ đồ motor, OTA, thông tin
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
/* ------------ chế độ theo dải kênh ------------ */
function buildModeRows() {
  const chOpts = Array.from({ length: 16 }, (_, i) => `<option value="${i + 1}">CH${i + 1}${i >= 4 ? ` · AUX${i - 3}` : ""}</option>`).join("");
  $("#mrRows").innerHTML = Array.from({ length: 8 }, (_, k) => {
    const i = k + 1;
    return `<div class="mr" id="mr${i}">
      <select data-p="MR${i}_MODE" aria-label="Chế độ dải ${i}">${BOXES.map((b, m) => `<option value="${m}">${b}</option>`).join("")}</select>
      <select data-p="MR${i}_CH" aria-label="Kênh dải ${i}">${chOpts}</select>
      <div class="trk"><i id="mrr${i}"></i><b id="mrc${i}"></b><span style="left:33.3%">1300</span><span style="left:66.7%">1700</span></div>
      <div class="lim"><input type="number" data-p="MR${i}_LO" step="10" min="900" max="2100" aria-label="Dưới"><span class="muted">–</span><input type="number" data-p="MR${i}_HI" step="10" min="900" max="2100" aria-label="Trên">
        <button class="btn small" data-mrp="${i},900,1300">Thấp</button><button class="btn small" data-mrp="${i},1300,1700">Giữa</button><button class="btn small" data-mrp="${i},1700,2100">Cao</button></div>
    </div>`;
  }).join("");
  bindParamInputs($("#mrRows"));
}
$("#mrRows") && $("#mrRows").addEventListener("click", e => {
  const b = e.target.closest("[data-mrp]"); if (!b) return;
  const [i, lo, hi] = b.dataset.mrp.split(",").map(Number);
  setPend(`MR${i}_LO`, lo); setPend(`MR${i}_HI`, hi);
  writePending(); setTimeout(() => send({ cmd: "save_params" }), 300);
});
$("#mrSave").onclick = () => { writePending(); setTimeout(() => send({ cmd: "save_params" }), 300); };
function updateModes(T) {
  for (let i = 1; i <= 8; i++) {
    const row = $("#mr" + i); if (!row) return;
    const m = Math.round(pval(`MR${i}_MODE`) ?? 0), c = Math.round(pval(`MR${i}_CH`) ?? 5), lo = pval(`MR${i}_LO`) ?? 900, hi = pval(`MR${i}_HI`) ?? 2100;
    const pct = v => Math.max(0, Math.min(100, (v - 900) / 12));
    const r = $("#mrr" + i); r.style.left = pct(lo) + "%"; r.style.width = Math.max(0, pct(hi) - pct(lo)) + "%";
    const v = T.rc[c - 1]; $("#mrc" + i).style.left = `calc(${pct(v)}% - 1px)`;
    row.classList.toggle("on", m > 0 && !!T.lnk[0] && v >= lo && v <= hi);
    row.style.opacity = m > 0 ? "" : ".55";
  }
  const bx = T.bx || 0, am = T.am || 0;
  $("#boxChips").innerHTML = BOXES.slice(1).map((n, k) => {
    const bit = 1 << (k + 1), req = bx & bit, act = am & bit;
    const note = req && !act ? (n === "ALTHOLD" ? " (chờ cất cánh)" : n === "ARM" ? " (bị chặn)" : " (chờ)") : "";
    return `<span class="chip${act ? " act" : ""}" style="${req || act ? "" : "opacity:.45"}">${act ? "● " : req ? "◐ " : "○ "}${n}${note}</span>`;
  }).join("") + `<span class="chip act">${modeText(T)}</span>`;
}

/* ------------ motor test ------------ */
let mSel = 1, mRunning = false, mTimer = null;
$("#mSel").onclick = e => { const b = e.target.closest("[data-m]"); if (!b) return; mSel = +b.dataset.m; $$("#mSel .btn").forEach(x => x.classList.toggle("sel", x === b)); };
$("#mVal").oninput = () => $("#mValT").textContent = $("#mVal").value + "%";
$("#mRun").onclick = () => {
  if (!$("#propsOff").checked) { toast("Hãy xác nhận đã tháo cánh quạt", 2); return; }
  if (S.T && S.T.arm) { toast("Không test khi đang ARM", 2); return; }
  mRunning = true; tickMotor(); clearInterval(mTimer); mTimer = setInterval(tickMotor, 400);
  $("#mState").textContent = "Đang chạy " + (mSel ? "M" + mSel : "tất cả");
};
function tickMotor() { if (mRunning) send({ cmd: "motor_test", motor: mSel, value: +$("#mVal").value / 100, confirm: true }); }
function stopMotorTest() { if (typeof WZ !== "undefined" && WZ && WZ.on) wzEnd();
  if (mRunning || mTimer) { mRunning = false; clearInterval(mTimer); mTimer = null; if (S.conn) send({ cmd: "motor_stop" }); } const st = $("#mState"); if (st) st.textContent = ""; }
$("#mStop").onclick = stopMotorTest;
document.addEventListener("visibilitychange", () => { if (document.hidden) stopMotorTest(); });

/* ------------ trạng thái mở rộng (an toàn, dẫn đường, compassmot, MAVLink…) ------------ */
const fmtS = s => s < 0 ? "—" : s >= 60 ? `${Math.floor(s / 60)}:${String(Math.round(s % 60)).padStart(2, "0")}` : Math.round(s) + " s";
function updateExtra(T) {
  const X = T.x; if (!X) return;
  if (onPg("data")) {
  $("#tRem").innerHTML = X[1] < 0 ? "—" : fmtS(X[1]);
  $("#tWind").innerHTML = X[7] ? fx(Math.hypot(X[5], X[6]), 1) + `<small>m/s từ ${Math.round((Math.atan2(-X[6], -X[5]) * 180 / Math.PI + 360) % 360)}°</small>` : "—";
  const ban = $("#safeBan"), act = X[0] === 1 ? "Pin yếu / hàng rào: đang TỰ RTH (gạt cần > 30% để hủy)" : X[0] === 2 ? "Đang TỰ HẠ CÁNH (pin / hàng rào / motor hỏng) — ga > 85% trong 1 s để hủy" : "";
  ban.hidden = !act || !T.arm; ban.className = "banner small crit"; ban.textContent = act;
  $("#nAuto").textContent = X[11] ? `${NAV_N[X[11]]}${X[11] === 1 ? ` · điểm ${Math.min(X[12] + 1, X[13])}/${X[13]} (${MIS_ST[X[14]] || ""}) · cách ${fx(X[15], 1)} m` : ""}` : (X[16] ? "HEADLESS" : "—");
  }
  if (onPg("mis")) {
  $("#msMode").textContent = X[11] ? NAV_N[X[11]] : (T.am & 128) ? "POSHOLD (chưa chạy tự động)" : "Tắt";
  $("#msIdx").textContent = X[13] ? `${Math.min(X[12] + 1, X[13])} / ${X[13]} — ${MIS_ST[X[14]] || ""}` : "Chưa có mission";
  $("#msDist").textContent = X[11] === 1 ? fx(X[15], 1) + " m" : "—";
  $("#msOrb").textContent = X[11] === 2 ? `R ${fx(X[17], 1)} m · ${fx(X[18], 1)} m/s` : "—";
  $("#msCru").textContent = X[11] === 3 ? `${fx(X[19], 1)} m/s` : "—";
  $("#msFol").textContent = X[20] >= 0 ? fx(X[20], 1) + " m" : "—";
  pill($("#misPill"), X[11] === 1 ? "ok" : MIS.dirty ? "warn" : "", X[11] === 1 ? "ĐANG BAY" : MIS.dirty ? "Chưa gửi" : `${MIS.wp.length} điểm`);
  pill($("#mavPill"), X[21] ? "ok" : "", X[21] ? "GCS đã kết nối" : "Chờ GCS");
  $("#mavCnt").textContent = `${X[22]} / ${X[23]}`;
  }
  if (onPg("setup", "batt")) {
  pill($("#sfPill"), X[0] ? "crit" : "ok", X[0] === 1 ? "TỰ RTH" : X[0] === 2 ? "TỰ HẠ" : "Bình thường");
  $("#sfRem").textContent = X[1] < 0 ? "— (cần bay ~15 s để ước lượng)" : fmtS(X[1]) + " tới BATT_CRIT (đã trừ 22 s dự phòng)";
  $("#sfCrash").textContent = X[3] ? `${X[3]} lần, gần nhất: ${["", "va mạnh rồi nằm im", "lật ngửa", "mất bám lệnh (gãy cánh?)", "nằm nghiêng trên đất"][X[2]] || "?"}` : "Chưa";
  $("#sfAct").textContent = X[0] === 1 ? "RTH" : X[0] === 2 ? "Hạ cánh" : "Không";
  }
  if (onPg("tune", "filt")) {
  $("#tnHz").textContent = X[4] > 0 ? fx(X[4], 0) + " Hz" : "Chưa học (cần bay vài chục giây với ga thay đổi)";
  $("#tcSt").textContent = `${fx(X[9], 1)} °C · ${fx(X[10], 1)} °C${X[9] < 4 ? " (gyro cần dải ≥ 4 °C)" : ""}`;
  }
  if (onPg("setup", "mag")) {
  const cm = T.cal && T.cal[0] === 6;
  pill($("#cmPill"), cm ? "warn" : X[8] > 30 ? "crit" : X[8] > 0 ? "ok" : "", cm ? "ĐANG ĐO" : X[8] > 0 ? fx(X[8], 0) + "%" : "Chưa đo");
  $("#cmTxt").textContent = cm ? `ga ${fx(T.thr * 100, 0)}% — tăng dần tới 60–75%` : "";
  $("#magOfs").textContent = ["X", "Y", "Z"].map(a => fx(pval("MAG_OFS_" + a), 3)).join("  ");
  $("#magScl").textContent = ["X", "Y", "Z"].map(a => fx(pval("MAG_SCL_" + a), 3)).join("  ");
  $("#magSi").textContent = ["XY", "XZ", "YZ"].map(a => fx(pval("MAG_SI_" + a), 3)).join("  ");
  }
  if (onPg("setup", "motor")) {
  const mv = X[24], mp = [1, 2, 3, 4].map(k => Math.round(pval("MOT_MAP" + k) ?? k));
  pill($("#mapPill"), mv ? (mp.join("") === "1234" ? "" : "info") : "crit", mv ? (mp.join("") === "1234" ? "Mặc định" : "Cổng " + mp.join("-")) : "SAI — đang dùng 1-2-3-4");
  if (!WZ.on) $("#wzMap").textContent = `M1..M4 ← cổng ${mp.join(" ")}${pval("MOT_YAW_REV") > 0.5 ? " · props-out" : ""}`;
  }
}

/* ------------ nhiệm vụ: bản đồ + bảng điểm ------------ */
var MIS = { wp: [], dirty: false, sel: -1, drag: -1, fit: true, view: { cx: 0, cy: 0, sc: 4 }, origin: null };
const M_LAT = 111319.49;
function misOrigin() {   // gốc toạ độ hiển thị: home (suy từ vị trí máy − khoảng cách/hướng tới home), nếu không có thì vị trí máy
  const T = S.T;
  if (T && T.gps && T.gps[0]) {
    const lat = T.gps[2], lon = T.gps[3];
    // gốc cố định: chỉ đặt lại khi có home mới cách gốc cũ > 5 m (tránh bản đồ trôi theo nhiễu GPS)
    if (T.nav && (T.nav[0] & 64) && T.nav[8] > 0) {
      const br = T.nav[9] * Math.PI / 180, d = T.nav[8], h = [lat - d * Math.cos(br) / M_LAT, lon - d * Math.sin(br) / (M_LAT * Math.cos(lat * Math.PI / 180))];
      if (!MIS.origin || !MIS.homeSet || Math.hypot(...toNE(MIS.origin, h[0], h[1])) > 5) { MIS.origin = h; MIS.homeSet = true; MIS.fit = true; }
    } else if (!MIS.origin) MIS.origin = [lat, lon];
  }
  if (!MIS.origin && MIS.wp.length) MIS.origin = [MIS.wp[0].lat, MIS.wp[0].lon];
  return MIS.origin;
}
const toNE = (o, lat, lon) => [(lat - o[0]) * M_LAT, (lon - o[1]) * M_LAT * Math.cos(o[0] * Math.PI / 180)];
const toLL = (o, n, e) => [o[0] + n / M_LAT, o[1] + e / (M_LAT * Math.cos(o[0] * Math.PI / 180))];
function misScr(w, h, n, e) { const v = MIS.view; return [w / 2 + (e - v.cx) * v.sc, h / 2 - (n - v.cy) * v.sc]; }
function misWorld(w, h, x, y) { const v = MIS.view; return [v.cy - (y - h / 2) / v.sc, v.cx + (x - w / 2) / v.sc]; }
/* ------------ bản đồ nền: ô Web Mercator, lưu trong trình duyệt (IndexedDB) để dùng ngoài sân không có mạng ------------ */
// Chỉ lưu ô người dùng đã xem / bấm "Lưu vùng" (vài trăm ô, không tải hàng loạt). Bộ nhớ gắn với địa chỉ trang
// (vd http://192.168.4.1): mở trang bằng CÙNG địa chỉ ở nhà và ngoài sân.
const MAP = {
  src: (() => { try { return localStorage.getItem("mapSrc") || "off"; } catch (e) { return "off"; } })(),
  mem: new Map(), db: null, dbTried: false, saved: 0, busy: 0,
  SRC: {
    osm: { url: (z, x, y) => `https://tile.openstreetmap.org/${z}/${x}/${y}.png`, max: 19, attr: "© OpenStreetMap contributors" },
    sat: { url: (z, x, y) => `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}`, max: 19, attr: "Ảnh: Esri, Maxar, Earthstar Geographics" },
  },
};
$("#mapSrc").value = MAP.src;
$("#mapSrc").onchange = e => { MAP.src = e.target.value; try { localStorage.setItem("mapSrc", MAP.src); } catch (x) {} S.dirty = true; };
function mapDb() {
  if (MAP.db || MAP.dbTried) return Promise.resolve(MAP.db);
  MAP.dbTried = true;
  return new Promise(res => {
    try {
      const rq = indexedDB.open("fcTiles", 1);
      rq.onupgradeneeded = () => rq.result.createObjectStore("t");
      rq.onsuccess = () => { MAP.db = rq.result; res(MAP.db); };
      rq.onerror = () => res(null);
    } catch (e) { res(null); }
  });
}
const dbGet = k => mapDb().then(db => db ? new Promise(res => { try { const r = db.transaction("t").objectStore("t").get(k); r.onsuccess = () => res(r.result || null); r.onerror = () => res(null); } catch (e) { res(null); } }) : null);
const dbPut = (k, v) => mapDb().then(db => { if (db) try { db.transaction("t", "readwrite").objectStore("t").put(v, k); } catch (e) {} });
function blobImg(b) { return new Promise(res => { const im = new Image(); im.onload = () => res(im); im.onerror = () => res(null); im.src = URL.createObjectURL(b); }); }
// Lấy ô: bộ nhớ -> IndexedDB -> Internet (lưu lại). Trả về ảnh nếu đã có sẵn, không thì null và tự vẽ lại khi tải xong.
function mapTile(src, z, x, y, persist = true) {
  const k = `${src}/${z}/${x}/${y}`, m = MAP.mem.get(k);
  if (m !== undefined) return m === "wait" || m === "fail" ? null : m;
  MAP.mem.set(k, "wait"); MAP.busy++;
  const done = im => { MAP.mem.set(k, im || "fail"); MAP.busy--; S.dirty = true; if (MAP.mem.size > 600) MAP.mem.delete(MAP.mem.keys().next().value); return im; };
  return void dbGet(k).then(b => b ? blobImg(b).then(done) :
    fetch(MAP.SRC[src].url(z, x, y)).then(r => { if (!r.ok) throw 0; return r.blob(); })
      .then(b => { if (persist) { dbPut(k, b); MAP.saved++; } return blobImg(b); }).then(done)
      .catch(() => { const im = new Image(); im.onload = () => done(im); im.onerror = () => done(null); im.src = MAP.SRC[src].url(z, x, y); })), null;
}
const lon2t = (lon, z) => (lon + 180) / 360 * 2 ** z;
const lat2t = (lat, z) => { const r = lat * Math.PI / 180; return (1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2 * 2 ** z; };
const t2lon = (x, z) => x / 2 ** z * 360 - 180;
const t2lat = (y, z) => { const n = Math.PI * (1 - 2 * y / 2 ** z); return Math.atan(Math.sinh(n)) * 180 / Math.PI; };
function mapZoom(o, sc) { const src = MAP.SRC[MAP.src]; return Math.max(3, Math.min(src.max, Math.round(Math.log2(156543.03 * Math.cos(o[0] * Math.PI / 180) * sc)))); }
function mapTilesInView(o, w, h, z) {
  const [n0, e0] = misWorld(w, h, 0, h), [n1, e1] = misWorld(w, h, w, 0), sw = toLL(o, n0, e0), ne = toLL(o, n1, e1);
  const x0 = Math.floor(lon2t(sw[1], z)), x1 = Math.floor(lon2t(ne[1], z)), y0 = Math.floor(lat2t(ne[0], z)), y1 = Math.floor(lat2t(sw[0], z));
  return { x0, x1, y0, y1 };
}
function drawMapBg(g, w, h, o) {
  if (MAP.src === "off" || !MAP.SRC[MAP.src]) return false;
  const z = mapZoom(o, MIS.view.sc), r = mapTilesInView(o, w, h, z);
  if ((r.x1 - r.x0 + 1) * (r.y1 - r.y0 + 1) > 80) return false;           // phóng quá xa: chỉ vẽ lưới
  let drawn = 0;
  for (let x = r.x0; x <= r.x1; x++) for (let y = r.y0; y <= r.y1; y++) {
    const [aN, aE] = toNE(o, t2lat(y, z), t2lon(x, z)), [bN, bE] = toNE(o, t2lat(y + 1, z), t2lon(x + 1, z));
    const [sx0, sy0] = misScr(w, h, aN, aE), [sx1, sy1] = misScr(w, h, bN, bE);
    let im = mapTile(MAP.src, z, x, y), sub = null;
    if (!im) {                                      // chưa có: tạm dùng ô mức thấp hơn (phóng to một phần)
      const p = mapTile(MAP.src, z - 1, x >> 1, y >> 1);
      if (p) { im = p; sub = [(x & 1) * 128, (y & 1) * 128, 128, 128]; }
    }
    if (!im) continue;
    try { sub ? g.drawImage(im, ...sub, sx0, sy0, sx1 - sx0 + 0.5, sy1 - sy0 + 0.5) : g.drawImage(im, sx0, sy0, sx1 - sx0 + 0.5, sy1 - sy0 + 0.5); drawn++; } catch (e) {}
  }
  g.fillStyle = "rgba(0,0,0,.55)"; g.font = "10px system-ui"; const at = MAP.SRC[MAP.src].attr, tw = g.measureText(at).width;
  g.fillRect(w - tw - 10, h - 16, tw + 10, 16); g.fillStyle = "#fff"; g.fillText(at, w - tw - 5, h - 4);
  $("#mapTxt").textContent = MAP.busy ? "Đang tải bản đồ…" : drawn ? "" : "Chưa có ô bản đồ cho vùng này (cần Internet một lần).";
  return drawn > 0;
}
$("#mapSave").onclick = async () => {
  const o = misOrigin(); if (!o || MAP.src === "off") { toast("Chọn nền bản đồ / vệ tinh và chờ có vị trí trước", 1); return; }
  const c = $("#misCv"), r0 = c.getBoundingClientRect(), z0 = mapZoom(o, MIS.view.sc), list = [];
  for (const z of [z0 - 1, z0, z0 + 1]) { if (z < 3 || z > MAP.SRC[MAP.src].max) continue; const r = mapTilesInView(o, r0.width, r0.height, z); for (let x = r.x0; x <= r.x1; x++) for (let y = r.y0; y <= r.y1; y++) list.push([z, x, y]); }
  if (list.length > 250) { toast(`Vùng quá rộng (${list.length} ô) — phóng to hơn rồi lưu`, 1); return; }
  let ok = 0;
  for (const [z, x, y] of list) {
    const k = `${MAP.src}/${z}/${x}/${y}`;
    if (await dbGet(k)) { ok++; continue; }
    try { const r = await fetch(MAP.SRC[MAP.src].url(z, x, y)); if (r.ok) { await dbPut(k, await r.blob()); ok++; } } catch (e) {}
  }
  toast(ok === list.length ? `Đã lưu ${ok} ô bản đồ — ngoài sân mở trang bằng cùng địa chỉ là xem được` : `Lưu được ${ok}/${list.length} ô (thiếu Internet hoặc máy chủ chặn)`, ok === list.length ? 0 : 1);
};
function drawMis() {
  const c = $("#misCv"), [g, w, h] = sizeCanvas(c), o = misOrigin(), T = S.T;
  g.clearRect(0, 0, w, h);
  if (!o) { g.fillStyle = css("--mute"); g.font = "13px system-ui"; g.fillText("Chờ GPS fix hoặc tải mission từ FC…", 12, 22); return; }
  const pts = MIS.wp.map(p => toNE(o, p.lat, p.lon));
  let veh = null; if (T && T.gps && T.gps[0]) veh = toNE(o, T.gps[2], T.gps[3]);
  if (MIS.fit) {
    const all = pts.concat([[0, 0]], veh ? [veh] : []);
    const ns = all.map(p => p[0]), es = all.map(p => p[1]);
    const n0 = Math.min(...ns), n1 = Math.max(...ns), e0 = Math.min(...es), e1 = Math.max(...es);
    MIS.view = { cx: (e0 + e1) / 2, cy: (n0 + n1) / 2, sc: Math.min(w / Math.max(e1 - e0 + 30, 40), h / Math.max(n1 - n0 + 30, 40)) };
    MIS.fit = false;
  }
  // nền bản đồ (nếu chọn) rồi lưới 10 m
  const bg = drawMapBg(g, w, h, o);
  const v = MIS.view, step = v.sc * 10 < 14 ? 50 : 10;
  g.strokeStyle = bg ? "rgba(255,255,255,.25)" : css("--line"); g.lineWidth = 1; g.beginPath();
  const [wn0, we0] = misWorld(w, h, 0, h), [wn1, we1] = misWorld(w, h, w, 0);
  for (let e = Math.ceil(we0 / step) * step; e <= we1; e += step) { const [x] = misScr(w, h, 0, e); g.moveTo(x, 0); g.lineTo(x, h); }
  for (let n = Math.ceil(wn0 / step) * step; n <= wn1; n += step) { const [, y] = misScr(w, h, n, 0); g.moveTo(0, y); g.lineTo(w, y); }
  g.stroke();
  g.fillStyle = css("--mute"); g.font = "11px system-ui"; g.fillText(`lưới ${step} m · N ↑`, 8, h - 8);
  // vòng hàng rào
  const fr = pval("FENCE_RADIUS"); if (fr > 1) { const [hx, hy] = misScr(w, h, 0, 0); g.strokeStyle = css("--crit"); g.setLineDash([6, 4]); g.beginPath(); g.arc(hx, hy, fr * v.sc, 0, 7); g.stroke(); g.setLineDash([]); }
  // đường bay
  const cur = T && T.x && T.x[11] === 1 ? T.x[12] : -1;
  g.strokeStyle = css("--auto"); g.lineWidth = 2; g.beginPath(); pts.forEach((p, i) => { const [x, y] = misScr(w, h, p[0], p[1]); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke();
  // home
  { const [x, y] = misScr(w, h, 0, 0); g.fillStyle = css("--ok"); g.beginPath(); g.moveTo(x, y - 8); g.lineTo(x + 7, y + 6); g.lineTo(x - 7, y + 6); g.closePath(); g.fill(); g.fillStyle = css("--fg"); g.fillText("H", x + 9, y + 4); }
  // điểm
  pts.forEach((p, i) => {
    const [x, y] = misScr(w, h, p[0], p[1]), wp = MIS.wp[i];
    g.fillStyle = i === cur ? css("--warn") : i === MIS.sel ? css("--accent") : css("--auto"); g.beginPath(); g.arc(x, y, 10, 0, 7); g.fill();
    g.fillStyle = "#fff"; g.font = "bold 11px system-ui"; g.textAlign = "center"; g.fillText(wp.land ? "L" : String(i + 1), x, y + 4); g.textAlign = "left";
    g.fillStyle = css("--mute"); g.font = "10px system-ui"; g.fillText(`${Math.round(wp.alt)}m${wp.hold ? " " + wp.hold + "s" : ""}`, x + 12, y - 6);
  });
  // máy
  if (veh) {
    const [x, y] = misScr(w, h, veh[0], veh[1]), a = (T.att[2] || 0) * Math.PI / 180;
    g.save(); g.translate(x, y); g.rotate(a); g.fillStyle = css("--crit"); g.beginPath(); g.moveTo(0, -11); g.lineTo(7, 8); g.lineTo(0, 4); g.lineTo(-7, 8); g.closePath(); g.fill(); g.restore();
  }
}
function renderWpTbl() {
  const tb = $("#wpTbl");
  tb.innerHTML = MIS.wp.map((p, i) => `<tr data-wi="${i}"${i === MIS.sel ? ' class="pend"' : ""}><td>${i + 1}</td>
    <td class="num"><input type="number" step="0.000001" data-wf="lat" value="${p.lat.toFixed(7)}" style="width:110px"></td>
    <td class="num"><input type="number" step="0.000001" data-wf="lon" value="${p.lon.toFixed(7)}" style="width:118px"></td>
    <td class="num"><input type="number" step="1" min="1" max="500" data-wf="alt" value="${p.alt}" style="width:64px"></td>
    <td class="num"><input type="number" step="1" min="0" max="600" data-wf="hold" value="${p.hold}" style="width:58px"></td>
    <td><input type="checkbox" data-wf="land"${p.land ? " checked" : ""}></td>
    <td><button class="btn small" data-wdel="${i}" title="Xóa">✕</button></td></tr>`).join("") || `<tr><td colspan="7" class="muted small">Chưa có điểm — bấm lên bản đồ để thêm</td></tr>`;
}
$("#wpTbl").addEventListener("change", e => {
  const tr = e.target.closest("tr[data-wi]"), f = e.target.dataset.wf; if (!tr || !f) return;
  const p = MIS.wp[+tr.dataset.wi]; p[f] = f === "land" ? (e.target.checked ? 1 : 0) : +e.target.value; MIS.dirty = true;
});
$("#wpTbl").addEventListener("click", e => {
  const d = e.target.closest("[data-wdel]"); if (d) { MIS.wp.splice(+d.dataset.wdel, 1); MIS.sel = -1; MIS.dirty = true; renderWpTbl(); return; }
  const tr = e.target.closest("tr[data-wi]"); if (tr) { MIS.sel = +tr.dataset.wi; }
});
(() => {
  const c = $("#misCv");
  const pos = e => { const r = c.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top, r.width, r.height]; };
  c.addEventListener("pointerdown", e => {
    const o = misOrigin(); if (!o) return;
    const [x, y, w, h] = pos(e);
    const hit = MIS.wp.findIndex(p => { const [n, ee] = toNE(o, p.lat, p.lon), [sx, sy] = misScr(w, h, n, ee); return Math.hypot(sx - x, sy - y) < 14; });
    if (hit >= 0) { MIS.sel = MIS.drag = hit; c.setPointerCapture(e.pointerId); renderWpTbl(); return; }
    if (MIS.wp.length >= 32) { toast("Tối đa 32 điểm", 1); return; }
    const [n, ee] = misWorld(w, h, x, y), [lat, lon] = toLL(o, n, ee), last = MIS.wp[MIS.wp.length - 1];
    MIS.wp.push({ lat, lon, alt: last ? last.alt : Math.round(pval("RTH_ALT") || 15), hold: 0, land: 0 }); MIS.sel = MIS.wp.length - 1; MIS.dirty = true; renderWpTbl();
  });
  c.addEventListener("pointermove", e => {
    if (MIS.drag < 0) return; const o = misOrigin(), [x, y, w, h] = pos(e), [n, ee] = misWorld(w, h, x, y), [lat, lon] = toLL(o, n, ee);
    Object.assign(MIS.wp[MIS.drag], { lat, lon }); MIS.dirty = true; S.dirty = true;
  });
  c.addEventListener("pointerup", () => { if (MIS.drag >= 0) { MIS.drag = -1; renderWpTbl(); } });
  c.addEventListener("wheel", e => { e.preventDefault(); S.dirty = true; MIS.view.sc = Math.min(40, Math.max(0.2, MIS.view.sc * (e.deltaY < 0 ? 1.2 : 1 / 1.2))); }, { passive: false });
})();
$("#wpFit").onclick = () => { MIS.fit = true; S.dirty = true; };
$("#wpClear").onclick = async () => { if (MIS.wp.length && await ask("Xóa hết điểm?", "Chỉ xóa trên trang; FC giữ mission cũ cho tới khi bấm Gửi lên FC.", "Xóa")) { MIS.wp = []; MIS.dirty = true; renderWpTbl(); } };
$("#wpAddHere").onclick = () => {
  const T = S.T; if (!T || !T.gps || !T.gps[0]) { toast("Chưa có GPS fix", 1); return; }
  MIS.wp.push({ lat: T.gps[2], lon: T.gps[3], alt: Math.max(2, Math.round(T.ae || T.alt || 10)), hold: 0, land: 0 }); MIS.dirty = true; renderWpTbl();
};
$("#wpGet").onclick = () => send({ cmd: "mis_get" });
$("#wpSend").onclick = () => {
  const bad = MIS.wp.findIndex(p => !(p.alt >= 1 && p.alt <= 500) || !p.lat || !p.lon);
  if (bad >= 0) { toast(`Điểm ${bad + 1}: độ cao phải 1..500 m và có toạ độ`, 1); return; }
  const li = MIS.wp.findIndex(p => p.land); if (li >= 0 && li < MIS.wp.length - 1) toast(`Điểm ${li + 1} là hạ cánh — các điểm sau đó sẽ không bay`, 1);
  if (send({ cmd: "mis_set", wp: MIS.wp.map(p => [+p.lat.toFixed(7), +p.lon.toFixed(7), p.alt, p.hold, p.land ? 1 : 0]) })) { MIS.dirty = false; $("#wpStat").textContent = `Đã gửi ${MIS.wp.length} điểm`; }
};
renderWpTbl();

/* ------------ follow-me: GPS điện thoại ------------ */
let folWatch = null;
$("#folGo").onclick = () => {
  const warn = $("#folWarn");
  if (folWatch != null) { navigator.geolocation.clearWatch(folWatch); folWatch = null; $("#folGo").textContent = "Gửi GPS điện thoại"; pill($("#folPill"), "", "Tắt"); return; }
  if (!window.isSecureContext || !navigator.geolocation) {
    warn.hidden = false; warn.className = "banner small warn";
    warn.textContent = "Trình duyệt chỉ cho đọc GPS trên trang HTTPS, còn FC phục vụ trang qua http://192.168.4.1 nên nút này thường bị chặn. Hãy dùng QGroundControl trên điện thoại (Follow Me gửi FOLLOW_TARGET qua MAVLink), hoặc một script gửi lệnh follow_pos qua WebSocket.";
    if (!S.demo) return;
  }
  warn.hidden = true;
  if (S.demo) { pill($("#folPill"), "ok", "Đang gửi (mô phỏng)"); folWatch = -1; $("#folGo").textContent = "Dừng"; return; }
  let last = null;
  folWatch = navigator.geolocation.watchPosition(p => {
    const c = p.coords; let vn = 0, ve = 0;
    if (c.speed != null && c.heading != null && !isNaN(c.heading)) { vn = c.speed * Math.cos(c.heading * Math.PI / 180); ve = c.speed * Math.sin(c.heading * Math.PI / 180); }
    else if (last) { const dt = (p.timestamp - last.timestamp) / 1000; if (dt > 0.3) { const [n, e] = toNE([last.coords.latitude, last.coords.longitude], c.latitude, c.longitude); vn = n / dt; ve = e / dt; } }
    last = p; send({ cmd: "follow_pos", lat: c.latitude, lon: c.longitude, vn, ve });
    $("#folTxt").textContent = `±${Math.round(c.accuracy)} m · ${fx(Math.hypot(vn, ve), 1)} m/s`; pill($("#folPill"), "ok", "Đang gửi");
  }, err => { toast("GPS điện thoại: " + err.message, 1); }, { enableHighAccuracy: true, maximumAge: 0, timeout: 5000 });
  $("#folGo").textContent = "Dừng";
};

/* ------------ compassmot ------------ */
$("#cmGo").onclick = async () => { if (await ask("Compassmot", "Máy đã được BUỘC CHẶT xuống đất và mọi người đứng xa cánh quạt?", "Đã buộc chặt")) send({ cmd: "compassmot_start" }); };
$("#cmNo").onclick = () => send({ cmd: "compassmot_cancel" });

/* ------------ trình hướng dẫn sơ đồ motor ------------ */
const POSN = ["M1 trước-trái", "M2 trước-phải", "M3 sau-phải", "M4 sau-trái"];
var WZ = { on: false, port: 0, pos: [0, 0, 0, 0], bad: [], stage: 0, timer: null };
function wzSpin() { if (WZ.on && WZ.stage === 0) send({ cmd: "motor_test", motor: WZ.port, value: 0.08, port: true, confirm: true }); }
function wzRender() {
  const b = $("#wzBox");
  if (!WZ.on) { b.innerHTML = ""; return; }
  if (WZ.port > 4) {
    const map = WZ.pos.map((p, i) => [i, p]); const wrong = WZ.bad;
    const allWrong = wrong.length === 4, rev = pval("MOT_YAW_REV") > 0.5;
    b.innerHTML = `<div class="banner small info">Sơ đồ mới: ${map.map(([i, p]) => `${POSN[i].split(" ")[0]} ← cổng ${p}`).join(" · ")}</div>` +
      (wrong.length ? `<div class="banner small ${allWrong ? "warn" : "crit"}" style="margin-top:6px">${allWrong ? `Cả 4 motor đều ngược chiều: đây là kiểu props-out. Bấm Lưu sẽ đặt MOT_YAW_REV = ${rev ? 0 : 1} (đảo lệnh yaw) — nhớ lắp cánh theo chiều quay mới.` : `Sai chiều: ${wrong.map(i => POSN[i]).join(", ")}. Đổi chỗ 2 trong 3 dây motor đó (ESC PWM), hoặc đảo chiều trong BLHeli/Bluejay (DShot).`}</div>` : `<div class="small ok" style="margin-top:6px">Cả 4 motor đúng chiều.</div>`) +
      `<div class="row" style="margin-top:8px"><button class="btn pri" id="wzSave">Lưu sơ đồ</button></div>`;
    $("#wzSave").onclick = () => {
      WZ.pos.forEach((p, i) => send({ cmd: "set_param", name: "MOT_MAP" + (i + 1), value: p }));
      if (allWrong) send({ cmd: "set_param", name: "MOT_YAW_REV", value: rev ? 0 : 1 });
      setTimeout(() => send({ cmd: "save_params" }), 300); toast("Đã lưu sơ đồ motor"); wzEnd();
    };
    return;
  }
  if (WZ.stage === 0) {
    b.innerHTML = `<div>Cổng ESC <b>${WZ.port}</b> đang quay nhẹ. Motor ở <b>vị trí nào</b> đang quay?</div><div class="mbtn" style="margin-top:6px">` +
      POSN.map((n, i) => `<button class="btn" data-wzp="${i}"${WZ.pos[i] ? " disabled" : ""}>${n}</button>`).join("") + `</div>`;
  } else {
    const i = WZ.cur, ccw = (i === 0 || i === 2) !== (pval("MOT_YAW_REV") > 0.5);
    b.innerHTML = `<div>${POSN[i]} phải quay <b>${ccw ? "NGƯỢC" : "THUẬN"} chiều kim đồng hồ</b> (nhìn từ trên). Đúng không?</div><div class="row" style="margin-top:6px"><button class="btn" data-wzd="1">Đúng chiều</button><button class="btn" data-wzd="0">Sai chiều</button></div>`;
  }
}
$("#wzBox").addEventListener("click", e => {
  const p = e.target.closest("[data-wzp]"), d = e.target.closest("[data-wzd]");
  if (p) { WZ.cur = +p.dataset.wzp; WZ.pos[WZ.cur] = WZ.port; WZ.stage = 1; wzRender(); }
  if (d) { if (d.dataset.wzd === "0") WZ.bad.push(WZ.cur); WZ.port++; if (WZ.port > 4) { clearInterval(WZ.timer); WZ.timer = null; send({ cmd: "motor_stop" }); } WZ.stage = 0; wzSpin(); wzRender(); }
});
function wzEnd() { WZ.on = false; clearInterval(WZ.timer); WZ.timer = null; if (S.conn) send({ cmd: "motor_stop" }); wzRender(); }
$("#wzGo").onclick = () => {
  if (!$("#propsOff").checked) { toast("Tick 'Tôi đã tháo hết cánh quạt' trước", 1); return; }
  if (S.T && S.T.arm) { toast("Đang ARM", 1); return; }
  stopMotorTest(); Object.assign(WZ, { on: true, port: 1, pos: [0, 0, 0, 0], bad: [], stage: 0 });
  clearInterval(WZ.timer); WZ.timer = setInterval(wzSpin, 400); wzSpin(); wzRender();
};
$("#wzStop").onclick = wzEnd;

/* ------------ OTA ------------ */
$("#otaGo").onclick = () => {
  const f = $("#otaFile").files[0]; if (!f) { toast("Chọn file .bin trước", 1); return; }
  if (S.demo) { toast("OTA không chạy trong chế độ mô phỏng", 1); return; }
  const host = S.ws ? new URL(S.ws.url).host : $("#host").value;
  const fd = new FormData(); fd.append("firmware", f, f.name);
  const x = new XMLHttpRequest(); x.open("POST", "http://" + host + "/update");
  x.upload.onprogress = e => { if (e.lengthComputable) { const p = e.loaded / e.total * 100; $("#otaProg").style.width = p + "%"; $("#otaTxt").textContent = p.toFixed(0) + "%"; } };
  x.onload = () => { $("#otaTxt").textContent = x.status === 200 ? "Hoàn tất — FC đang khởi động lại" : "Lỗi: " + x.responseText; };
  x.onerror = () => { $("#otaTxt").textContent = "Lỗi kết nối"; };
  x.send(fd);
};

/* ------------ info ------------ */
const PROTO_NAMES = ["PWM400", "OneShot125", "DShot300", "DShot600", "PWM sync"];
function renderEscInfo() {
  const run = S.info.esc, want = PROTO_NAMES[Math.round(pval("ESC_PROTO") ?? -1)];
  if (!run) return;
  const dshot = /DShot/.test(run);
  let html = `FC đang chạy <b>${esc(run)}</b>.`;
  if (want && want !== run) html += ` Đã chọn <b>${want}</b>, cần khởi động lại để áp dụng.`;
  else if (dshot) html += " DShot là tín hiệu số, ESC tự biết dải ga nên <b>không cần và không thể</b> calib. Chỉ chuyển sang PWM/OneShot nếu ESC của bạn không hỗ trợ DShot.";
  else html += " Có thể calib theo 3 bước dưới.";
  $("#escInfo").innerHTML = html;
  ["#escHi", "#escLo", "#escEnd"].forEach(id => $(id).disabled = dshot || (want && want !== run));
}
function renderInfo() {
  const i = S.info;
  const rows = [["Firmware", `${i.fw} v${i.ver}`], ["Build", i.build], ["Chip", `${i.chip} rev ${i.rev} @ ${i.cpu} MHz`], ["Flash / PSRAM", `${(i.flash / 1048576).toFixed(0)} MB / ${(i.psram / 1048576).toFixed(1)} MB`],
    ["Heap trống", `${(i.heap / 1024).toFixed(0)} KB`], ["Firmware / còn trống", `${(i.sketch / 1024).toFixed(0)} KB / ${(i.sketchFree / 1024).toFixed(0)} KB`], ["MAC", i.mac], ["IP", i.ip],
    ["Lý do reset", i.reset], ["ESC", i.esc], ["IMU byte order", i.imuEndian], ["BMP280", "0x" + (i.baroAddr || 0).toString(16).toUpperCase()]];
  $("#infoKv").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${esc(v ?? "—")}</dd>`).join("");
  $("#wMode").value = i.wifiMode || 0; $("#wSsid").value = i.ssid || ""; $("#wApSsid").value = i.apSsid || "";
  renderEscInfo();
}

/* ------------ static RC bars, motor bars ------------ */
$("#rcBars").innerHTML = Array.from({ length: 16 }, (_, i) => `<div class="lab" id="rcl${i}">CH${i + 1}</div><div class="bar center"><i id="rcb${i}"></i><span id="rcv${i}">—</span></div>`).join("");
$("#motBars").innerHTML = [1, 2, 3, 4].map(i => `<div class="row" style="gap:8px;flex-wrap:nowrap"><span class="mono small" style="width:28px">M${i}</span><div class="bar" style="flex:1"><i id="mb${i}"></i><span id="mv${i}">0%</span></div></div>`).join("");

