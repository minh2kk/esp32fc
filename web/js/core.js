// Lõi giao diện: tiện ích DOM, theme, điều hướng trang/tab, kết nối WebSocket, nhận gói
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
"use strict";
const DEMO_PARAMS = __DEMO_PARAMS__;   // bảng tham số (tên, mô tả, giới hạn) sinh từ src/params.h lúc build
// $: nhớ phần tử theo bộ chọn (updateDom gọi hàng trăm lần/giây); phần tử bị thay (innerHTML) thì tra lại
const _q = new Map();
const $ = s => { let e = _q.get(s); if (!e || !e.isConnected) { e = document.querySelector(s); if (e) _q.set(s, e); } return e; };
const $$ = s => [...document.querySelectorAll(s)];
// Ghi DOM chỉ khi giá trị đổi: gán textContent / className giống hệt vẫn làm trình duyệt tính lại style + bố cục.
// So với giá trị THẬT đang có (getter gốc) nên luôn đúng, kể cả khi nơi khác đã sửa phần tử.
(() => {
  const dT = Object.getOwnPropertyDescriptor(Node.prototype, "textContent");
  Object.defineProperty(Node.prototype, "textContent", { configurable: true, get: dT.get,
    set(v) { v = v == null ? "" : String(v); if (this.nodeType === 1 && this.childNodes.length <= 1 && dT.get.call(this) === v) return; dT.set.call(this, v); } });
  const dC = Object.getOwnPropertyDescriptor(Element.prototype, "className");
  Object.defineProperty(Element.prototype, "className", { configurable: true, get: dC.get,
    set(v) { if (dC.get.call(this) === v) return; dC.set.call(this, v); } });
})();
// innerHTML lớn (bảng, danh sách) cập nhật 10 lần/giây: chỉ ghi khi chuỗi HTML khác lần ghi trước của chính hàm này
function setH(el, html) { if (!el) return; if (el._h === html && el.childNodes.length) return; el._h = html; el.innerHTML = html; }
function setW(el, w) { if (el && el._w !== w) { el._w = w; el.style.width = w; } }
const MODES = ["ACRO", "ANGLE", "ALTHOLD", "HORIZON", "POSHOLD", "RTH", "AUTO", "MISSION"];
const BOXES = ["Tắt", "ARM", "ANGLE", "HORIZON", "ALTHOLD", "AIRMODE", "FAILSAFE", "POSHOLD", "RTH", "AUTO CẤT/HẠ", "AUTOTUNE",
  "MISSION", "ORBIT", "CRUISE", "HEADLESS", "FOLLOW", "CÒI TÌM MÁY"];
const NAV_N = ["", "MISSION", "ORBIT", "CRUISE", "FOLLOW"];
const MIS_ST = ["bay tới", "chờ tại điểm", "hạ cánh", "xong"];
const AF_ST = ["—", "TĂNG GA", "LEO", "TREO", "HẠ", "CHẠM ĐẤT"];
const AT_ST = ["Tắt", "Chờ treo ổn định", "Đang đo", "Đang phân tích", "Xong — đang bay PID mới", "Lỗi"];
const AXN = ["Roll", "Pitch", "Yaw"];
const RTH_ST = ["—", "LEO", "BAY VỀ", "CHỜ", "HẠ", "HỦY"];
const RTH_WHY = ["", "càng bay càng xa home", "không tiến về được", "mất GPS / la bàn"];
// Tên chế độ đang chạy, ghép từ bitmask (vd "ANGLE+ALTHOLD")
function modeText(T) {
  const rth = T.rth && T.rth[0] >= 1 && T.rth[0] <= 4 ? "RTH·" + RTH_ST[T.rth[0]] : "";
  if (rth) return (T.fs ? "FAILSAFE·" : T.rth[3] ? "FS·" : "") + rth;
  if (T.fs) return (T.lnd & 2) ? ((T.am & 128) ? "FAILSAFE·HẠ·GIỮ VT" : "FAILSAFE·HẠ") : "FAILSAFE";
  const X = T.x || [];
  if (X[0] === 2 && T.arm) return "HẠ CÁNH TỰ ĐỘNG";
  const hl = X[16] ? "+HEADLESS" : "";
  if (X[11]) return NAV_N[X[11]] + (X[11] === 1 ? ` ${Math.min(X[12] + 1, X[13])}/${X[13]}` : "") + hl;
  const tune = T.atn && T.atn[0] >= 1 && T.atn[0] <= 3 ? "·TUNE " + AXN[T.atn[1]] : "";
  if (T.auto && T.auto[0]) return "AUTO·" + AF_ST[T.auto[0]] + ((T.am & 128) ? "+GIỮ VT" : "") + tune;
  if (T.am & 128) return "POSHOLD" + (T.am & 32 ? "+AIR" : "") + hl + tune;
  if (T.am == null) return MODES[T.mode] || "?";
  const a = T.am, att = a & 8 ? "HORIZON" : a & 4 ? "ANGLE" : "ACRO";
  return att + (a & 16 ? "+ALTHOLD" : "") + (a & 32 ? "+AIR" : "") + hl + tune;
}
const BLOCKS = ["Không có tín hiệu RC", "Ga chưa về thấp", "Máy nghiêng quá ARM_MAX_ANG", "Gyro chưa hiệu chuẩn — giữ máy đứng yên",
  "IMU lỗi", "Đang failsafe — gạt ARM về OFF", "Pin quá yếu", "Đang test động cơ / hiệu chuẩn ESC", "Đang hiệu chuẩn",
  "Gạt công tắc ARM về OFF trước", "Đang khởi động", "Đang lưu blackbox vào flash — chờ vài giây (gạt ARM sẽ dừng lưu)"];
const S = { ws: null, demo: false, conn: false, T: null, P: {}, order: [], pend: {}, info: {}, lastTl: 0, magPts: [], hist: [], paused: false };

/* ------------ helpers ------------ */
// Biến CSS dùng khi vẽ canvas: getComputedStyle buộc trình duyệt tính lại style -> nhớ lại, chỉ đọc lại khi đổi giao diện
const _css = new Map();
const css = n => { let v = _css.get(n); if (v === undefined) { v = getComputedStyle(document.documentElement).getPropertyValue(n).trim(); _css.set(n, v); } return v; };
matchMedia("(prefers-color-scheme: light)").addEventListener("change", () => { _css.clear(); S.dirty = true; });
const fx = (v, d = 1) => (v == null || isNaN(v)) ? "—" : Number(v).toFixed(d);
function esc(s) { return String(s).replace(/[&<>"]/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c])); }
function toast(msg, sev = 0) {
  const d = document.createElement("div"); d.className = "toast s" + sev; d.textContent = msg;
  $("#toasts").appendChild(d); setTimeout(() => d.remove(), sev ? 6000 : 3500);
}
function ask(title, body, yesLabel = "Đồng ý") {
  return new Promise(res => {
    $("#mdT").textContent = title; $("#mdB").textContent = body; $("#mdYes").textContent = yesLabel; $("#modal").hidden = false;
    const done = v => { $("#modal").hidden = true; $("#mdYes").onclick = $("#mdNo").onclick = null; res(v); };
    $("#mdYes").onclick = () => done(true); $("#mdNo").onclick = () => done(false);
  });
}
function logMsg(m, sev = 0, when = null) {
  const t = (when || new Date()).toLocaleTimeString("vi-VN", { hour12: false });
  const d = document.createElement("div"); d.className = "s" + sev;
  d.innerHTML = `<span class="t">${t}</span>`; d.appendChild(document.createTextNode(m));
  const L = $("#log"); L.appendChild(d); while (L.children.length > 300) L.firstChild.remove(); L.scrollTop = L.scrollHeight;
}
// Kích thước canvas lấy từ ResizeObserver (không gọi getBoundingClientRect mỗi lần vẽ — buộc tính lại bố cục)
const _ro = new ResizeObserver(es => { for (const e of es) { const r = e.contentRect; e.target._r = { width: r.width, height: r.height }; } S.dirty = true; });
function sizeCanvas(c) {
  if (!c._ro) { c._ro = true; _ro.observe(c); }
  const r = (c._r && c._r.width) ? c._r : c.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.round(r.width * dpr)), h = Math.max(1, Math.round(r.height * dpr));
  if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
  const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); return [g, r.width, r.height];
}

/* ------------ theme ------------ */
try { const th = localStorage.getItem("gcs-theme"); if (th) document.documentElement.dataset.theme = th; } catch (e) {}
$("#btnTheme").onclick = () => {
  const cur = document.documentElement.dataset.theme || (matchMedia("(prefers-color-scheme: light)").matches ? "light" : "dark");
  const nx = cur === "dark" ? "light" : "dark"; document.documentElement.dataset.theme = nx; _css.clear(); S.dirty = true;
  try { localStorage.setItem("gcs-theme", nx); } catch (e) {}
};

/* ------------ navigation ------------ */
// Trang / tab đang mở: updateDom và frame chỉ làm việc cho phần đang nhìn thấy (không đọc offsetParent mỗi khung hình)
S.page = "data"; S.sub = { setup: "sens", tune: "pid" };
const onPg = (p, sp) => S.page === p && (!sp || S.sub[p] === sp);
function showPage(p) {
  S.page = p; S.dirty = true;
  $$("#rail button").forEach(b => { b.classList.toggle("act", b.dataset.page === p); if (b.dataset.page === p) b.setAttribute("aria-current", "page"); else b.removeAttribute("aria-current"); });
  $$(".page").forEach(s => s.classList.toggle("act", s.id === "pg-" + p));
  updateDom();
  if (p !== "setup") stopMotorTest();
  if (p === "mis" && typeof MIS !== "undefined" && MIS && !MIS.loaded && S.conn) { MIS.loaded = true; send({ cmd: "mis_get" }); }
}
$$("#rail button").forEach(b => b.onclick = () => showPage(b.dataset.page));
// Tab con dùng chung: <div class="sub" data-pfx="sp-"> + <div class="spane" id="sp-…">
$$(".sub[data-pfx]").forEach(bar => {
  const page = bar.closest(".page").id.slice(3), pfx = bar.dataset.pfx;
  bar.addEventListener("click", e => {
    const b = e.target.closest("button[data-sp]"); if (!b) return;
    bar.querySelectorAll("button").forEach(x => x.classList.toggle("act", x === b));
    bar.closest(".page").querySelectorAll(":scope > .spane").forEach(s => s.classList.toggle("act", s.id === pfx + b.dataset.sp));
    S.sub[page] = b.dataset.sp; S.dirty = true; drawAccIcons.done = false;
    if (page === "setup" && b.dataset.sp !== "motor") stopMotorTest();
    if (page === "setup" && b.dataset.sp === "led") ledOpen();
    updateDom();
  });
});
if (/^#(data|mis|setup|tune|params|graph|bb|system)$/.test(location.hash)) showPage(location.hash.slice(1));

/* ------------ connection ------------ */
function send(o) {
  if (S.demo) return Demo.cmd(o);
  if (S.ws && S.ws.readyState === 1) { S.ws.send(JSON.stringify(o)); return true; }
  toast("Chưa kết nối với FC", 1); return false;
}
function setConn(state) {
  S.conn = state === "on" || state === "demo";
  const p = $("#pConn"), dot = $("#connDot");
  p.className = "pill " + (state === "on" ? "ok" : state === "demo" ? "info" : "crit");
  setH(p, "<b>Kết nối</b>" + (state === "on" ? "Đã kết nối" : state === "demo" ? "Mô phỏng" : state === "wait" ? "Đang nối…" : "Mất kết nối"));
  dot.className = state === "on" ? "on" : state === "demo" ? "demo" : "";
  $("#btnConn").textContent = S.conn ? "Ngắt" : "Kết nối";
  $("#demoBanner").hidden = state !== "demo";
}
let retryT = null;
// ---- Kết nối WebSocket: tự nối lại, phát hiện kết nối "chết im", đo độ trễ ----
const NET = { host: "", lastRx: 0, rtt: null, rxCount: 0, rxRate: 0, rxBytes: 0, rxBps: 0, retries: 0, backoff: 500, pingT: null, wdT: null };
// ---- Telemetry nhị phân: FC gửi bảng trường (src/telemetry_fields.h) lúc kết nối, sau đó chỉ gửi số ----
// Mỗi khung dựng lại đúng đối tượng như JSON trước đây ("att.0" -> m.att[0]), làm tròn theo số lẻ của bảng.
const TLM = { v: -1, fast: null, full: null };
function tlmSchema(m) {
  const parse = str => str.split(",").filter(Boolean).map(x => { const [p, t, d] = x.split(":"), k = p.split("."); return { k: k[0], i: k.slice(1).map(Number), t, m: 10 ** +d }; });
  TLM.v = m.v; TLM.fast = parse(m.fast); TLM.full = parse(m.full);
}
function tlmDecode(buf) {
  const dv = new DataView(buf), kind = dv.getUint8(0);
  if (dv.getUint8(1) !== TLM.v) return null;                  // chưa nhận / khác bảng: bỏ khung
  if (kind === 3) {                                           // phổ gyro: fs + 3 x 64 int16
    const ax = [0, 1, 2].map(a => Array.from({ length: 64 }, (_, i) => dv.getInt16(6 + (a * 64 + i) * 2, true)));
    return { t: "fft", fs: Math.round(dv.getFloat32(2, true)), ax };
  }
  const sch = kind === 1 ? TLM.fast : kind === 2 ? TLM.full : null;
  if (!sch) return null;
  const m = kind === 1 ? { t: "tl", f: 1 } : { t: "tl" };
  let o = 2;
  for (const f of sch) {
    let v;
    if (f.t === "f") { v = Math.round(dv.getFloat32(o, true) * f.m) / f.m; o += 4; }
    else if (f.t === "u") { v = dv.getUint32(o, true); o += 4; }
    else if (f.t === "i") { v = dv.getInt32(o, true); o += 4; }
    else { v = Math.round(dv.getFloat64(o, true) * f.m) / f.m; o += 8; }
    const n = f.i.length;
    if (!n) { m[f.k] = v; continue; }
    let a = m[f.k] || (m[f.k] = []);
    for (let j = 0; j < n - 1; j++) a = a[f.i[j]] || (a[f.i[j]] = []);
    a[f.i[n - 1]] = v;
  }
  return m;
}
function connect(host) {
  stopDemo();
  clearTimeout(retryT);
  if (S.ws) { S.ws.onclose = S.ws.onmessage = S.ws.onerror = null; try { S.ws.close(); } catch (e) {} }
  host = host || NET.host || $("#host").value.trim();
  NET.host = host;
  if (location.protocol === "https:") { toast("Trang HTTPS không mở được WebSocket tới FC. Hãy mở http://" + host, 2); return; }
  setConn("wait");
  let ws;
  try { ws = new WebSocket("ws://" + host + "/ws"); } catch (e) { scheduleReconnect(); return; }
  S.ws = ws;
  const openTimer = setTimeout(() => { if (ws.readyState !== 1) { try { ws.close(); } catch (e) {} } }, 4000);  // kẹt bắt tay
  ws.onopen = () => {
    clearTimeout(openTimer);
    NET.lastRx = performance.now(); NET.backoff = 500;
    setConn("on"); S.fftOn = undefined; S.cpuOn = undefined; S.cpu = null; if (typeof LED !== "undefined") LED.loaded = false;
    logMsg(`Kết nối WebSocket ${host}${NET.retries ? ` (lần nối lại #${NET.retries})` : ""}`);
    if (document.hidden) send({ cmd: "pause", on: true });
  };
  ws.binaryType = "arraybuffer";
  ws.onmessage = e => {
    NET.lastRx = performance.now(); NET.rxCount++;
    try {
      if (typeof e.data === "string") { NET.rxBytes += e.data.length; const m = JSON.parse(e.data); if (m.t === "tls") tlmSchema(m); else onMsg(m); }
      else { NET.rxBytes += e.data.byteLength; const m = tlmDecode(e.data); if (m) onMsg(m); }
    } catch (x) {}
  };
  ws.onerror = () => {};
  ws.onclose = () => { clearTimeout(openTimer); if (S.ws !== ws) return; setConn("off"); stopMotorTest(); scheduleReconnect(); };
}
function scheduleReconnect() {
  clearTimeout(retryT);
  if (S.demo || !NET.host) return;
  NET.retries++;
  retryT = setTimeout(() => connect(NET.host), NET.backoff);
  NET.backoff = Math.min(3000, NET.backoff * 1.6);
}
// Watchdog phía trình duyệt: không có dữ liệu 3 s -> coi như đứt, đóng và nối lại ngay
setInterval(() => {
  NET.rxRate = NET.rxCount; NET.rxCount = 0; NET.rxBps = NET.rxBytes; NET.rxBytes = 0;
  if (!S.ws || S.demo || document.hidden) return;
  if (S.ws.readyState === 1 && performance.now() - NET.lastRx > (NET.dl ? 20000 : 3000)) {   // đang tải log: FC nhường băng thông
    logMsg(`Không nhận dữ liệu ${NET.dl ? 20 : 3} s — nối lại`, 1);
    const w = S.ws; S.ws = null; w.onclose = null; try { w.close(); } catch (e) {}
    setConn("off"); connect(NET.host);
  }
  if (S.ws && S.ws.readyState === 1) S.ws.send(JSON.stringify({ cmd: "ping", c: Math.round(performance.now()) }));
  if (S.conn && !S.demo) {
    setH($("#pConn"), `<b>Kết nối · ${NET.rxRate} gói/s · ${(NET.rxBps / 1024).toFixed(1)} KB/s</b>${NET.rtt != null ? "trễ " + NET.rtt + " ms" : "…"}`);
  }
}, 1000);
// Tab ẩn: xin FC tạm dừng telemetry (tiết kiệm băng thông); hiện lại: tiếp tục hoặc nối lại
document.addEventListener("visibilitychange", () => {
  if (S.demo || !NET.host) return;
  if (S.ws && S.ws.readyState === 1) S.ws.send(JSON.stringify({ cmd: "pause", on: document.hidden }));
  if (document.hidden) return;
  if (S.ws && S.ws.readyState === 1) NET.lastRx = performance.now();   // cho 3 s để telemetry chạy lại
  else { NET.backoff = 500; connect(NET.host); }
});
addEventListener("online", () => { if (!S.demo && NET.host) { NET.backoff = 500; connect(NET.host); } });
function disconnect() { clearTimeout(retryT); NET.host = ""; if (S.ws) { S.ws.onclose = null; S.ws.close(); S.ws = null; } stopDemo(); setConn("off"); }
$("#btnConn").onclick = () => S.conn ? disconnect() : connect();
$("#btnConn2").onclick = () => { NET.host = ""; NET.backoff = 500; connect(); };
$("#btnDemo").onclick = () => startDemo();

/* ------------ incoming ------------ */
function onMsg(m) {
  switch (m.t) {
    case "tl": {   // FC gửi khung nhanh (f:1, ít trường) xen khung đầy đủ: gộp lại thành trạng thái hiện tại
      if (m.f && !S.T) break;                   // chưa có khung đầy đủ nào: chờ (FC luôn gửi khung đầy đủ trước)
      const T = m.f ? Object.assign({}, S.T, m) : m;
      S.T = T; S.lastTl = performance.now(); pushHist(T); if (REC.on) recPush(T); if (T.cal && T.cal[0] === 4 && m.mg) collectMag(T); break;
    }
    case "params": loadParams(m.list); break;
    case "pv": {   // chỉ có giá trị; tên/mô tả lấy từ bảng tham số build cùng firmware
      const meta = DEMO_PARAMS;
      if (m.n !== meta.length || m.h !== meta[0].n + meta[meta.length - 1].n) { send({ cmd: "get_params_full" }); break; }
      loadParams(meta.map((p, i) => ({ ...p, v: m.v[i] })));
      break;
    }
    case "pong": NET.rtt = Math.max(0, Math.round(performance.now() - m.c)); break;
    case "ka": break;                                  // FC đang gửi log: chỉ báo còn sống
    case "param":
      if (S.P[m.n]) { S.P[m.n].v = m.v; delete S.pend[m.n]; }
      if (!m.ok) toast("Không ghi được " + m.n + (S.T && S.T.arm ? " (đang ARM)" : ""), 1);
      refreshParamViews(); break;
    case "info": S.info = m; renderInfo();
      if (m.frec && S.frecShown !== m.frec) { S.frecShown = m.frec; logMsg(m.frec, 2); toast(m.frec, 2); if (typeof frecLoad === "function") frecLoad(); }
      break;
    case "msghist": {   // thông báo FC phát ra khi chưa có trang web nào kết nối (vd. lúc đang bay)
      const now = Date.now(); let n = 0;
      for (const [q, ago, sev, text] of m.l || []) {
        if (q <= (S.msgQ || 0)) continue;
        S.msgQ = q; n++;
        logMsg(text, sev, new Date(now - ago * 1000));
      }
      if (n) logMsg(`(${n} thông báo phía trên là lịch sử trên FC, phát ra trước khi trang này kết nối)`, 0);
      break;
    }
    case "ack": if (!m.ok) toast((m.msg || "Lệnh bị từ chối") + " [" + m.cmd + "]", 1); else if (m.msg) toast(m.msg, 0); break;
    case "msg": if (m.q) S.msgQ = Math.max(S.msgQ || 0, m.q); logMsg(m.m, m.s); if (m.s >= 1) toast(m.m, m.s); if (/^Flow hiệu chuẩn/.test(m.m)) { const e = $("#flCalRes"); e.textContent = m.m; e.className = "small " + (m.s ? "crit" : "ok"); } break;
    case "i2c": $("#i2cRes").textContent = "Thiết bị I2C: " + m.list; break;
    case "atune": S.at = m; renderAtune(); break;
    case "fft": S.fft = m; S.fftT = performance.now(); break;
    case "cpu": S.cpu = m; S.cpuDirty = true; break;
    case "led": ledRecv(m.c); break;
    case "mis": MIS.wp = m.wp.map(w => ({ lat: +w[0], lon: +w[1], alt: +w[2], hold: +w[3], land: +w[4] })); MIS.dirty = false; MIS.fcVer = m.ver; MIS.fit = true;
      $("#wpStat").textContent = `Đã tải từ FC: ${MIS.wp.length} điểm`; renderWpTbl(); break;
  }
}

