// Bản ghi chuyến bay nhẹ (src/flightrec.cpp): 10 Hz, 20 s cuối mỗi chuyến + 8 thông báo cuối, còn giữ khi FC khởi động
// lại giữa trời (sụt áp / treo) hoặc rút pin ngay sau khi hạ. Danh sách: /frec, một bản ghi: /frec?seq=n
const FR = { list: [], cur: null };
const FR_MODES = ["ACRO", "ANGLE", "ALTHOLD", "HORIZON", "POSHOLD", "RTH", "AUTO", "MISSION"];
const FR_FLAGS = [[1, "ARM"], [2, "đang bay"], [4, "FAILSAFE"], [8, "laser"], [16, "giữ vị trí"], [32, "RTH"], [64, "RTH tự động"],
  [128, "tự hạ cánh"], [256, "pin yếu"], [512, "PIN NGUY HIỂM"], [1024, "core 1 tự giữ"], [2048, "core 0 tiếp quản"],
  [4096, "rung bão hòa"], [8192, "motor 100 %"], [16384, "có sóng RC"], [32768, "chạm đất"]];
function frHost() { return S.ws ? new URL(S.ws.url).host : $("#host").value; }
async function frGet(q) {
  if (S.demo) return frDemo(q);
  const r = await fetch(`http://${frHost()}/frec${q}`, { cache: "no-store" });
  if (!r.ok) throw new Error(r.status === 404 ? "không có" : "HTTP " + r.status);
  return r.json();
}
function frDemo(q) {
  const f = [], n = 200;
  for (let i = 0; i < n; i++) {
    const t = 1300 + i, k = i / n, cell = Math.round(3600 - 520 * k * k - 40 * Math.random()), m = Math.min(255, Math.round(150 + 105 * k * k));
    const fall = i > 185 ? (i - 185) : 0;
    f.push([t, cell, m, Math.max(0, m - 9), m, Math.max(0, m - 5), Math.round(30 * Math.sin(i / 7) + fall * 15), Math.round(-20 + fall * 8),
      Math.round(85 - fall * 6), Math.round(-fall * 40), m, 4, 1 | 2 | 16 | 16384 | (i > 120 ? 256 : 0) | (i > 170 ? 512 | 128 : 0) | (m >= 250 ? 8192 : 0)]);
  }
  const rec = { seq: 7, reset: "Sụt áp nguồn (Brownout)", inFlight: 1, air: 1, why: "FC khởi động lại khi đang ARM", crash: 0, dur: 149.9, task: "", pc: "0x00000000", hz: 10, f,
    m: [[1452, 1, "Pin yếu (3,48 V/cell)"], [1472, 2, "PIN NGUY HIỂM (3,29 V/cell) — HẠ CÁNH"], [1475, 0, "HẠ KHẨN: giữ vị trí GPS trong khi hạ"]] };
  if (q) return Promise.resolve(rec);
  return Promise.resolve([{ seq: 7, reset: rec.reset, inFlight: 1, air: 1, why: rec.why, crash: 0, dur: 149.9, minCell: 3.05, maxMot: 100, task: "", pc: "0x00000000" },
    { seq: 6, reset: "Bình thường (DISARM)", inFlight: 0, air: 0, why: "công tắc ARM", crash: 0, dur: 312.4, minCell: 3.62, maxMot: 71, task: "", pc: "0x00000000" }]);
}
async function frLoad() {
  try { FR.list = await frGet(""); }
  catch (e) { $("#frList").innerHTML = `<span class="small muted">Không tải được (${e.message})</span>`; return; }
  if (!FR.list.length) { $("#frList").innerHTML = `<span class="small muted">Chưa có bản ghi nào — FC tạo một bản ghi mỗi lần DISARM.</span>`; return; }
  $("#frList").innerHTML = FR.list.map((r, i) =>
    `<button class="chip${i ? "" : " act"}" data-fr="${r.seq}" title="${r.reset}">#${r.seq} · ${r.dur.toFixed(0)} s${r.inFlight ? (r.air ? " · ⚠ khởi động lại khi đang bay" : " · ⚠ khởi động lại khi ARM") : r.why ? " · " + r.why : ""}</button>`).join("");
  frOpen(FR.list[0].seq);
}
var frecLoad = frLoad;
async function frOpen(seq) {
  $$("#frList .chip").forEach(b => b.classList.toggle("act", +b.dataset.fr === seq));
  let r;
  try { r = await frGet("?seq=" + seq); } catch (e) { toast("Không đọc được bản ghi: " + e.message, 1); return; }
  FR.cur = r;
  const f = r.f, last = f[f.length - 1] || [], lo = Math.min(...f.map(x => x[1]).filter(v => v > 500));
  const mmax = f.length ? Math.max(...f.map(x => Math.max(x[2], x[3], x[4], x[5]))) : 0;
  const satS = f.filter(x => x[12] & 8192).length / (r.hz || 10);
  const end = r.inFlight ? `<b class="crit">FC khởi động lại khi ${r.air ? "đang bay" : "đang ARM"}</b> — ${r.reset}${r.task ? ` (task ${r.task} @ ${r.pc})` : ""}`
    : `DISARM: ${r.why}${r.crash ? ` (va chạm loại ${r.crash})` : ""}${r.air ? ' — <b class="crit">lúc đang bay</b>' : ""}`;
  const flags = []; for (const [b, n] of FR_FLAGS) if ((last[12] || 0) & b) flags.push(n);
  const hint = [];
  if (r.inFlight && /Brownout/.test(r.reset)) hint.push("Sụt áp: nguồn 5 V / 3,3 V của FC tụt quá thấp — thường do pin kiệt hoặc BEC yếu khi motor kéo dòng lớn. Kiểm tra BEC, tụ lọc, dây nguồn; đừng bay tới lúc pin < 3,5 V/cell.");
  if (r.inFlight && /Panic|WDT|Watchdog/.test(r.reset)) hint.push("Lỗi phần mềm / treo: gửi bản ghi này (kèm task + địa chỉ lỗi) để tìm nguyên nhân.");
  if (satS > 1.5) hint.push(`Motor chạm 100 % trong ${satS.toFixed(1)} s — máy thiếu lực đẩy (pin yếu / nặng / gió).`);
  if (lo < 3300) hint.push(`Pin xuống ${(lo / 1000).toFixed(2)} V/cell khi đang tải.`);
  $("#frSum").innerHTML = [["Kết thúc", end], ["Thời gian bay", r.dur.toFixed(1) + " s (bản ghi giữ " + (f.length / (r.hz || 10)).toFixed(0) + " s cuối)"],
    ["Pin thấp nhất", isFinite(lo) ? (lo / 1000).toFixed(2) + " V/cell" : "—"], ["Motor cao nhất", Math.round(mmax / 2.55) + " %" + (satS ? ` · chạm 100 % ${satS.toFixed(1)} s` : "")],
    ["Khung cuối", last.length ? `${FR_MODES[last[11]] || last[11]} · cao ${(last[8] / 10).toFixed(1)} m · vz ${(last[9] / 100).toFixed(1)} m/s · nghiêng ${(last[6] / 10).toFixed(0)}° / ${(last[7] / 10).toFixed(0)}° · ${flags.join(", ")}` : "—"],
    ...(hint.length ? [["Gợi ý", hint.join("<br>")]] : [])].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("");
  $("#frMsgs").innerHTML = r.m.length ? r.m.map(([t, s, x]) => `<div class="s${s}"><span class="t">${(t / 10).toFixed(1)} s</span> ${x.replace(/</g, "&lt;")}</div>`).join("") : '<span class="muted">Không có thông báo trong chuyến.</span>';
  $("#frCvW").hidden = false; $("#frCsv").disabled = false;
  frDraw();
}
function frDraw() {
  const r = FR.cur; if (!r || $("#frCvW").hidden) return;
  const [g, W, H] = sizeCanvas($("#frCv")), f = r.f, n = f.length; if (n < 2) return;
  g.fillStyle = css("--panel"); g.fillRect(0, 0, W, H);
  const L = 44, R = 8, rows = [
    ["Pin V/cell", [[x => x[1] / 1000, "--s4"]], 3.0, 4.3],
    ["Motor / ga %", [[x => Math.max(x[2], x[3], x[4], x[5]) / 2.55, "--s1"], [x => Math.min(x[2], x[3], x[4], x[5]) / 2.55, "--s2"], [x => x[10] / 2.55, "--mute"]], 0, 100],
    ["Độ cao m", [[x => x[8] / 10, "--s3"]], null, null],
    ["Nghiêng °", [[x => x[6] / 10, "--s1"], [x => x[7] / 10, "--s2"]], null, null]];
  const rh = (H - 16) / rows.length, t0 = f[0][0], t1 = f[n - 1][0], X = t => L + (t - t0) / Math.max(1, t1 - t0) * (W - L - R);
  g.font = `11px ${css("--f-ui")}`;
  // nền: pin nguy hiểm / tự hạ / failsafe
  const kind = x => x[12] & (4 | 512) ? "--crit" : x[12] & 128 ? "--warn" : null;
  for (let i = 0, s0 = 0; i <= n; i++) {                   // gộp thành từng đoạn liền
    if (i < n && kind(f[i]) === kind(f[s0])) continue;
    const c = kind(f[s0]);
    if (c) { g.fillStyle = css(c); g.globalAlpha = 0.09; g.fillRect(X(f[s0][0]), 0, X(f[i - 1][0]) - X(f[s0][0]) + 1, H - 16); g.globalAlpha = 1; }
    s0 = i;
  }
  rows.forEach(([name, ser, mn0, mx0], k) => {
    const y0 = k * rh + 4, h = rh - 10;
    let mn = mn0, mx = mx0;
    if (mn === null) { mn = Infinity; mx = -Infinity; for (const [fn] of ser) for (const x of f) { const v = fn(x); if (v < mn) mn = v; if (v > mx) mx = v; } if (mx - mn < 1) { mx += 0.5; mn -= 0.5; } }
    const Y = v => y0 + h - (Math.max(mn, Math.min(mx, v)) - mn) / (mx - mn) * h;
    g.strokeStyle = css("--line"); g.lineWidth = 1; g.strokeRect(L, y0, W - L - R, h);
    g.fillStyle = css("--mute"); g.textAlign = "right"; g.fillText(mx.toFixed(mx < 10 ? 1 : 0), L - 4, y0 + 9); g.fillText(mn.toFixed(mn < 10 && mn > -10 ? 1 : 0), L - 4, y0 + h);
    g.textAlign = "left"; g.fillText(name, L + 4, y0 + 11);
    for (const [fn, cv] of ser) {
      g.strokeStyle = css(cv); g.lineWidth = 1.4; g.beginPath();
      f.forEach((x, i) => { const px = X(x[0]), py = Y(fn(x)); i ? g.lineTo(px, py) : g.moveTo(px, py); }); g.stroke();
    }
  });
  g.fillStyle = css("--mute"); g.textAlign = "center";
  for (let s = Math.ceil(t0 / 50) * 50; s <= t1; s += 50) g.fillText((s / 10).toFixed(0) + " s", X(s), H - 3);
}
function frCsv() {
  const r = FR.cur; if (!r) return;
  const rows = ["t_s,cell_V,m1,m2,m3,m4,roll_deg,pitch_deg,alt_m,vz_ms,thr_pct,mode,flags"];
  for (const x of r.f) rows.push([(x[0] / 10).toFixed(1), (x[1] / 1000).toFixed(3), ...x.slice(2, 6).map(v => (v / 2.55).toFixed(0)), (x[6] / 10).toFixed(1), (x[7] / 10).toFixed(1),
    (x[8] / 10).toFixed(1), (x[9] / 100).toFixed(2), (x[10] / 2.55).toFixed(0), FR_MODES[x[11]] || x[11], FR_FLAGS.filter(([b]) => x[12] & b).map(([, n]) => n).join("|")].join(","));
  rows.push("", "# thông báo"); for (const [t, s, m] of r.m) rows.push(`${(t / 10).toFixed(1)},${s},"${m.replace(/"/g, "'")}"`);
  rows.push("", `# kết thúc: ${r.inFlight ? "khởi động lại khi đang ARM — " + r.reset : "DISARM: " + r.why}`);
  const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([rows.join("\n")], { type: "text/csv" }));
  a.download = `esp32fc_chuyen_${r.seq}.csv`; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}
$("#frRefresh").onclick = frLoad;
$("#frList").onclick = e => { const b = e.target.closest("[data-fr]"); if (b) frOpen(+b.dataset.fr); };
$("#frCsv").onclick = frCsv;
new ResizeObserver(() => frDraw()).observe($("#frCvW"));
