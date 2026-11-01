// Lịch sử telemetry + vẽ canvas (HUD, đồ thị, laser/flow)
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
/* ------------ telemetry history for graphs ------------ */
const SERIES = {
  "Tư thế": { k: t => [t.att[0], t.att[1]], n: ["Roll°", "Pitch°"] },
  "Gyro": { k: t => t.gy, n: ["Roll dps", "Pitch dps", "Yaw dps"] },
  "Rate SP": { k: t => [t.sp[0], t.gy[0], t.sp[1], t.gy[1]], n: ["SP roll", "Đo roll", "SP pitch", "Đo pitch"] },
  "Accel": { k: t => t.ac, n: ["X g", "Y g", "Z g"] },
  "Rung": { k: t => t.vib || [0, 0, 0], n: ["X m/s²", "Y m/s²", "Z m/s²"] },
  "Vị trí ngang": { k: t => t.nav ? [t.nav[1] - t.nav[5], t.nav[2] - t.nav[6]] : [0, 0], n: ["Lệch bắc m", "Lệch đông m"] },
  "Vận tốc ngang": { k: t => t.nav ? [t.nav[3], t.nav[4]] : [0, 0], n: ["Bắc m/s", "Đông m/s"] },
  "Động cơ": { k: t => t.mot.map(v => v * 100), n: ["M1 %", "M2 %", "M3 %", "M4 %"] },
  "Độ cao": { k: t => [t.ae ?? t.alt, t.at, t.alt, (t.alt ?? 0) + (t.bc ?? 0)], n: ["Ước lượng m", "Mục tiêu m", "Baro thô m", "Baro đã bù GPS m"] },
  "Gia tốc đứng": { k: t => t.az ? [t.az[2], t.az[1], t.vz] : [0, 0, 0], n: ["Đặt m/s²", "Đo m/s²", "Vận tốc đứng m/s"] },
  "Laser": { k: t => t.rfq ? [t.rfq[1] ? t.rfq[0] : NaN, t.rfq[2] ? t.rfq[3] : NaN, t.ae] : t.rf ? [t.rf[9] ? t.rf[8] : NaN, t.rf[12] ? t.rf[13] : NaN, t.ae] : [0, 0, 0], n: ["Laser đo m", "Cách đất m", "Baro m"] },
  "Flow": { k: t => t.flq ? t.flq : t.fl ? [t.fl[7], t.fl[8]] : [0, 0], n: ["Tiến m/s", "Phải m/s"] },
  "RC": { k: t => t.rc.slice(0, 4), n: ["CH1", "CH2", "CH3", "CH4"] },
  "PID out": { k: t => t.pid, n: ["Roll", "Pitch", "Yaw"] },
  "Feedforward": { k: t => t.ff || [0, 0, 0], n: ["FF roll", "FF pitch", "FF yaw"] },
  "D hiệu dụng": { k: t => t.dg || [0, 0, 0], n: ["D roll", "D pitch", "D yaw"] },
};
let gCur = "Gyro";
$("#gSel").innerHTML = Object.keys(SERIES).map(k => `<button class="chip${k === gCur ? " act" : ""}" data-g="${k}">${k}</button>`).join("");
$("#gSel").onclick = e => { const b = e.target.closest("[data-g]"); if (!b) return; gCur = b.dataset.g; $$("#gSel .chip").forEach(x => x.classList.toggle("act", x === b)); };
$("#gPause").onclick = () => { S.paused = !S.paused; $("#gPause").textContent = S.paused ? "Tiếp tục" : "Tạm dừng"; };
function pushHist(t) { if (S.paused) return; S.hist.push({ ts: performance.now(), t }); const lim = performance.now() - 31000; while (S.hist.length && S.hist[0].ts < lim) S.hist.shift(); }
function collectMag(t) { S.magPts.push(t.mg.slice()); if (S.magPts.length > 3000) S.magPts.shift(); }

/* ------------ drawing ------------ */
function drawHud() {
  const c = $("#hud"); const [g, W, H] = sizeCanvas(c); const T = S.T;
  const roll = T ? T.att[0] : 0, pitch = T ? T.att[1] : 0, hdg = T ? T.att[2] : 0;
  const cx = W / 2, cy = H / 2, ppd = H / 50, k = Math.max(0.6, Math.min(1.25, W / 760)), F = css("--f-ui");
  g.save(); g.translate(cx, cy); g.rotate(-roll * Math.PI / 180); g.translate(0, pitch * ppd);
  const big = Math.hypot(W, H) * 2;
  g.fillStyle = css("--sky"); g.fillRect(-big, -big, big * 2, big);
  g.fillStyle = css("--ground"); g.fillRect(-big, 0, big * 2, big);
  g.strokeStyle = "#fff"; g.lineWidth = 2; g.beginPath(); g.moveTo(-big, 0); g.lineTo(big, 0); g.stroke();
  g.fillStyle = "#fff"; g.font = `600 ${Math.max(10, H / 34)}px ${F}`; g.textAlign = "left"; g.textBaseline = "middle"; g.lineWidth = 1.5;
  for (let a = -90; a <= 90; a += 5) {
    if (!a) continue; const y = -a * ppd; const w = a % 10 ? W * 0.05 : W * 0.11;
    if (Math.abs(a - pitch) > 28) continue;
    g.beginPath(); g.moveTo(-w, y); g.lineTo(w, y); g.stroke();
    if (a % 10 === 0) { g.fillText(a, w + 6, y); g.textAlign = "right"; g.fillText(a, -w - 6, y); g.textAlign = "left"; }
  }
  g.restore();
  // roll arc
  g.save(); g.translate(cx, cy); g.strokeStyle = "#fff"; g.fillStyle = "#fff"; g.lineWidth = 2;
  const R = H * 0.3; g.beginPath(); g.arc(0, 0, R, -Math.PI / 2 - Math.PI / 3, -Math.PI / 2 + Math.PI / 3); g.stroke();
  [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60].forEach(a => { const r = (a - 90) * Math.PI / 180, l = (a % 30 ? 8 : 14) * k;
    g.beginPath(); g.moveTo(Math.cos(r) * R, Math.sin(r) * R); g.lineTo(Math.cos(r) * (R + l), Math.sin(r) * (R + l)); g.stroke(); });
  g.rotate(-roll * Math.PI / 180); g.beginPath(); g.moveTo(0, -R + 2); g.lineTo(-8 * k, -R + 16 * k); g.lineTo(8 * k, -R + 16 * k); g.closePath(); g.fill();
  g.restore();
  // aircraft symbol
  g.strokeStyle = css("--ac"); g.lineWidth = 4 * k; g.lineCap = "round";
  g.beginPath(); g.moveTo(cx - W * 0.2, cy); g.lineTo(cx - W * 0.07, cy); g.lineTo(cx - W * 0.04, cy + 12); g.moveTo(cx + W * 0.2, cy); g.lineTo(cx + W * 0.07, cy); g.lineTo(cx + W * 0.04, cy + 12); g.stroke();
  g.fillStyle = css("--ac"); g.beginPath(); g.arc(cx, cy, 4 * k, 0, 7); g.fill();
  // heading tape
  const tw = W * 0.6, tx = cx - tw / 2, th = 30 * k, ty = 8 * k;
  g.fillStyle = "rgba(0,0,0,.45)"; g.fillRect(tx, ty, tw, th);
  g.save(); g.beginPath(); g.rect(tx, ty, tw, th); g.clip(); g.fillStyle = "#fff"; g.strokeStyle = "#fff"; g.lineWidth = 1; g.textAlign = "center"; g.font = `600 ${12 * k}px ${F}`;
  const ppdh = tw / 90;
  for (let a = Math.floor((hdg - 50) / 5) * 5; a <= hdg + 50; a += 5) {
    const x = cx + (a - hdg) * ppdh, aa = ((a % 360) + 360) % 360;
    g.beginPath(); g.moveTo(x, ty + th); g.lineTo(x, ty + th - (aa % 15 ? 5 : 10) * k); g.stroke();
    if (aa % 15 === 0) g.fillText({ 0: "N", 90: "E", 180: "S", 270: "W" }[aa] ?? aa, x, ty + 11 * k);
  }
  g.restore();
  g.fillStyle = css("--ac"); g.beginPath(); g.moveTo(cx, ty + th + 1); g.lineTo(cx - 6 * k, ty + th + 9 * k); g.lineTo(cx + 6 * k, ty + th + 9 * k); g.fill();
  g.font = `700 ${14 * k}px ${F}`; g.textAlign = "center"; g.fillStyle = "#fff"; g.fillText(fx(hdg, 0).padStart(3, "0") + "°", cx, ty + th + 22 * k);
  // side tapes: speed (left) alt (right)
  const box = (x, label, val, unit) => {
    const bw = 86 * k, bh = 48 * k;
    g.fillStyle = "rgba(0,0,0,.5)"; g.fillRect(x, cy - bh / 2, bw, bh);
    g.fillStyle = "#cfd8de"; g.font = `500 ${11 * k}px ${F}`; g.textAlign = "left"; g.fillText(label, x + 8 * k, cy - 11 * k);
    g.fillStyle = "#fff"; g.font = `700 ${19 * k}px ${F}`; g.fillText(val, x + 8 * k, cy + 9 * k);
    g.fillStyle = "#cfd8de"; g.font = `${11 * k}px ${F}`; g.textAlign = "right"; g.fillText(unit, x + bw - 6 * k, cy + 9 * k); g.textAlign = "left";
  };
  box(10 * k, "Tốc độ", T ? fx(T.gps[5], 1) : "—", "m/s");
  box(W - 96 * k, "Độ cao", T ? fx(T.alt, 1) : "—", "m");
  // bottom strip
  const sb = 28 * k, by = H - 10 * k;
  g.fillStyle = "rgba(0,0,0,.5)"; g.fillRect(0, H - sb, W, sb);
  g.font = `600 ${13 * k}px ${F}`; g.textAlign = "left";
  const armed = T && T.arm, fs = T && T.fs;
  g.fillStyle = armed ? "#ff6b6b" : "#9fe0b8"; g.fillText(armed ? "ARMED" : "DISARMED", 10 * k, by);
  const autoOn = T && ((T.am & (16 | 128)) || (T.x && T.x[11]) || (T.auto && T.auto[0])); g.fillStyle = autoOn ? "#e59af0" : "#fff"; g.fillText(T ? modeText(T) : "—", 100 * k, by);
  if (fs && armed) { g.fillStyle = "#ff6b6b"; g.textAlign = "center"; g.font = `700 ${18 * k}px ${F}`; g.fillText("FAILSAFE", cx, cy - 40 * k); g.font = `600 ${13 * k}px ${F}`; g.textAlign = "left"; }
  g.textAlign = "right"; g.fillStyle = T && T.bat[4] ? "#ff6b6b" : T && T.bat[3] ? "#f2c14b" : "#fff";
  g.fillText(T ? `${fx(T.bat[0], 2)} V  ${T.bat[1] ? fx(T.bat[0] / T.bat[1], 2) + " V/cell" : "USB"}` : "", W - 10 * k, by);
  if (!T) { g.fillStyle = "rgba(0,0,0,.55)"; g.fillRect(0, 0, W, H); g.fillStyle = "#fff"; g.textAlign = "center"; g.font = `600 16px ${F}`; g.fillText("Chưa có dữ liệu — bấm Kết nối hoặc Chạy mô phỏng (trang Hệ thống)", cx, cy); }
  else if (performance.now() - S.lastTl > 1500) { g.fillStyle = "rgba(160,0,0,.35)"; g.fillRect(0, 0, W, H); g.fillStyle = "#fff"; g.textAlign = "center"; g.font = `700 20px ${F}`; g.fillText("MẤT TELEMETRY", cx, cy - 40); }
}

let home = null; const track = [];
function drawPos() {
  const c = $("#posCv"); const [g, W, H] = sizeCanvas(c); const T = S.T;
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const fix = T && T.gps[0];
  if (fix) {
    const lat = T.gps[2], lon = T.gps[3];
    if (!home) home = [lat, lon];
    const n = (lat - home[0]) * 111320, e = (lon - home[1]) * 111320 * Math.cos(home[0] * Math.PI / 180);
    const last = track[track.length - 1]; if (!last || Math.hypot(last[0] - n, last[1] - e) > 0.3) { track.push([n, e]); if (track.length > 1500) track.shift(); }
    $("#posTxt").textContent = `${lat.toFixed(7)}, ${lon.toFixed(7)} · ${T.gps[1]} vệ tinh · HDOP ${fx(T.gps[7], 2)} · cách điểm xuất phát ${fx(Math.hypot(n, e), 1)} m`;
    $("#gmap").href = `https://www.google.com/maps?q=${lat},${lon}`;
  } else if (T) $("#posTxt").textContent = `Chưa fix — ${T.gps[1]} vệ tinh, ${T.gps[8]} baud`;
  let ext = 10; track.forEach(p => ext = Math.max(ext, Math.abs(p[0]) * 1.2, Math.abs(p[1]) * 1.2));
  ext = [10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find(v => v >= ext) || ext;
  const cx = W / 2, cy = H / 2, sc = Math.min(W, H) / 2 / ext;
  g.strokeStyle = css("--line"); g.lineWidth = 1; g.fillStyle = css("--mute"); g.font = `11px ${css("--f-ui")}`; g.textAlign = "left";
  [0.5, 1].forEach(f => { g.beginPath(); g.arc(cx, cy, ext * f * sc, 0, 7); g.stroke(); g.fillText(ext * f + " m", cx + ext * f * sc * 0.72 + 4, cy - ext * f * sc * 0.72); });
  g.beginPath(); g.moveTo(cx, 0); g.lineTo(cx, H); g.moveTo(0, cy); g.lineTo(W, cy); g.stroke();
  g.fillText("N", cx + 4, 12);
  if (track.length > 1) { g.strokeStyle = css("--info"); g.lineWidth = 2; g.beginPath(); track.forEach((p, i) => { const x = cx + p[1] * sc, y = cy - p[0] * sc; i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); }
  g.fillStyle = css("--ok"); g.beginPath(); g.arc(cx, cy, 5, 0, 7); g.fill();
  if (track.length) {
    const p = track[track.length - 1], x = cx + p[1] * sc, y = cy - p[0] * sc, h = (T ? T.att[2] : 0) * Math.PI / 180;
    g.save(); g.translate(x, y); g.rotate(h); g.fillStyle = css("--accent"); g.beginPath(); g.moveTo(0, -11); g.lineTo(7, 8); g.lineTo(0, 4); g.lineTo(-7, 8); g.closePath(); g.fill(); g.restore();
    if (T && T.rth && T.rth[0] >= 1 && T.rth[0] <= 4 && T.nav) {   // RTH: đường về home
      const b = T.nav[9] * Math.PI / 180, d = T.nav[8];
      g.strokeStyle = css("--crit"); g.setLineDash([6, 4]); g.lineWidth = 2; g.beginPath(); g.moveTo(x, y); g.lineTo(x - Math.sin(b) * d * sc, y + Math.cos(b) * d * sc); g.stroke(); g.setLineDash([]);
    }
    if (T && T.nav && (T.nav[0] & 32)) {          // mục tiêu PosHold (tính tương đối so với máy)
      const tx = x + (T.nav[6] - T.nav[2]) * sc, ty = y - (T.nav[5] - T.nav[1]) * sc;
      g.strokeStyle = css("--ok"); g.lineWidth = 2; g.beginPath(); g.arc(tx, ty, 7, 0, 7); g.moveTo(tx - 11, ty); g.lineTo(tx + 11, ty); g.moveTo(tx, ty - 11); g.lineTo(tx, ty + 11); g.stroke();
    }
  }
}

function rotPts(pts, r, p, y) {
  const [cr, sr, cp, spp, cyw, sy] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(y), Math.sin(y)];
  return pts.map(([x, yy, z]) => { // body FRD -> world NED, R = Rz*Ry*Rx
    const x1 = x, y1 = yy * cr - z * sr, z1 = yy * sr + z * cr;
    const x2 = x1 * cp + z1 * spp, y2 = y1, z2 = -x1 * spp + z1 * cp;
    return [x2 * cyw - y2 * sy, x2 * sy + y2 * cyw, z2];
  });
}
function drawQuad3d() {
  const c = $("#quad3d"); const [g, W, H] = sizeCanvas(c); const T = S.T;
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const r = T ? T.att[0] * Math.PI / 180 : 0, p = T ? T.att[1] * Math.PI / 180 : 0;
  const mot = [[0.7, -0.7, 0], [0.7, 0.7, 0], [-0.7, 0.7, 0], [-0.7, -0.7, 0]];
  const pts = rotPts([...mot, [1.05, 0, 0], [0, 0, 0], [0, 0, -0.5]], r, p, 0);
  const el = 0.6, s = Math.min(W, H) * 0.32, cx = W / 2, cy = H / 2;
  const P = q => [cx + q[1] * s, cy + (q[2] * Math.cos(el) - q[0] * Math.sin(el)) * s];
  // ground grid
  g.strokeStyle = css("--line"); g.lineWidth = 1;
  for (let i = -2; i <= 2; i++) { let a = P([i * 0.5, -1.2, 0.6]), b = P([i * 0.5, 1.2, 0.6]); g.beginPath(); g.moveTo(...a); g.lineTo(...b); g.stroke(); a = P([-1.2, i * 0.5, 0.6]); b = P([1.2, i * 0.5, 0.6]); g.beginPath(); g.moveTo(...a); g.lineTo(...b); g.stroke(); }
  const ctr = P(pts[5]);
  g.strokeStyle = css("--fg"); g.lineWidth = 5; g.lineCap = "round";
  g.beginPath(); g.moveTo(...P(pts[0])); g.lineTo(...P(pts[2])); g.moveTo(...P(pts[1])); g.lineTo(...P(pts[3])); g.stroke();
  g.strokeStyle = css("--accent"); g.lineWidth = 3; g.beginPath(); g.moveTo(...ctr); g.lineTo(...P(pts[4])); g.stroke();
  g.strokeStyle = css("--info"); g.lineWidth = 2; g.beginPath(); g.moveTo(...ctr); g.lineTo(...P(pts[6])); g.stroke();
  const dir = ["CCW", "CW", "CCW", "CW"];
  pts.slice(0, 4).forEach((q, i) => { const [x, y] = P(q); g.fillStyle = i < 2 ? css("--accent") : css("--mute"); g.beginPath(); g.ellipse(x, y, s * 0.28, s * 0.28 * Math.cos(el) * 0.6 + 2, 0, 0, 7); g.globalAlpha = 0.25; g.fill(); g.globalAlpha = 1;
    g.fillStyle = css("--fg"); g.font = `600 12px ${css("--f-ui")}`; g.textAlign = "center"; g.fillText(`M${i + 1} ${dir[i]}`, x, y + 4); });
  g.fillStyle = css("--mute"); g.font = `12px ${css("--f-ui")}`; g.textAlign = "left";
  g.fillText(`Roll ${fx(T ? T.att[0] : 0, 1)}°  Pitch ${fx(T ? T.att[1] : 0, 1)}°  (mũi = vạch cam)`, 8, H - 8);
}

function drawQuadTop() {
  const c = $("#quadTop"); const [g, W, H] = sizeCanvas(c); const T = S.T;
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const cx = W / 2, cy = H / 2, d = Math.min(W, H) * 0.3, pr = Math.min(W, H) * 0.15;
  const pos = [[-1, -1], [1, -1], [1, 1], [-1, 1]], ccw = [true, false, true, false];
  g.strokeStyle = css("--fg"); g.lineWidth = 6; g.lineCap = "round";
  g.beginPath(); g.moveTo(cx - d, cy - d); g.lineTo(cx + d, cy + d); g.moveTo(cx + d, cy - d); g.lineTo(cx - d, cy + d); g.stroke();
  g.fillStyle = css("--accent"); g.beginPath(); g.moveTo(cx, cy - d * 0.55); g.lineTo(cx - 10, cy - d * 0.25); g.lineTo(cx + 10, cy - d * 0.25); g.fill();
  g.fillStyle = css("--panel"); g.strokeStyle = css("--line"); g.lineWidth = 2; g.fillRect(cx - 16, cy - 20, 32, 40); g.strokeRect(cx - 16, cy - 20, 32, 40);
  pos.forEach(([sx, sy], i) => {
    const x = cx + sx * d, y = cy + sy * d, v = T ? T.mot[i] : 0;
    g.fillStyle = css("--panel"); g.strokeStyle = css("--line"); g.lineWidth = 2; g.beginPath(); g.arc(x, y, pr, 0, 7); g.fill(); g.stroke();
    if (v > 0.001) { g.fillStyle = css("--accent"); g.globalAlpha = 0.25 + v; g.beginPath(); g.moveTo(x, y); g.arc(x, y, pr, -Math.PI / 2, -Math.PI / 2 + v * 2 * Math.PI); g.fill(); g.globalAlpha = 1; }
    // rotation arrow
    g.strokeStyle = ccw[i] ? css("--s3") : css("--s1"); g.lineWidth = 2.5; g.beginPath();
    const a0 = -2.4, a1 = 0.9; g.arc(x, y, pr * 0.78, a0, a1, ccw[i]); g.stroke();
    const ae = ccw[i] ? a1 : a1, ax = x + Math.cos(ae) * pr * 0.78, ay = y + Math.sin(ae) * pr * 0.78, tdir = ccw[i] ? -1 : 1;
    const tx = -Math.sin(ae) * tdir, ty = Math.cos(ae) * tdir;
    g.fillStyle = g.strokeStyle; g.beginPath(); g.moveTo(ax + tx * 8, ay + ty * 8); g.lineTo(ax - ty * 5, ay + tx * 5); g.lineTo(ax + ty * 5, ay - tx * 5); g.fill();
    g.fillStyle = css("--fg"); g.font = `700 15px ${css("--f-ui")}`; g.textAlign = "center"; g.fillText("M" + (i + 1), x, y - 2);
    g.font = `11px ${css("--f-ui")}`; g.fillStyle = css("--mute"); g.fillText((ccw[i] ? "CCW" : "CW") + " · G" + [4, 5, 6, 7][i], x, y + 13);
  });
}

function drawMagPlane(id, a, b) {
  const c = $(id); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const pts = S.magPts.length ? S.magPts : (S.T ? [S.T.mg] : []);
  let m = 0.3; pts.forEach(p => m = Math.max(m, Math.abs(p[a]) * 1.15, Math.abs(p[b]) * 1.15));
  const s = W / 2 / m;
  g.strokeStyle = css("--line"); g.beginPath(); g.moveTo(W / 2, 0); g.lineTo(W / 2, H); g.moveTo(0, H / 2); g.lineTo(W, H / 2); g.stroke();
  g.fillStyle = css("--info");
  pts.forEach(p => g.fillRect(W / 2 + p[a] * s - 1, H / 2 - p[b] * s - 1, 2, 2));
  if (S.T) { g.fillStyle = css("--accent"); g.beginPath(); g.arc(W / 2 + S.T.mg[a] * s, H / 2 - S.T.mg[b] * s, 4, 0, 7); g.fill(); }
}

function drawRates() {
  const c = $("#rateCv"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const rp = pval("RC_RATE_RP") ?? 500, ry = pval("RC_RATE_Y") ?? 350, erp = pval("RC_EXPO_RP") ?? 0.3, ey = pval("RC_EXPO_Y") ?? 0.2;
  const mx = Math.max(rp, ry, 100) * 1.1, L = 46, B = 22, w = W - L - 10, h = H - B - 10;
  g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.font = `11px ${css("--f-ui")}`; g.textAlign = "right"; g.lineWidth = 1;
  const step = mx > 800 ? 200 : 100;
  for (let v = 0; v <= mx; v += step) { const y = 10 + h - v / mx * h; g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(v, L - 6, y + 4); }
  g.textAlign = "center"; [0, 0.25, 0.5, 0.75, 1].forEach(s => g.fillText(s * 100 + "%", L + s * w, H - 6));
  const curve = (rate, e, col) => { g.strokeStyle = col; g.lineWidth = 2.5; g.beginPath(); for (let i = 0; i <= 60; i++) { const s = i / 60, v = (s * (1 - e) + e * s * s * s) * rate; const x = L + s * w, y = 10 + h - v / mx * h; i ? g.lineTo(x, y) : g.moveTo(x, y); } g.stroke(); };
  curve(rp, erp, css("--s3")); curve(ry, ey, css("--s4"));
  if (S.T) { const s = Math.min(1, Math.abs((S.T.rc[0] - 1500) / 500)); const v = (s * (1 - erp) + erp * s ** 3) * rp; g.fillStyle = css("--s3"); g.beginPath(); g.arc(L + s * w, 10 + h - v / mx * h, 4, 0, 7); g.fill(); }
  g.fillStyle = css("--mute"); g.textAlign = "left"; g.fillText("deg/s", L + 4, 20);
}

// |H(f)| của chuỗi lọc, tính giải tích (gần đúng liên tục)
function lpMag(type, fc, f) {
  if (!(fc > 0)) return 1;
  if (type === 0) return 1 / Math.hypot(1, f / fc);
  if (type === 2) return 1 / Math.sqrt(1 + (f / fc) ** 4);
  const c = fc * 1.553773974, m = 1 / Math.hypot(1, f / c); return m * m;
}
function lpPhase(type, fc, f) {
  if (!(fc > 0)) return 0;
  if (type === 0) return Math.atan(f / fc);
  if (type === 2) { const r = f / fc; return Math.atan2(Math.SQRT2 * r, 1 - r * r); }
  return 2 * Math.atan(f / (fc * 1.553773974));
}
function notchMag(f0, cut, f) {
  if (!(f0 > 0) || !(cut > 0) || cut >= f0) return 1;
  const q = f0 * cut / (f0 * f0 - cut * cut), r = f / f0, n = Math.abs(1 - r * r);
  return n / Math.hypot(1 - r * r, r / q);
}
function notchQMag(f0, q, f) {
  if (!(f0 > 0) || !(q > 0)) return 1;
  const r = f / f0, n = Math.abs(1 - r * r); return n / Math.hypot(1 - r * r, r / q);
}
function notchQPhase(f0, q, f) {   // trễ pha (rad) của notch dưới tần số tâm
  if (!(f0 > 0) || !(q > 0)) return 0;
  const r = f / f0; return Math.atan2(r / q, 1 - r * r);
}
function dynFreqs() {
  const cnt = Math.round(pval("DYN_NOTCH_CNT") ?? 0);
  const T = S.T; if (!cnt) return [];
  const f = T && T.dn ? T.dn[0] : null, lo = pval("DYN_NOTCH_MIN") ?? 100, hi = pval("DYN_NOTCH_MAX") ?? 600;
  return Array.from({ length: cnt }, (_, i) => f && f[i] > 0 ? f[i] : lo + (i + 1) * (hi - lo) / 4);
}
function drawFilt() {
  const c = $("#filtCv"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const P = n => pval(n) ?? 0;
  // lọc động theo ga: vẽ theo tần số cắt FC đang dùng (telemetry), không có thì theo tham số
  const T = S.T, live = !!(S.conn && T && T.flt && T.flt[0] > 0);
  const gt = Math.round(P("GYRO_LPF_TYPE")), gf = live ? T.flt[0] : P("GYRO_LPF_HZ"), nh = P("GYRO_NOTCH_HZ"), nc = P("GYRO_NOTCH_CUT");
  const dt = Math.round(P("DTERM_LPF_TYPE")), df = live && T.flt[1] > 0 ? T.flt[1] : P("DTERM_LPF_HZ"), d2 = P("DTERM_LPF2_HZ");
  const fs = P("IMU_ODR") > 0.5 ? 3200 : 1600, fmax = Math.min(800, fs / 2);
  const dq = P("DYN_NOTCH_Q"), dyn = dynFreqs();
  const gyroH = f => lpMag(gt, gf, f) * notchMag(nh, nc, f) * dyn.reduce((a, f0) => a * notchQMag(f0, dq, f), 1);
  const dH = f => gyroH(f) * lpMag(dt, df, f) * lpMag(0, d2, f);
  const L = 40, B = 20, w = W - L - 8, h = H - B - 8, dbMin = -40;
  const X = f => L + f / fmax * w, Y = db => 8 + (Math.max(dbMin, db) / dbMin) * h;
  g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.font = `11px ${css("--f-ui")}`; g.lineWidth = 1;
  g.textAlign = "right"; [0, -10, -20, -30, -40].forEach(db => { const y = Y(db); g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(db + " dB", L - 4, y + 4); });
  g.textAlign = "center"; for (let f = 0; f <= fmax; f += fmax > 500 ? 200 : 100) g.fillText(f + " Hz", Math.min(X(f), W - 22), H - 4);
  // vùng tần số rung cánh điển hình
  g.fillStyle = css("--line"); g.globalAlpha = 0.5; g.fillRect(X(150), 8, X(Math.min(400, fmax)) - X(150), h); g.globalAlpha = 1;
  g.fillStyle = css("--mute"); g.textAlign = "left"; g.fillText("rung cánh/motor thường gặp", X(155), 20);
  const curve = (fn, col) => { g.strokeStyle = col; g.lineWidth = 2; g.beginPath(); for (let i = 0; i <= 200; i++) { const f = i / 200 * fmax, db = 20 * Math.log10(Math.max(1e-4, fn(f))); i ? g.lineTo(X(f), Y(db)) : g.moveTo(X(f), Y(db)); } g.stroke(); };
  curve(gyroH, css("--s3")); curve(dH, css("--s1"));
  dyn.forEach(f0 => { g.strokeStyle = css("--s1"); g.globalAlpha = 0.35; g.setLineDash([3, 3]); g.beginPath(); g.moveTo(X(f0), 8); g.lineTo(X(f0), 8 + h); g.stroke(); g.setLineDash([]); g.globalAlpha = 1; });
  const f0 = 100, ph = lpPhase(gt, gf, f0) + dyn.reduce((a, fn) => a + notchQPhase(fn, dq, f0), 0), phD = ph + lpPhase(dt, df, f0) + lpPhase(0, d2, f0);
  $("#filtDelay").textContent = `Trễ ở 100 Hz: gyro ${(ph / (2 * Math.PI * f0) * 1000).toFixed(2)} ms · D-term ${(phD / (2 * Math.PI * f0) * 1000).toFixed(2)} ms` +
    (live ? ` · đang dùng: gyro ${gf} Hz, D ${df} Hz · làm mượt RC ${T.flt[3]} Hz${T.flt[2] > 0 ? ` (${Math.round(T.flt[2])} gói/s)` : ""}` : "");
}

// ---- Laser & flow ----
const RF_PROTO = ["—", "MicoLink", "MSP v2", "MAVLink"];
const FLOW_UNIT = ["—", "MicoLink (rad/s)", "MSP (thô)", "MAVLink rad/s", "MAVLink pixel"];
function drawRf() {
  const c = $("#rfCv"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const now = S.hist.length ? S.hist[S.hist.length - 1].ts : 0, win = 10000;
  const data = S.hist.filter(h => h.ts >= now - win && h.t.rf);
  let mn = Infinity, mx = -Infinity;
  data.forEach(h => { const r = h.t.rf; [r[9] ? r[8] : null, r[12] ? r[13] : null, h.t.ae].forEach(v => { if (v != null && isFinite(v)) { mn = Math.min(mn, v); mx = Math.max(mx, v); } }); });
  if (!isFinite(mn)) { mn = 0; mx = 1; } if (mx - mn < 0.2) { const m = (mx + mn) / 2; mn = m - 0.1; mx = m + 0.1; }
  const pad = (mx - mn) * 0.1; mn -= pad; mx += pad;
  const L = 44, w = W - L - 6, h = H - 14, X = ts => L + (1 - (now - ts) / win) * w, Y = v => 4 + h - (v - mn) / (mx - mn) * h;
  g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.font = `10px ${css("--f-ui")}`; g.textAlign = "right"; g.lineWidth = 1;
  for (let k = 0; k <= 3; k++) { const v = mn + (mx - mn) * k / 3, y = Y(v); g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(v.toFixed(2), L - 4, y + 3); }
  const line = (fn, cv, lw) => { g.strokeStyle = css(cv); g.lineWidth = lw; g.beginPath(); let st = false; data.forEach(d => { const v = fn(d.t); if (v == null) { st = false; return; } const x = X(d.ts), y = Y(v); st ? g.lineTo(x, y) : g.moveTo(x, y); st = true; }); g.stroke(); };
  const q = t => t.rfq || (t.rf ? [t.rf[8], t.rf[9], t.rf[12], t.rf[13]] : [0, 0, 0, 0]);
  line(t => q(t)[1] ? q(t)[0] : null, "--mute", 1); line(t => t.ae, "--s4", 1.5); line(t => q(t)[2] ? q(t)[3] : null, "--s3", 2);
}
function drawFlowVec() {
  const c = $("#flCv"); const [g, W, H] = sizeCanvas(c); const T = S.T;
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const cx = W / 2, cy = H / 2, R = Math.min(W, H) * 0.42;
  g.strokeStyle = css("--line"); g.lineWidth = 1; [0.5, 1].forEach(f => { g.beginPath(); g.arc(cx, cy, R * f, 0, 7); g.stroke(); });
  g.beginPath(); g.moveTo(cx - R, cy); g.lineTo(cx + R, cy); g.moveTo(cx, cy - R); g.lineTo(cx, cy + R); g.stroke();
  g.fillStyle = css("--mute"); g.font = `10px ${css("--f-ui")}`; g.textAlign = "center"; g.fillText("mũi", cx, cy - R - 2 > 8 ? cy - R - 2 : 10);
  g.fillText("1 m/s", cx + R * 0.5, cy - 3);
  if (!T || !T.fl) return;
  const vx = T.fl[7], vy = T.fl[8], sc = R / 2;            // vòng ngoài = 2 m/s
  const ex = cx + Math.max(-2.2, Math.min(2.2, vy)) * sc, ey = cy - Math.max(-2.2, Math.min(2.2, vx)) * sc;
  g.strokeStyle = T.fl[6] ? css("--ok") : css("--mute"); g.fillStyle = g.strokeStyle; g.lineWidth = 3;
  g.beginPath(); g.moveTo(cx, cy); g.lineTo(ex, ey); g.stroke(); g.beginPath(); g.arc(ex, ey, 5, 0, 7); g.fill();
}

let fftAxis = 0;
$("#fftAx").innerHTML = ["Roll", "Pitch", "Yaw"].map((n, i) => `<button class="chip${i ? "" : " act"}" data-fa="${i}">${n}</button>`).join("");
$("#fftAx").onclick = e => { const b = e.target.closest("[data-fa]"); if (!b) return; fftAxis = +b.dataset.fa; $$("#fftAx .chip").forEach(x => x.classList.toggle("act", x === b)); };
function drawFft() {
  const c = $("#fftCv"); const [g, W, H] = sizeCanvas(c);
  g.fillStyle = css("--panel2"); g.fillRect(0, 0, W, H);
  const F = S.fft, fresh = F && performance.now() - S.fftT < 1500;
  const fs = F ? F.fs : 1600, fmax = fs / 2, L = 40, B = 20, w = W - L - 8, h = H - B - 8;
  const X = f => L + f / fmax * w;
  let mx = 40, mn = -20;
  if (F) { const a = F.ax[fftAxis]; mx = Math.max(...a.slice(2)) + 5; mn = mx - 60; }
  const Y = db => 8 + (1 - (Math.max(mn, Math.min(mx, db)) - mn) / (mx - mn)) * h;
  g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.font = `11px ${css("--f-ui")}`; g.lineWidth = 1; g.textAlign = "right";
  for (let d = Math.ceil(mn / 20) * 20; d <= mx; d += 20) { const y = Y(d); g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(d + " dB", L - 4, y + 4); }
  g.textAlign = "center"; for (let f = 0; f <= fmax; f += 200) g.fillText(f + " Hz", Math.min(X(f), W - 22), H - 4);
  const lo = pval("DYN_NOTCH_MIN") ?? 100, hi = Math.min(pval("DYN_NOTCH_MAX") ?? 600, fs * 0.45);
  g.fillStyle = css("--line"); g.globalAlpha = 0.45; g.fillRect(X(lo), 8, X(hi) - X(lo), h); g.globalAlpha = 1;
  if (F) {
    const a = F.ax[fftAxis], bin = fs / 128;
    g.strokeStyle = css("--s3"); g.lineWidth = 2; g.globalAlpha = fresh ? 1 : 0.4; g.beginPath();
    a.forEach((db, k) => { if (k < 1) return; const x = X(k * bin), y = Y(db); k > 1 ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); g.globalAlpha = 1;
  } else { g.fillStyle = css("--mute"); g.textAlign = "center"; g.font = `13px ${css("--f-ui")}`; g.fillText(S.conn ? "Đang chờ phổ từ FC…" : "Chưa kết nối", W / 2, H / 2); }
  const T = S.T, cnt = Math.round(pval("DYN_NOTCH_CNT") ?? 0);
  if (T && T.dn && cnt) T.dn[fftAxis].slice(0, cnt).forEach((f, i) => {
    if (!(f > 0)) return; g.strokeStyle = css("--s1"); g.lineWidth = 2; g.beginPath(); g.moveTo(X(f), 8); g.lineTo(X(f), 8 + h); g.stroke();
    g.fillStyle = css("--s1"); g.textAlign = "left"; g.font = `600 11px ${css("--f-ui")}`; g.fillText(Math.round(f) + " Hz", X(f) + 4, 20 + i * 14);
  });
}

function drawGraph() {
  const c = $("#gCv"); const [g, W, H] = sizeCanvas(c); const def = SERIES[gCur];
  g.fillStyle = css("--panel"); g.fillRect(0, 0, W, H);
  const win = +$("#gWin").value * 1000, now = S.hist.length ? S.hist[S.hist.length - 1].ts : performance.now();
  const data = S.hist.filter(h => h.ts >= now - win);
  const cols = [css("--s1"), css("--s2"), css("--s3"), css("--s4")];
  let mn = Infinity, mx = -Infinity;
  data.forEach(h => def.k(h.t).forEach(v => { if (isFinite(v)) { mn = Math.min(mn, v); mx = Math.max(mx, v); } }));
  if (!isFinite(mn)) { mn = -1; mx = 1; } if (mx - mn < 1e-3) { mx += 1; mn -= 1; }
  const pad = (mx - mn) * 0.1; mn -= pad; mx += pad;
  const L = 56, B = 20, w = W - L - 8, h = H - B - 8;
  g.strokeStyle = css("--line"); g.fillStyle = css("--mute"); g.font = `11px ${css("--f-ui")}`; g.textAlign = "right"; g.lineWidth = 1;
  for (let i = 0; i <= 4; i++) { const v = mn + (mx - mn) * i / 4, y = 8 + h - h * i / 4; g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke(); g.fillText(Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(2), L - 6, y + 4); }
  g.textAlign = "center"; for (let s = 0; s <= win / 1000; s += win > 10000 ? 5 : 1) g.fillText("-" + (win / 1000 - s) + "s", L + w * s / (win / 1000), H - 4);
  def.n.forEach((_, si) => {
    g.strokeStyle = cols[si % 4]; g.lineWidth = 1.8; g.beginPath();
    data.forEach((d, i) => { const v = def.k(d.t)[si]; const x = L + w * (1 - (now - d.ts) / win), y = 8 + h - (v - mn) / (mx - mn) * h; i ? g.lineTo(x, y) : g.moveTo(x, y); });
    g.stroke();
  });
  const last = data.length ? def.k(data[data.length - 1].t) : [];
  $("#gLeg").innerHTML = def.n.map((n, i) => `<span><i style="background:${cols[i % 4]}"></i>${n} <b class="mono">${last[i] != null ? fx(last[i], 2) : ""}</b></span>`).join("");
}

function drawAccIcons() {
  $$("#pos6 canvas").forEach(c => {
    const [g, W, H] = sizeCanvas(c); const r = +c.dataset.r * Math.PI / 180, p = +c.dataset.p * Math.PI / 180;
    g.clearRect(0, 0, W, H); g.strokeStyle = css("--line"); g.beginPath(); g.moveTo(8, H - 8); g.lineTo(W - 8, H - 8); g.stroke();
    // side view drawing: pitch rotates in x-z; roll shown as front view
    g.save(); g.translate(W / 2, H / 2 + 4);
    if (p) { g.rotate(-p); g.fillStyle = css("--fg"); g.fillRect(-26, -3, 52, 6); g.fillStyle = css("--accent"); g.beginPath(); g.moveTo(30, 0); g.lineTo(22, -6); g.lineTo(22, 6); g.fill(); }
    else { g.rotate(r); g.fillStyle = css("--fg"); g.fillRect(-26, -3, 52, 6); g.fillStyle = css("--accent"); g.fillRect(-4, -12, 8, 9); g.fillStyle = css("--mute"); g.font = `10px ${css("--f-ui")}`; g.textAlign = "center"; g.fillText("trên", 0, -15); }
    g.restore();
  });
}


/* ------------ ghi telemetry ra CSV (Đồ thị → Ghi CSV) ------------ */
var REC = { on: false, cols: null, rows: [], t0: 0, MAX: 72000 };    // tối đa ~1 giờ ở 20 Hz
function recFlat(T) {
  const o = {};
  for (const [k, v] of Object.entries(T)) {
    if (k === "t" || k === "f") continue;
    if (typeof v === "number") o[k] = v;
    else if (Array.isArray(v)) v.forEach((x, i) => { if (typeof x === "number") o[`${k}_${i}`] = x; else if (Array.isArray(x)) x.forEach((y, j) => { if (typeof y === "number") o[`${k}_${i}_${j}`] = y; }); });
  }
  return o;
}
function recPush(T) {
  const o = recFlat(T);
  if (!REC.cols) REC.cols = Object.keys(o);
  REC.rows.push([((performance.now() - REC.t0) / 1000).toFixed(3), ...REC.cols.map(k => o[k] ?? "")]);
  if (REC.rows.length >= REC.MAX) { toast("Đã ghi tối đa 1 giờ — tự dừng", 1); recStop(); }
  else if (REC.rows.length % 20 === 0) $("#gRec").textContent = `■ Dừng (${Math.round(REC.rows.length / 20)} s)`;
}
function recStop() {
  REC.on = false; $("#gRec").textContent = "● Ghi CSV"; $("#gRec").classList.remove("crit");
  if (!REC.rows.length) { toast("Chưa nhận được dữ liệu nào", 1); return; }
  const csv = ["t_s," + REC.cols.join(","), ...REC.rows.map(r => r.join(","))].join("\n");
  const d = new Date(), p = n => String(n).padStart(2, "0");
  const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([csv], { type: "text/csv" }));
  a.download = `esp32fc_tlm_${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}.csv`; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 5000);
  toast(`Đã lưu ${REC.rows.length} dòng × ${REC.cols.length + 1} cột`);
  REC.rows = []; REC.cols = null;
}
$("#gRec").onclick = () => {
  if (REC.on) { recStop(); return; }
  if (!S.conn && !S.demo) { toast("Chưa kết nối FC", 1); return; }
  REC.on = true; REC.rows = []; REC.cols = null; REC.t0 = performance.now();
  $("#gRec").textContent = "■ Dừng (0 s)"; $("#gRec").classList.add("crit");
};
