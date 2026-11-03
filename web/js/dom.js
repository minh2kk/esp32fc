// Cập nhật DOM (~10 Hz), chỉ cho trang đang mở
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
/* ------------ DOM updates (~10 Hz) ------------ */
function pill(el, cls, html) { if (!el) return; el.className = "pill " + cls; setH(el, html); }
function updateDom() {
  const T = S.T; if (!T) return;
  pill($("#pArm"), T.arm ? "armed" : "ok", `<b>Động cơ</b>${T.arm ? "ARMED" : "DISARMED"}`);
  const auto = (T.am & (16 | 128)) || (T.x && T.x[11]) || (T.auto && T.auto[0]);
  pill($("#pMode"), T.fs || (T.rth && T.rth[0] >= 1 && T.rth[0] <= 4) || (T.x && T.x[0]) ? "crit" : auto ? "auto" : "ok", `<b>Chế độ</b>${modeText(T)}`);
  pill($("#pBat"), T.bat[4] ? "crit" : T.bat[3] ? "warn" : "ok", `<b>Pin${T.bat[1] ? " " + T.bat[1] + "S" : ""}</b>${fx(T.bat[0], 2)} V${T.bat[1] ? " · " + fx(T.bat[0] / T.bat[1], 2) : ""}`);
  pill($("#pGps"), T.gps[0] ? "ok" : (T.st & 8) ? "warn" : "crit", `<b>GPS</b>${T.gps[0] ? "3D" : "Chưa fix"} · ${T.gps[1]} vệ tinh`);
  pill($("#pRc"), T.lnk[0] ? (T.lnk[2] < 50 ? "warn" : "ok") : "crit", `<b>Sóng RC</b>${T.lnk[0] ? T.lnk[2] + "%" : "MẤT"}`);
  const odrD = (pval("IMU_ODR") ?? 1) > 0.5 ? 3200 : 1600;
  pill($("#pLoop"), T.loop[0] < odrD * 0.92 ? "warn" : "ok", `<b>Vòng lặp</b>${(T.loop[0] / 1000).toFixed(2)} k · ${fx(T.loop[3], 0)} Hz`);
  const pgData = onPg("data");
  if (pgData) {
  $("#tAlt").innerHTML = fx(T.alt, 1) + "<small>m</small>"; $("#tVz").innerHTML = fx(T.vz, 1) + "<small>m/s</small>";
  $("#tSpd").innerHTML = fx(T.gps[5], 1) + "<small>m/s</small>"; $("#tHdg").innerHTML = fx(T.att[2], 0) + `<small>°${(T.st & 128) ? " la bàn ngược" : ""}</small>`;
  $("#tBat").innerHTML = fx(T.bat[0], 2) + "<small>V</small>"; $("#tCell").innerHTML = (T.bat[1] ? fx(T.bat[0] / T.bat[1], 2) : "—") + "<small>V</small>";
  $("#tLq").innerHTML = (T.lnk[0] ? T.lnk[2] : "—") + "<small>%</small>"; $("#tRssi").innerHTML = (T.lnk[0] ? T.lnk[1] : "—") + "<small>dBm</small>";
  // pre-arm
  const blk = []; BLOCKS.forEach((b, i) => { if (T.blk & (1 << i)) blk.push(b); });
  const pa = $("#prearm"); pa.classList.toggle("okstate", !blk.length);
  setH(pa, T.arm ? "<div>Đang bay — mọi kiểm tra đã qua</div>" : blk.length ? blk.map(b => `<div>${b}</div>`).join("") : "<div>Sẵn sàng ARM</div>");
  }
  if (onPg("setup", "modes")) updateModes(T);
  if (onPg("setup", "led") && LED.n !== ledCount()) ledRender();
  if (pgData && T.nav) {
    const f = T.nav[0], gs = T.gps;
    const items = [
      [f & 2, `GPS: fix 3D, ${gs[1]} vệ tinh (≥ ${Math.round(pval("NAV_MIN_SATS") ?? 7)}), sai số ${fx(T.nav[7], 1)} m (≤ ${fx(pval("NAV_MAX_HACC") ?? 3, 1)})`],
      [f & 4, "La bàn đạt (không ngược chiều gyro)"],
      [f & 8, "Baro đạt"],
      [f & 1, "Ước lượng vị trí hợp lệ"],
      [f & 256, "Hoặc: optical flow + laser (giữ vị trí trong nhà, không cần GPS/la bàn)"],
      [f & 16, "Ổn định liên tục ≥ 2 s"],
    ];
    const nc = $("#navChk"); nc.classList.toggle("okstate", !!(f & 16));
    setH(nc, items.map(([ok, txt]) => `<div class="${ok ? "ok" : ""}">${txt}</div>`).join(""));
    const np = $("#navPill");
    if (f & 32) { np.className = "pill ok"; np.textContent = ((f & 128) ? "Đang giữ · gạt cần" : "Đang giữ vị trí") + ((f & 256) && !(f & 2) ? " (flow)" : ""); }
    else if (f & 16) { np.className = "pill info"; np.textContent = "Sẵn sàng"; }
    else { np.className = "pill warn"; np.textContent = "Chưa sẵn sàng"; }
    $("#nHome").textContent = (f & 64) ? `${fx(T.nav[8], 1)} m · hướng ${fx(T.nav[9], 0)}°` : "Chưa có home (ARM khi GPS đạt)";
    $("#nVel").textContent = `${fx(Math.hypot(T.nav[3], T.nav[4]), 2)} m/s`;
    $("#nErr").textContent = (f & 32) ? `${fx(Math.hypot(T.nav[5] - T.nav[1], T.nav[6] - T.nav[2]), 2)} m` : "—";
    $("#nGl").textContent = T.nav[10];
    const k = T.ekf;
    $("#nEkf").textContent = !k ? "—" : k[2] < 0 ? "bộ lọc bù (EKF_ENABLE = 0)" :
      `vị trí ±${k[0] >= 0 ? fx(k[0], 2) + " m" : "—"} · vận tốc ±${k[1] >= 0 ? fx(k[1], 2) : "—"} m/s · độ cao ±${fx(k[2], 2)} m · khớp GPS ${fx(k[4], 1)}, baro ${fx(k[5], 1)}`;
    if (T.rth) {
      const [st, why, ta, byFs] = T.rth;
      $("#nRth").textContent = st >= 1 && st <= 4 ? `${RTH_ST[st]} · độ cao bay về ${fx(ta, 0)} m${byFs ? " · do failsafe" : ""}`
        : st === 5 ? `Đã hủy: ${RTH_WHY[why] || "—"}` : (f & 64) && (f & 16) ? "Sẵn sàng" : "Chưa sẵn sàng (cần home + GPS + la bàn)";
      if (st >= 1 && st <= 4) { np.className = "pill crit"; np.textContent = "RTH · " + RTH_ST[st]; }
    }
  }
  if (T.bb && onPg("bb")) {
    const [st, used, cap, saved, pct, sec, ssec, nfl, unsaved] = T.bb, kb = v => (v / 1024).toFixed(0) + " KB";
    const bp = $("#bbPill");
    bp.className = "pill " + (st === 2 ? "crit" : st === 3 ? "warn" : st === 1 ? "ok" : "");
    bp.textContent = ["Tắt / lỗi PSRAM", "Sẵn sàng", "● Đang ghi", `Đang lưu flash ${pct}%`][st] || "—";
    $("#bbRam").textContent = cap ? `${kb(used)} / ${kb(cap)} · ≈ ${fx(sec, 0)} s` : "—";
    $("#bbFlash").textContent = (saved ? `${nfl != null ? nfl + " chuyến · " : ""}${kb(saved)} · ≈ ${fx(ssec, 0)} s` : "Trống") +
      (unsaved > 0 && st !== 2 ? ` · chưa lưu ${kb(unsaved)}` : "");
    const r = Math.round(pval("BB_RATE") ?? 2), odr = (pval("IMU_ODR") ?? 1) > 0.5 ? 3200 : 1600;
    $("#bbRate").textContent = (r ? `${Math.round(odr / r)} Hz (mỗi ${r} vòng)` : "Tắt") + (T.bb[9] ? ` · bỏ ${T.bb[9]} khung (hàng đợi đầy)` : "");
    $("#bbProg").style.width = (st === 3 ? pct : cap ? used / cap * 100 : 0) + "%";
    const busy = T.arm || st === 3;
    $("#bbGetRam").disabled = busy || !used; $("#bbGetFlash").disabled = busy || !saved; $("#bbSave").disabled = busy || !used; $("#bbErase").disabled = busy;
  }
  { // thống kê nhiễu baro 10 s gần nhất
    const now = performance.now(); S.baroH = (S.baroH || []).concat([[now, T.alt]]).filter(h => now - h[0] < 10000);
  }
  if (T.hov != null && onPg("tune", "hold")) {
    $("#aHov").textContent = `${fx(T.hov, 3)}${T.hl ? " (vừa học)" : ""}`;
    $("#aAlt").textContent = `${fx(T.actl ?? T.ae, 2)} / ${fx(T.at, 2)} m`; $("#aVz").textContent = `${fx(T.vz, 2)} m/s`; $("#aBias").textContent = `${fx(T.ab, 2)} m/s²`;
    $("#aCorr").textContent = T.bc == null ? "—" : `${T.bc >= 0 ? "+" : ""}${fx(T.bc, 2)} m · ${T.bcok ? "đang dùng GPS" : "chưa dùng (cần ARM + GPS tốt)"}`; $("#aNoise").textContent = baroNoiseText();
    if (T.az) { $("#aInn").textContent = `${fx(T.az[0] * 100, 0)} cm${T.az[0] > 0.4 ? " · cao: che xốp kỹ hơn / dời baro khỏi luồng gió cánh" : ""}`; $("#aAcc").textContent = (T.am & 16) ? `${fx(T.az[2], 2)} / ${fx(T.az[1], 2)} m/s²` : `— / ${fx(T.az[1], 2)} m/s²`;
      if (T.rf) $("#aSrc").textContent = T.rf[15] ? `Laser · cách đất ${fx(T.rf[13], 2)} m` : T.rf[12] ? `Baro (laser ${fx(T.rf[13], 2)} m > RF_HOLD_ALT)` : "Baro";
      if (T.az.length > 3) $("#aComp").textContent = T.arm ? `×${fx(T.az[3], 3)}` : `×${fx(T.az[3], 3)} (áp dụng khi ARM)`; }
    if (T.vib) { const vm = Math.max(...T.vib); const e = $("#aVib"); e.textContent = `${T.vib.map(v => fx(v, 1)).join(" / ")} · ${vibLabel(vm)}`; e.className = vm < 15 ? "ok" : vm < 30 ? "warn" : "crit"; }
    $("#aState").textContent = [(T.lnd & 2) ? "Failsafe đang hạ có kiểm soát" : (T.lnd & 1) ? "Chạm đất" : (T.am & 16) ? "Đang giữ độ cao" : "—",
      T.az && T.az[4] ? "⚠ accel bão hòa do rung — đang dựa vào baro" : "", T.az && T.az[5] ? "sát đất: bỏ nhiễu baro do hiệu ứng mặt đất" : ""].filter(Boolean).join(" · ");
  }
  // tự cất / hạ cánh
  if (T.auto && onPg("tune", "auto")) {
    const st = T.auto[0];
    pill($("#afPill"), st ? (st === 4 || st === 5 ? "warn" : "ok") : "", st ? AF_ST[st] : "Tắt");
    $("#afSt").textContent = st ? `${AF_ST[st]}${st === 3 ? " — cần ga về giữa để điều khiển độ cao" : ""}` : (T.bx & 512) ? "Công tắc AUTO đang bật (gạt xuống rồi lên để cất cánh)" : "Tắt";
    $("#afAlt").textContent = `${fx(T.actl, 2)} m${st ? " / " + fx(T.auto[1], 2) + " m" : ""}`;
    $("#afSrc").textContent = T.rf && T.rf[15] ? `Laser (cách đất ${fx(T.rf[13], 2)} m)` : "Baro — có laser sẽ cất/hạ chính xác hơn";
    $("#afAltTxt").textContent = `${fx(pval("TKOF_ALT"), 1)} m`;
  }
  if (T.atn) {
    const [st, ax, prog, amp, have, applied, saved] = T.atn;
    const key = `${have}${applied}${saved}${st}`;
    if (key !== S.atKey) { S.atKey = key; if (have) send({ cmd: "atune_get" }); }
  }
  if (T.atn && onPg("tune", "auto")) {
    const [st, ax, prog, amp, have, applied, saved] = T.atn;
    pill($("#atPill"), st === 4 ? "ok" : st === 5 ? "crit" : st ? "warn" : "", AT_ST[st] || "—");
    $("#atAx").textContent = st >= 1 && st <= 3 ? `${AXN[ax]} (${ax + 1}/3)` : st === 4 ? "đủ 3 trục" : "—";
    $("#atAmp").textContent = st === 2 ? `${fx(amp * 100, 0)}% ga` : "—";
    $("#atProg").style.width = (st === 4 ? 100 : st >= 1 && st <= 3 ? (ax * 100 + (st === 2 ? prog : st === 3 ? 100 : 0)) / 3 : 0) + "%";
    $("#atSave").disabled = !!T.arm || !(S.at && S.at.have);
  }
  // trạng thái PID
  if (pgData && T.pon != null) {
    const on = T.pon & 1, air = T.pon & 2, ps = $("#pidState"), hint = $("#pidHint");
    if (!T.arm) { ps.className = "pill"; ps.textContent = "PID — (chưa ARM)"; hint.textContent = ""; }
    else if (on) { ps.className = "pill ok"; ps.textContent = air ? "PID bật · đã cất cánh" : "PID bật"; hint.textContent = air ? "Đã vượt 25% ga: PID giữ bật cả khi về 0 ga (airmode) đến lúc DISARM." : ""; }
    else { ps.className = "pill warn"; ps.textContent = "PID tắt"; hint.textContent = "Ga dưới 5% và chưa cất cánh: PID tạm tắt để máy không giật trên mặt đất. Đẩy ga lên 10–20% (đã tháo cánh) để thấy motor phản ứng."; }
  }
  // motors
  if (pgData) T.mot.forEach((v, i) => { setW($("#mb" + (i + 1)), (v * 100).toFixed(1) + "%"); $("#mv" + (i + 1)).textContent = (v * 100).toFixed(0) + "%"; });
  // sensors table
  const st = T.st, okS = (b, txt) => `<span class="${b ? "ok" : "crit"}">${b ? "● " : "○ "}${txt}</span>`;
  if (onPg("setup", "sens")) setH($("#sensTbl"), [
    ["ICM45686 (IMU)", "SPI · CS10 INT14", okS(st & 1, st & 64 ? "OK, ngắt DRDY" : st & 1 ? "OK, không có INT" : "Lỗi"), `${fx(T.imT, 1)} °C`],
    [`${S.info.baroChip || "BMP280/388"} (baro)`, "I2C 0x76/77", okS(st & 2, st & 2 ? "OK" : "Không thấy"), `${fx(T.bp / 100, 1)} hPa · ${fx(T.bT, 1)} °C · nhiễu ${baroNoiseText()}`],
    ["La bàn QMC5883", "I2C 0x2C / 0x0D", okS((st & 4) && !(st & 128), st & 128 ? "Ngược chiều gyro" : st & 4 ? "OK" : "Không thấy"), `${fx(T.mh, 0)}°`],
    ["HGLRC M100 (GPS)", "UART2 · RX15 TX16", okS(st & 8, st & 16 ? "Fix 3D" : st & 8 ? "Có dữ liệu, chưa fix" : "Không có dữ liệu"), `${T.gps[1]} sat · ${T.gps[8]} bd`],
    ["MTF-01P (laser + flow)", "UART0 · RX40 TX41", okS(T.rf && T.rf[0], T.rf ? (T.rf[0] ? `${RF_PROTO[T.rf[1]]} ${T.rf[2]}` : T.rf[20] ? "Mất tín hiệu" : "Chưa thấy") : "—"), T.rf && T.rf[0] ? `${T.rf[9] ? fx(T.rf[8], 2) + " m" : "— m"} · flow ${T.fl && T.fl[2] ? "OK" : "—"} · ${fx(T.rf[6], 0)} Hz` : "—"],
    ["RP4TD (CRSF)", "UART1 · TX17 RX18", okS(st & 32, st & 32 ? "Có link" : "Mất link"), T.lnk[0] ? `LQ ${T.lnk[2]}% · ${T.lnk[1]} dBm` : "—"],
    ["Pin", "ADC GPIO1", okS(T.bat[0] > 2.5, T.bat[0] > 2.5 ? T.bat[1] + "S" : "USB"), `${fx(T.bat[0], 2)} V`],
    ["Rung (accel)", "lọc ACC_LPF_HZ", okS(T.vib && Math.max(...T.vib) < 15, T.vib ? vibLabel(Math.max(...T.vib)) : "—"), T.vib ? `${T.vib.map(v => fx(v, 1)).join(" / ")} m/s² · bão hòa ${T.clip}` : "—"],
    ["Vòng rate", "core 1", okS(T.loop[0] > 1400, fx(T.loop[0], 0) + " Hz"), `${T.loop[1]} µs · max ${T.loop[2]} µs`],
    ["Vòng góc", "core 0", okS((T.loop[3] || 0) > 400, fx(T.loop[3], 0) + " Hz"), `${T.loop[4] ?? "—"} µs · max ${T.loop[5] ?? "—"} µs`],
  ].map(r => `<tr><td>${r[0]}</td><td class="small muted">${r[1]}</td><td class="small">${r[2]}</td><td class="num small">${r[3]}</td></tr>`).join(""));
  // PID trực tiếp
  if (T.ff && onPg("tune", "pid")) {
    setH($("#pidLive"), ["Roll", "Pitch", "Yaw"].map((n, i) => `<tr><td>${n}</td><td class="num">${fx(T.sp[i], 0)}</td><td class="num">${fx(T.gy[i], 0)}</td><td class="num">${fx(T.pid[i], 3)}</td><td class="num">${fx(T.ff[i], 3)}</td><td class="num">${fx(T.dg[i], 1)}</td></tr>`).join(""));
    $("#pTpa").textContent = fx(T.tpa, 2); $("#pAg").textContent = fx(T.ag, 2);
    $("#pC1").textContent = `${fx(T.loop[0], 0)} Hz, ${T.loop[1]} µs`;
    if (T.lt) {
      const st = ["Đọc IMU", "Lọc", "PID + mixer", "Xuất motor", "Chẩn đoán + blackbox"], tot = T.lt.slice(0, 5).reduce((a, b) => a + b, 0);
      const odr = (pval("IMU_ODR") ?? 1) > 0.5 ? 3200 : 1600, budget = 1e6 / odr, slow = T.loop[0] < odr * 0.92;
      const o = T.osc || [0, 0, 0, 0, 0], osc = i => o[2 * i] > 0.06 && o[2 * i] > 2 * o[2 * i + 1];
      setH($("#loopTbl"), `<div class="tbl-wrap"><table><thead><tr><th>Vòng rate (core 1)</th><th class="num">Trung bình</th></tr></thead><tbody>` +
        st.map((n, i) => `<tr><td>${n}</td><td class="num">${fx(T.lt[i], 1)} µs</td></tr>`).join("") +
        `<tr><td><b>Tổng</b> / lớn nhất (ngân sách ${fx(budget, 0)} µs)</td><td class="num ${tot > budget * 0.8 ? "crit" : ""}">${fx(tot, 0)} / ${fx(T.lt[5], 0)} µs</td></tr>` +
        `<tr><td>Mẫu IMU bị bỏ</td><td class="num ${T.lt[6] > odr * 0.03 ? "warn" : ""}">${T.lt[6]}/s</td></tr>` +
        `<tr><td>Phần D / phần P (roll · pitch) khi bay</td><td class="num ${osc(0) || osc(1) ? "crit" : ""}">${fx(o[0], 3)}/${fx(o[1], 3)} · ${fx(o[2], 3)}/${fx(o[3], 3)}</td></tr>` +
        `<tr><td>Mixer bão hòa khi bay</td><td class="num ${o[4] > 3 ? "warn" : ""}">${fx(o[4], 1)}%</td></tr>` +
        (S.info.imuSpi ? `<tr><td>SPI IMU · ghi LEDC nhanh</td><td class="num ${S.info.imuSpi < 15 ? "warn" : ""}">${S.info.imuSpi} MHz · ${S.info.escFast ? "có" : "không"}</td></tr>` : "") +
        `</tbody></table></div>` +
        (slow ? `<div class="banner small" style="margin-top:6px">Vòng rate chậm hơn thiết kế (${fx(T.loop[0], 0)}/${odr} Hz): bước nào lớn nhất ở bảng trên là chỗ cần xử lý.</div>` : "") +
        (osc(0) || osc(1) ? `<div class="banner small crit" style="margin-top:6px">Dao động cao tần do D: phần D lớn hơn 2 lần phần P. Giảm D / D_min, siết ốc khung và đế FC, dùng DShot.</div>` : ""));
    } $("#pC0").textContent = `${fx(T.loop[3], 0)} Hz, ${T.loop[4]} µs`;
  }
  // Laser & flow
  if (T.rf && onPg("setup", "rf")) {
    const r = T.rf, f = T.fl || [];
    const [link, proto, baud, bps, fps, crc, dHz, fHz, dist, dOk, str, prec, rfOk, agl, rvz, surf, steps, spikes, scanning, hb, present] = r;
    const calOk = f[4] && f[4] === f[5];
    pill($("#rfPill"), link ? "ok" : present ? "crit" : "", link ? "Có tín hiệu" : present ? "MẤT TÍN HIỆU" : "Chưa thấy");
    $("#rfProto").textContent = link || present ? `${RF_PROTO[proto] || "—"} · ${baud} baud` : `— · đang thử ${baud} baud${hb ? " · gửi heartbeat" : ""}`;
    $("#rfBps").textContent = bps; $("#rfFps").textContent = fps; $("#rfHz").textContent = `${fx(dHz, 0)} Hz · ${fx(fHz, 0)} Hz`; $("#rfCrc").textContent = crc;
    $("#rfDist").textContent = dOk ? `${fx(dist, 3)} m` : link ? `không hợp lệ (${fx(dist, 3)} m)` : "—";
    $("#rfStr").textContent = link ? `${str} · ${prec}` : "—";
    $("#rfAgl").textContent = rfOk ? `${fx(agl, 3)} m` : "—"; $("#rfVz").textContent = rfOk ? `${fx(rvz, 2)} m/s` : "—";
    $("#rfSrc").textContent = surf ? `Laser (dưới ${fx(pval("RF_HOLD_ALT"), 1)} m)` : rfOk ? "Baro (đang cao hơn RF_HOLD_ALT)" : "Baro";
    $("#rfSteps").textContent = `${steps} · ${spikes}`;
    pill($("#flPill"), f[6] ? "ok" : calOk ? "warn" : "", f[6] ? "Đang dùng" : calOk ? "Chờ điều kiện" : "Chưa hiệu chuẩn");
    $("#flRaw").textContent = link ? `${fx(f[0], 3)} / ${fx(f[1], 3)}` : "—";
    $("#flQ").textContent = link ? `${f[3]} · ${f[2] ? "hợp lệ" : "không hợp lệ"} (cờ cảm biến ${f[13] ?? "?"}${pval("FLOW_IGN_ST") > 0.5 ? ", đang bỏ qua cờ" : ""})` : "—";
    $("#flCalSt").textContent = calOk ? `OK · trễ ${fx(pval("FLOW_DELAY_MS"), 0)} ms` : f[5] && f[4] && f[4] !== f[5] ? "Đơn vị flow đổi (đổi giao thức?) — hiệu chuẩn lại" : "Chưa hiệu chuẩn";
    $("#flVel").textContent = f[6] ? `${fx(f[7], 2)} / ${fx(f[8], 2)} m/s` : "—"; $("#flRej").textContent = f[9] ?? "—";
    const cal = f[10], n = f[11], rate = f[12];
    $("#flCalTxt").textContent = cal ? `Đang thu: ${n} mẫu · lắc ${fx(rate, 1)} rad/s` : "";
    $("#flCalProg").style.width = cal ? Math.min(100, n / 1500 * 50 + Math.min(1, rate / 1.0) * 50) + "%" : "0%";
    $("#flCalGo").disabled = !!cal || T.arm; $("#flCalFin").disabled = !cal; $("#flCalNo").disabled = !cal;
    // chẩn đoán
    let v, cls = "";
    if (!present && bps === 0) { cls = "crit"; v = `Không nhận được byte nào từ MTF-01P. Kiểm tra: dây TX của cảm biến nối GPIO40 (không phải GPIO41), nguồn 5 V, GND chung. FC đang thử ${baud} baud.`; }
    else if (!link && bps > 0) { v = `Có ${bps} byte/s nhưng chưa đọc được gói: đang dò baud (${baud}) / giao thức. Nếu kéo dài > 15 s, dùng MicoAssistant đặt giao thức MicoLink (hoặc MSP / AUTO), 115200 baud.`; }
    else if (!link) { cls = "crit"; v = "Mất tín hiệu MTF-01P (trước đó có). Kiểm tra dây / nguồn."; }
    else if (crc > 0 && fps > 0 && crc > S.rfCrc0 + 20) { v = "Nhiều lỗi CRC: dây dài / nhiễu nguồn. Đi dây ngắn, xoắn TX-GND, tránh dây motor."; }
    else if (!dOk) { v = "Khoảng cách không hợp lệ: quá gần (< 2 cm), quá xa, hoặc mặt hấp thụ ánh sáng (đen, kính, nước). Nâng máy lên 0,3–2 m để thử."; }
    else if (!f[2] && f[3] >= (pval("FLOW_QMIN") ?? 20)) { v = `Cảm biến báo chất lượng flow ${f[3]} nhưng cờ trạng thái = ${f[13] ?? "?"} (không hợp lệ). Cầm máy cao 0,3–1 m, lắc nhẹ: nếu "Flow thô X / Y" thay đổi theo chuyển động thì dữ liệu tốt, chỉ cờ là sai — đặt FLOW_IGN_ST = 1 (ô tham số bên dưới) để firmware chỉ xét chất lượng.`; }
    else if (!f[2]) { v = "Flow không hợp lệ: cần > 60 lux, sàn có hoa văn, cách sàn > 8 cm. Che ống kính rồi mở lại để thử."; }
    else if (!calOk) { v = `Laser hoạt động tốt (${RF_PROTO[proto]}, ${fx(dHz, 0)} Hz). Flow có dữ liệu nhưng CHƯA HIỆU CHUẨN — làm bước hiệu chuẩn bên dưới để giữ vị trí bằng flow.`; }
    else { cls = "ok"; v = `MTF-01P hoạt động tốt: ${RF_PROTO[proto]} ${baud} baud, laser ${fx(dHz, 0)} Hz, flow ${fx(fHz, 0)} Hz, đã hiệu chuẩn.`; }
    S.rfCrc0 = S.rfCrc0 == null ? crc : S.rfCrc0 + Math.max(0, (crc - S.rfCrc0) * 0.01);
    const rv = $("#rfVerdict"); rv.className = "banner small " + (cls === "crit" ? "crit" : cls === "ok" ? "info" : ""); rv.textContent = v;
  }
  // GPS diagnostics
  if (T.gpx) {
    const [bps, nOk, nFail, uOk, ft] = T.gpx, now = performance.now();
    // so với số liệu cách đây ~2,5 s để không nhấp nháy khi GPS chỉ gửi 1 Hz
    S.gpxHist = (S.gpxHist || []).concat([[now, T.gpx]]).filter(h => now - h[0] < 3000);
    const pv = S.gpxHist[0][1];
    if (now - S.gpxHist[0][0] >= 2000) S.gpxSeen = true;
    if (onPg("setup", "sens")) {
    const nmeaNew = nOk > pv[1], ubxNew = uOk > pv[3], failNew = nFail > pv[2];
    $("#gBps").textContent = bps + " B/s"; $("#gBaud").textContent = T.gps[8];
    $("#gNmea").textContent = `${nOk} / ${nFail}`; $("#gUbx").textContent = uOk;
    $("#gFix").textContent = ["Không fix", "Dead reckoning", "2D", "3D", "GNSS+DR", "Chỉ thời gian"][ft] || ft;
    $("#gSat").textContent = `${T.gps[1]} · ${fx(T.gps[7], 2)}`;
    $("#gPos").textContent = T.gps[0] ? `${T.gps[2].toFixed(7)}, ${T.gps[3].toFixed(7)}` : "—";
    $("#gAlt").textContent = T.gps[0] ? `${fx(T.gps[4], 1)} m · ${fx(T.gps[5], 1)} m/s` : "—";
    let v, cls;
    if (now - S.gpxHist[0][0] < 2000 && !S.gpxSeen) { cls = ""; v = "Đang kiểm tra dữ liệu GPS…"; }
    else if (bps === 0) { cls = "crit"; v = "Không nhận được byte nào. Dây TX của GPS phải nối vào GPIO15 (không phải GPIO16), GND phải chung với ESP32, module phải có nguồn 5 V. Đèn PPS nháy chỉ chứng tỏ module có fix, không chứng tỏ dữ liệu tới được ESP32."; }
    else if (!nmeaNew && !ubxNew) { cls = ""; v = `Có ${bps} B/s nhưng chưa đọc được câu nào${failNew ? " (sai checksum)" : ""}: sai baud. FC đang tự dò baud, đợi 10–15 giây.`; }
    else if (!T.gps[0]) { cls = ""; v = `Đã đọc được GPS (${ubxNew ? "UBX" : "NMEA"}) ở ${T.gps[8]} baud, đang chờ fix: ${T.gps[1]} vệ tinh. Đưa ra chỗ thoáng, xa WiFi/USB 3.0.`; }
    else { cls = "ok"; v = `GPS hoạt động: fix 3D, ${T.gps[1]} vệ tinh, giao thức ${ubxNew ? "UBX NAV-PVT" : "NMEA"} ở ${T.gps[8]} baud.`; }
    const gv = $("#gpsVerdict"); gv.className = "banner small " + (cls === "crit" ? "crit" : cls === "ok" ? "info" : ""); gv.textContent = v;
    }
  }
  if (onPg("setup", "acc")) {
  $("#accRaw").textContent = T.ar.map(v => fx(v, 3)).join("  "); $("#accCal").textContent = T.ac.map(v => fx(v, 3)).join("  ");
  $("#accMag").textContent = fx(Math.hypot(...T.ac), 3); $("#accAtt").textContent = `${fx(T.att[0], 1)}°  ${fx(T.att[1], 1)}°`;
  for (let i = 0; i < 6; i++) $("#pos" + i).classList.toggle("done", !!(T.cal[2] & (1 << POS_CODE[i])));
  }
  setW($("#accProg"), ((T.cal[0] === 3 || T.cal[0] === 2 || T.cal[0] === 1) ? Math.min(1, T.cal[1]) * 100 : 0) + "%");
  if (onPg("setup", "mag")) {
  $("#magHdg").textContent = fx(T.mh, 1) + "°"; $("#ahrsHdg").textContent = fx(T.att[2], 1) + "°";
  {
    // Tốc độ đổi hướng la bàn (tính ở web) so với tốc độ quay yaw của gyro
    const now = performance.now(), md = S.magDir || (S.magDir = { t: now, h: T.mh, rate: 0 });
    if (now - md.t > 250) { md.rate = ((((T.mh - md.h) % 360) + 540) % 360 - 180) / ((now - md.t) / 1000); md.t = now; md.h = T.mh; }
    const gr = T.gy[2], el = $("#magDir"), bad = !!(T.st & 128);
    let txt = `Gyro yaw ${fx(gr, 0)}°/s · la bàn ${fx(md.rate, 0)}°/s`, cls = "banner small";
    if (bad) { cls += " crit"; txt = `La bàn đang quay NGƯỢC chiều gyro (tỉ lệ ${fx(T.myr, 2)}). FC đã tạm bỏ la bàn. Đảo MAG_FLIP rồi kiểm tra lại Bắc/Nam, sau đó calib lại. ` + txt; }
    else if (Math.abs(gr) > 30) {
      const ok = Math.sign(gr) === Math.sign(md.rate) && Math.abs(md.rate) > Math.abs(gr) * 0.4;
      cls += ok ? " info" : " crit"; txt = (ok ? "Cùng chiều: đúng. " : "Không khớp chiều/tốc độ: kiểm tra MAG_FLIP / MAG_ALIGN. ") + txt;
    } else txt = "Xoay máy nằm phẳng theo chiều kim đồng hồ: hai số phải cùng dương và gần bằng nhau. " + txt;
    el.className = cls; el.textContent = txt;
  }
  $("#magRaw").textContent = T.mg.map(v => fx(v, 3)).join("  "); $("#magNorm").textContent = fx(Math.hypot(...T.mc), 3);
  $("#magStat").textContent = T.cal[0] === 4 ? `Đang thu: ${T.cal[3]} mẫu (FC) · ${S.magPts.length} điểm hiển thị` : `Không hiệu chuẩn · ${S.magPts.length} điểm`;
  }
  if (onPg("setup", "rc")) {
  const fn = {}; [["RC_MAP_ROLL", "Roll"], ["RC_MAP_PITCH", "Pitch"], ["RC_MAP_THR", "Ga"], ["RC_MAP_YAW", "Yaw"]].forEach(([n, l]) => { const v = pval(n); if (v) fn[Math.round(v) - 1] = l; });
  for (let i = 1; i <= 8; i++) { const m = Math.round(pval(`MR${i}_MODE`) || 0), c = Math.round(pval(`MR${i}_CH`) || 0) - 1; if (m > 0 && c >= 0 && !(fn[c] || "").includes(BOXES[m])) fn[c] = (fn[c] ? fn[c] + "/" : "") + BOXES[m]; }
  T.rc.forEach((v, i) => { const p = Math.max(0, Math.min(1, (v - 988) / 1024)); setW($("#rcb" + i), (p * 100).toFixed(1) + "%"); $("#rcv" + i).textContent = v; setH($("#rcl" + i), `CH${i + 1}${fn[i] ? `<em>${fn[i]}</em>` : ""}`); });
  $("#rcLink").textContent = T.lnk[0] ? `LQ ${T.lnk[2]}% · RSSI ${T.lnk[1]} dBm · SNR ${T.lnk[3]}` : "Không có tín hiệu";
  }
  if (onPg("setup", "batt")) {
  $("#bV").textContent = fx(T.bat[0], 2) + " V"; $("#bC").textContent = T.bat[1] || "— (USB)"; $("#bCell").textContent = T.bat[1] ? fx(T.bat[0] / T.bat[1], 2) + " V" : "—"; $("#bPct").textContent = T.bat[1] ? fx(T.bat[2], 0) + " %" : "—";
  }
  updateExtra(T);
  // motor test state
  if (T.arm && mRunning) stopMotorTest();
}

let lastDom = 0;
function frame(ts) {
  // Vẽ canvas khi có telemetry mới / có thay đổi (không phải 60 lần/giây); chỉ phần của trang + tab đang mở.
  const P = S.page, sp = S.sub;
  const fresh = S.lastTl !== S.drawnTl, d = S.dirty;
  if (fresh || d || ts - (S.lastDraw || 0) > 500) {
    S.lastDraw = ts; S.drawnTl = S.lastTl; S.dirty = false;
    const slow = d || ts - (S.lastSlow || 0) > 1000; if (slow) S.lastSlow = ts;   // canvas phụ thuộc tham số: 1 lần/giây
    if (P === "data") { drawHud(); drawPos(); }
    else if (P === "mis") drawMis();
    else if (P === "graph") drawGraph();
    else if (P === "setup") {
      if (sp.setup === "sens") drawQuad3d();
      else if (sp.setup === "motor") drawQuadTop();
      else if (sp.setup === "mag") { drawMagPlane("#magXY", 0, 1); drawMagPlane("#magXZ", 0, 2); drawMagPlane("#magYZ", 1, 2); }
      else if (sp.setup === "rf") { drawRf(); drawFlowVec(); }
      else if (sp.setup === "acc" && !drawAccIcons.done) { drawAccIcons(); drawAccIcons.done = true; }
    } else if (P === "tune") {
      if (sp.tune === "rates" && slow) drawRates();
      else if (sp.tune === "filt") { if (slow) drawFilt(); drawFft(); }
    }
  }
  const fftVis = onPg("tune", "filt") && S.conn;
  if (fftVis !== S.fftOn) { S.fftOn = fftVis; if (S.conn) send({ cmd: "fft_on", on: fftVis }); }
  const cpuVis = onPg("system") && S.conn;
  if (cpuVis !== S.cpuOn) { S.cpuOn = cpuVis; if (S.conn) send({ cmd: "cpu_on", on: cpuVis }); }
  if (cpuVis && S.cpuDirty) { S.cpuDirty = false; renderCpu(); }
  if (P === "bb" && BB.dirty) { BB.dirty = false; bbDrawAll(); }
  if (ts - lastDom > 100) { lastDom = ts; updateDom(); }
  requestAnimationFrame(frame);
}
addEventListener("resize", () => { drawAccIcons.done = false; S.dirty = true; });


// ---- Tải CPU (Hệ thống): task FreeRTOS theo core, chặng vòng attitude, chặng task hệ thống, vòng rate ----
const CPU_AT = ["IMU + AHRS", "Độ cao", "Ước lượng vị trí", "RC + chế độ + ARM", "An toàn + RTH", "Điều hướng / giữ vị trí", "Ga + chạm đất + gửi core 1"];
const CPU_SY = ["CRSF (tay điều khiển)", "GPS + laser/flow", "I2C: baro, la bàn, pin", "Blackbox (lưu flash)", "Web GCS", "MAVLink", "Khác"];
const CPU_TASK = { rate: "Vòng rate", attitude: "Vòng attitude", dynfft: "FFT notch động", atune: "AutoTune", system: "Task hệ thống", async_tcp: "Web (AsyncTCP)",
  wifi: "WiFi", tiT: "TCP/IP (lwIP)", esc: "ESC (RMT)", IDLE0: "Rảnh core 0", IDLE1: "Rảnh core 1", sys_evt: "Sự kiện hệ thống", ipc0: "IPC core 0", ipc1: "IPC core 1", esp_timer: "Bộ định thời" };
function renderCpu() {
  const m = S.cpu; if (!m) return;
  const bar = (pct, cls) => `<div class="prog" style="margin:4px 0 8px"><i style="width:${Math.min(100, Math.max(0, pct)).toFixed(1)}%${cls ? ";background:var(--" + cls + ")" : ""}"></i></div>`;
  const col = p => p > 85 ? "crit" : p > 65 ? "warn" : "";
  const tk = m.tk;
  $("#cpuNote").textContent = tk ? "· cập nhật 1 lần/giây" : "· đang ARM: chỉ đo chặng (bảng task chỉ lấy khi DISARM để không làm trễ vòng bay)";
  if (tk) {
    const idle = c => (tk.find(t => t[0] === "IDLE" + c) || [0, 0, 100])[2];
    setH($("#cpuCores"), [0, 1].map(c => { const load = 100 - idle(c); return `<div class="row" style="justify-content:space-between"><b>Core ${c}</b><span class="tnum ${col(load)}">${fx(load, 1)} %</span></div>${bar(load, col(load) || null)}`; }).join("") +
      `<p class="small muted">Core 1 chỉ có vòng rate + FFT; core 0 gánh mọi thứ còn lại (WiFi, web, cảm biến, vòng attitude).</p>`);
    const rows = tk.filter(t => t[2] >= 0.05 && !/^IDLE/.test(t[0])).sort((a, b) => b[2] - a[2]).slice(0, 14);
    setH($("#cpuTasks"), `<div class="tbl-wrap"><table><thead><tr><th>Task</th><th class="num">Core</th><th class="num">% core</th><th class="num">Ưu tiên</th><th class="num">Stack trống</th></tr></thead><tbody>` +
      rows.map(t => `<tr><td>${CPU_TASK[t[0]] || t[0]}<span class="small muted"> ${CPU_TASK[t[0]] ? t[0] : ""}</span></td><td class="num">${t[1] < 0 ? "–" : t[1]}</td><td class="num">${fx(t[2], 1)}</td><td class="num">${t[3]}</td><td class="num ${t[4] < 512 ? "crit" : t[4] < 1024 ? "warn" : ""}">${t[4]} B</td></tr>`).join("") + `</tbody></table></div>`);
  } else { setH($("#cpuCores"), ""); setH($("#cpuTasks"), ""); }
  const at = m.at || [], atT = at.reduce((a, b) => a + b, 0), atB = 2000;
  setH($("#cpuAtt"), `<div class="tbl-wrap"><table><thead><tr><th>Vòng attitude 500 Hz (core 0)</th><th class="num">µs / vòng</th></tr></thead><tbody>` +
    CPU_AT.map((n, i) => `<tr><td>${n}</td><td class="num">${fx(at[i], 1)}</td></tr>`).join("") +
    `<tr><td><b>Tổng</b> (ngân sách ${atB} µs)</td><td class="num ${col(atT / atB * 100)}">${fx(atT, 0)} · ${fx(atT / atB * 100, 1)} %</td></tr></tbody></table></div>`);
  const sy = m.sy || [], syT = sy.reduce((a, b) => a + b, 0);
  setH($("#cpuSys"), `<div class="tbl-wrap"><table><thead><tr><th>Task hệ thống (core 0)</th><th class="num">% core 0</th></tr></thead><tbody>` +
    CPU_SY.map((n, i) => `<tr><td>${n}</td><td class="num">${fx((sy[i] || 0) / 1e4, 2)}</td></tr>`).join("") +
    `<tr><td><b>Tổng</b></td><td class="num">${fx(syT / 1e4, 1)}</td></tr></tbody></table></div>`);
  const T = S.T;
  if (T && T.lt) {
    const odr = (pval("IMU_ODR") ?? 1) > 0.5 ? 3200 : 1600, budget = 1e6 / odr, tot = T.lt.slice(0, 5).reduce((a, b) => a + b, 0), p = tot / budget * 100;
    setH($("#cpuRate"), `<div class="row" style="justify-content:space-between"><b>Vòng rate ${odr} Hz (core 1)</b><span class="tnum ${col(p)}">${fx(tot, 0)} / ${fx(budget, 0)} µs · ${fx(p, 0)} %</span></div>${bar(p, col(p) || null)}<p class="small muted">Chi tiết từng chặng: Tuning → PID.</p>`);
  }
}
