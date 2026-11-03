// Trang tham số + lệnh trên các trang cài đặt (hiệu chuẩn, vị trí FC, baro)
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
/* ------------ params ------------ */
function loadParams(list) {
  S.P = {}; S.order = [];
  list.forEach(p => { S.P[p.n] = p; S.order.push(p.n); });
  S.pend = {};
  const groups = [...new Set(list.map(p => p.g))];
  $("#pGroup").innerHTML = '<option value="">Tất cả nhóm</option>' + groups.map(g => `<option>${esc(g)}</option>`).join("");
  buildParamForms(); renderParamTable(); refreshParamViews();
}
function pval(n) { return n in S.pend ? S.pend[n] : (S.P[n] ? S.P[n].v : undefined); }
function stepFor(p) { const r = p.mx - p.mn; return r <= 1 ? 0.005 : r <= 20 ? 0.05 : 1; }
function fmtP(v) { return Math.abs(v) >= 100 ? (+v).toFixed(0) : (+(+v).toFixed(4)).toString(); }
function setPend(n, v) {
  const p = S.P[n]; if (!p) return; v = +v; if (isNaN(v)) return;
  v = Math.min(p.mx, Math.max(p.mn, v));
  if (Math.abs(v - p.v) < 1e-7) delete S.pend[n]; else S.pend[n] = v;
  refreshParamViews(n);
}
function writePending() {
  const ks = Object.keys(S.pend);
  if (!ks.length) { toast("Không có thay đổi"); return; }
  ks.forEach(n => send({ cmd: "set_param", name: n, value: S.pend[n] }));
  const reb = ks.filter(n => S.P[n] && S.P[n].r);
  toast(`Đã gửi ${ks.length} tham số` + (reb.length ? ` — ${reb.join(", ")} cần khởi động lại` : ""), reb.length ? 1 : 0);
}
document.addEventListener("click", e => {
  const a = e.target.closest("[data-act]"); if (!a) return;
  if (a.dataset.act === "write") writePending();
  if (a.dataset.act === "save") { if (Object.keys(S.pend).length) writePending(); setTimeout(() => send({ cmd: "save_params" }), 300); }
  if (a.dataset.act === "revert") { S.pend = {}; refreshParamViews(); }
});
// bind inputs that carry data-p
function bindParamInputs(root = document) {
  root.querySelectorAll("[data-p]").forEach(el => {
    if (el._bound) return; el._bound = true;
    el.addEventListener("change", () => {
      const n = el.dataset.p;
      const v = el.type === "checkbox" ? (el.checked ? 1 : 0) : el.value;
      setPend(n, v);
      // selects and checkboxes in setup write immediately
      // Ô chọn / checkbox ở trang Thiết lập: ghi và lưu flash ngay
      if (el.tagName === "SELECT" || el.type === "checkbox") {
        if (!(n in S.pend)) return;
        send({ cmd: "set_param", name: n, value: S.pend[n] });
        setTimeout(() => send({ cmd: "save_params" }), 200);
        if (S.P[n] && S.P[n].r) setTimeout(async () => {
          if (await ask("Cần khởi động lại", `${n} chỉ có hiệu lực sau khi khởi động lại FC. Khởi động lại ngay?`, "Khởi động lại")) send({ cmd: "reboot" });
        }, 400);
      }
    });
  });
}
function paramRows(names) {
  return `<div class="grid" style="gap:6px">` + names.filter(n => S.P[n]).map(n => {
    const p = S.P[n];
    return `<label class="small" title="${esc(p.h)}" style="display:grid;grid-template-columns:minmax(0,1fr) 96px;gap:10px;align-items:center"><span style="min-width:0"><span class="mono">${n}</span><br><span class="muted">${esc(p.h)}</span></span>
      <input type="number" data-p="${n}" step="${stepFor(p)}" min="${p.mn}" max="${p.mx}" style="width:96px;text-align:right"></label>`;
  }).join("") + `</div>`;
}
function buildParamForms() {
  $("#fsParams").innerHTML = paramRows(["BATT_CELLS", "BATT_WARN", "BATT_CRIT", "BATT_SCALE", "BATT_COMP", "FS_TIMEOUT", "FS_ACTION", "FS_DESCENT", "FS_DESC_MAXT", "FS_THR", "FS_LAND_TIME", "LAND_DISARM", "ARM_MAX_ANG", "ARM_THR_MAX"]);
  $("#tuneExtra").innerHTML = paramRows(["ITERM_ROT", "D_MIN_FULL", "FF_LPF_HZ", "ITERM_RELAX", "ITERM_RLX_HZ", "ITERM_RLX_THR", "ANTI_GRAV", "TPA_RATE", "TPA_BP", "TPA_MODE", "PID_I_MAX", "PID_MAX"]);
  $("#angParams").innerHTML = paramRows(["ANG_P", "ANG_I", "ANG_I_MAX", "ANG_FF", "ANG_MAX", "ANG_RATE_MAX", "HZN_TRANS"]);
  $("#ahrsParams").innerHTML = paramRows(["AHRS_KP", "AHRS_KI", "AHRS_MAG_KP"]);
  $("#navParams").innerHTML = paramRows(["NAV_POS_P", "NAV_VEL_P", "NAV_VEL_I", "NAV_VEL_IMAX", "NAV_MAX_SPEED", "NAV_ACCEL", "NAV_MAX_BANK", "NAV_OUT_HZ", "NAV_STICK_DB",
    "NAV_MIN_SATS", "NAV_MAX_HACC", "GPS_DELAY_MS", "EKF_ENABLE", "EKF_ACC_SD", "EKF_BIAS_SD", "EKF_GATE", "NAV_EST_POS_W", "NAV_EST_VEL_W", "NAV_GLITCH_M"]);
  $("#ledParams").innerHTML = paramRows(["LED_PIN", "LED_COUNT", "LED_BRIGHT", "LED_MODE", "LED_FX", "LED_FX_SPD", "LED_MAX_MA"]);
  $("#rfParams").innerHTML = paramRows(["RF_ENABLE", "RF_MAX", "RF_HOLD_ALT", "RF_W", "RF_TILT_MAX", "FLOW_ENABLE", "FLOW_QMIN", "FLOW_IGN_ST", "FLOW_MAX_ALT", "FLOW_VEL_W", "FLOW_DELAY_MS", "FLOW_MXX", "FLOW_MXY", "FLOW_MYX", "FLOW_MYY", "FLOW_CAL_UNIT", "MTF_BAUD", "MTF_HB"]);
  $("#rthParams").innerHTML = paramRows(["RTH_ALT", "RTH_BATT_ALT", "RTH_CLIMB_SPD", "RTH_CLIMB_FIRST", "RTH_SPEED", "RTH_MIN_DIST", "RTH_LOIT_T", "RTH_LAND_SPD", "RTH_LAND_SLOW", "RTH_SLOW_ALT", "RTH_YAW", "RTH_ABORT_M"]);
  $("#dynParams").innerHTML = paramRows(["DYN_NOTCH_CNT", "DYN_NOTCH_Q", "DYN_NOTCH_MIN", "DYN_NOTCH_MAX"]);
  $("#thrnParams").innerHTML = paramRows(["THR_NOTCH", "THR_NOTCH_Q", "THR_LIN_PID", "MIX_YAW_MIN", "TC_LEARN", "GYRO_TC_X", "GYRO_TC_Y", "GYRO_TC_Z", "BARO_TC", "AHRS_GPS_ACC"]);
  $("#sfParams").innerHTML = paramRows(["CRASH_DISARM", "CRASH_G", "YAW_SPIN_THR", "MOT_FAIL_ACT", "BATT_FS_ACT", "BATT_RTH_RES", "FENCE_RADIUS", "FENCE_ALT", "FENCE_ACT", "BEEP_EN", "BEEP_PIN"]);
  $("#misParams").innerHTML = paramRows(["WP_RADIUS", "WP_SPEED", "MIS_END", "ORBIT_RADIUS", "ORBIT_SPEED", "CRUISE_SPD", "FOLLOW_DIST", "FOLLOW_ALT", "RTH_ALT_MODE", "RTH_ALT_K", "RTH_ALT_MIN", "MAV_ENABLE", "MAV_RATE", "CRSF_PARAMS", "CRSF_CELL_V", "CRSF_FM_INFO"]);
  $("#afParams").innerHTML = paramRows(["TKOF_ALT", "TKOF_SPD", "TKOF_SPOOL", "LAND_SPD", "LAND_SLOW", "LAND_SLOW_ALT", "LAND_FIN_SPD", "LAND_FIN_ALT", "ALT_HOVER"]);
  $("#atParams").innerHTML = paramRows(["AT_AGGR", "AT_RATE", "AT_FF", "AT_DMAX"]);
  $("#bbParams").innerHTML = paramRows(["BB_RATE", "BB_SAVE"]) + `<div class="row" style="margin-top:8px"><button class="btn pri" data-act="write">Ghi</button><button class="btn" data-act="save">Lưu flash</button></div>`;
  $("#rateParams").innerHTML = paramRows(["RC_RATE_RP", "RC_RATE_Y", "RC_EXPO_RP", "RC_EXPO_Y", "RC_DEADBAND"]);
  $("#filtParams").innerHTML = paramRows(["IMU_ODR", "GYRO_HW_LPF", "ACC_HW_LPF", "GYRO_LPF_TYPE", "GYRO_LPF_HZ", "GYRO_LPF_DYN", "GYRO_NOTCH_HZ", "GYRO_NOTCH_CUT", "DTERM_LPF_TYPE", "DTERM_LPF_HZ", "DTERM_LPF_DYN", "DTERM_LPF2_HZ", "ACC_LPF_HZ", "RC_SMOOTH_HZ"]);
  $("#altParams").innerHTML = `<dl class="kv" style="margin-bottom:10px"><dt>Ga treo đang dùng</dt><dd id="aHov">—</dd><dt>Độ cao ước lượng / mục tiêu</dt><dd id="aAlt">—</dd><dt>Vận tốc đứng</dt><dd id="aVz">—</dd><dt>Bias accel trục đứng</dt><dd id="aBias">—</dd><dt>Bù trôi baro theo GPS</dt><dd id="aCorr">—</dd><dt>Nhiễu baro khi bay (σ)</dt><dd id="aInn">—</dd><dt>Gia tốc đứng đặt / đo</dt><dd id="aAcc">—</dd><dt>Bù điện áp pin</dt><dd id="aComp">—</dd><dt>Nguồn độ cao</dt><dd id="aSrc">—</dd><dt>Nhiễu baro (10 s, đứng yên)</dt><dd id="aNoise">—</dd><dt>Rung X / Y / Z (m/s²)</dt><dd id="aVib">—</dd><dt>Trạng thái</dt><dd id="aState">—</dd></dl>` +
    `<p class="small muted" style="margin:0 0 8px">Độ cao = accel tích phân 2 lần (nhanh, mượt) + baro sửa chậm (đã bù trễ bộ lọc IIR của BMP280) + vận tốc GPS. Vòng gia tốc giữ lực đẩy ổn định trước khi kịp lệch độ cao.</p>` +
    paramRows(["ALT_HOVER", "ALT_HOVER_LRN", "THR_TILT_COMP", "ALT_P", "VEL_P", "VEL_I", "ALT_ACC_P", "ALT_ACC_I", "ALT_CLIMB_MAX", "ALT_DESC_MAX", "ALT_CLIMB_ACC", "ALT_DEADBAND", "ALT_MAX", "ALT_EST_W", "BARO_IIR", "BARO_LPF_HZ", "ALT_GPS_VZ", "ALT_GPS_TAU", "ALT_GPS_VACC", "MOT_THST_EXPO"]);
  // RC map
  const maps = [["RC_MAP_ROLL", "Roll"], ["RC_MAP_PITCH", "Pitch"], ["RC_MAP_THR", "Ga"], ["RC_MAP_YAW", "Yaw"], ];
  const opts = a => Array.from({ length: 16 }, (_, i) => i + 1).filter(i => i >= a).map(i => `<option value="${i}">Kênh ${i}</option>`).join("");
  $("#rcMap").innerHTML = maps.map(([n, l]) => `<label class="small">${l}<br><select data-p="${n}" style="width:100%">${opts(1)}</select></label>`).join("") +
    ["ROLL", "PITCH", "YAW"].map(a => `<label class="chk small"><input type="checkbox" data-p="RC_REV_${a}"> Đảo ${a.toLowerCase()}</label>`).join("");
  buildModeRows();
  bindParamInputs();
}
function refreshParamViews(only) {
  $$("[data-p]").forEach(el => {
    const n = el.dataset.p; if (only && n !== only) return;
    const v = pval(n); if (v === undefined) return;
    if (document.activeElement === el && el.type === "number") { el.style.borderColor = n in S.pend ? "var(--accent)" : ""; return; }
    if (el.type === "checkbox") el.checked = v > 0.5;
    else if (el.tagName === "SELECT") el.value = String(Math.round(v));
    else el.value = fmtP(v);
    el.style.borderColor = n in S.pend ? "var(--accent)" : "";
  });
  $$("#pTbl tr").forEach(tr => {
    const n = tr.dataset.n; if (!n || (only && n !== only)) return; const p = S.P[n];
    tr.classList.toggle("pend", n in S.pend);
    tr.classList.toggle("mod", Math.abs(p.v - p.d) > 1e-6);
  });
  const c = Object.keys(S.pend).length; $("#pendCnt").textContent = c ? `(${c})` : "";
  $$("[data-pendcnt]").forEach(e => e.textContent = c ? `(${c})` : "");
  renderEscInfo();
}
function renderParamTable() {
  const q = $("#pSearch").value.trim().toLowerCase(), g = $("#pGroup").value, om = $("#pOnlyMod").checked;
  const rows = S.order.map(n => S.P[n]).filter(p => (!g || p.g === g) && (!q || p.n.toLowerCase().includes(q) || p.h.toLowerCase().includes(q)) && (!om || Math.abs(p.v - p.d) > 1e-6));
  $("#pTbl").innerHTML = rows.map(p => `<tr data-n="${p.n}"><td class="mono">${p.n}${p.r ? ' <span class="warn small" title="Cần khởi động lại">⟳</span>' : ""}</td>
    <td class="num"><input type="number" data-p="${p.n}" step="${stepFor(p)}" min="${p.mn}" max="${p.mx}"></td>
    <td class="num mono muted">${fmtP(p.d)}</td><td class="num mono muted small">${fmtP(p.mn)} … ${fmtP(p.mx)}</td>
    <td class="small">${esc(p.g)}</td><td><span class="desc">${esc(p.h)}</span></td></tr>`).join("") ||
    `<tr><td colspan="6" class="muted">Không có tham số khớp bộ lọc${S.order.length ? "" : " — hãy kết nối FC"}.</td></tr>`;
  bindParamInputs($("#pTbl")); refreshParamViews();
}
$("#pSearch").oninput = renderParamTable; $("#pGroup").onchange = renderParamTable; $("#pOnlyMod").onchange = renderParamTable;
$("#pReload").onclick = () => send({ cmd: "get_params" });
$("#pReset").onclick = async () => { if (await ask("Khôi phục mặc định?", "Mọi tham số, kể cả hiệu chuẩn accel/la bàn, sẽ trở về giá trị gốc và lưu vào flash.", "Khôi phục")) send({ cmd: "reset_params" }); };
$("#pExport").onclick = () => {
  const txt = "# ESP32-S3 FC params " + new Date().toISOString() + "\n" + S.order.map(n => `${n},${pval(n)}`).join("\n") + "\n";
  const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([txt], { type: "text/plain" })); a.download = "esp32fc.param"; a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
};
$("#pImport").onchange = e => {
  const f = e.target.files[0]; if (!f) return;
  f.text().then(t => {
    const vals = {}; t.split(/\r?\n/).forEach(l => { const m = l.match(/^\s*([A-Z0-9_]+)\s*[,=\s]\s*(-?[\d.eE+-]+)/); if (m && S.P[m[1]]) vals[m[1]] = +m[2]; });
    const n = Object.keys(vals).length; if (!n) { toast("File không có tham số hợp lệ", 2); return; }
    Object.entries(vals).forEach(([k, v]) => setPend(k, v)); toast(`Đã nạp ${n} giá trị — bấm Ghi để gửi xuống FC`);
  }); e.target.value = "";
};

/* ------------ commands on setup pages ------------ */
$("#btnGyroCal").onclick = () => send({ cmd: "cal_gyro" });
$("#btnLevel").onclick = () => send({ cmd: "cal_level" });
$("#btnAcc6").onclick = () => send({ cmd: "acc6_start" });
$("#btnCalCancel").onclick = () => send({ cmd: "cal_cancel" });
$("#btnMagStart").onclick = () => { S.magPts = []; send({ cmd: "mag_start" }); };
$("#btnMagFin").onclick = () => send({ cmd: "mag_finish" });
$("#btnI2c").onclick = () => send({ cmd: "i2c_scan" });
document.addEventListener("click", e => {
  if (!e.target.closest("[data-baro0]")) return;
  if (S.T && S.T.arm) { toast("Chỉ đặt lại mốc 0 m khi DISARM (khi ARM, FC đã tự đặt mốc tại điểm cất cánh)", 1); return; }
  send({ cmd: "baro_zero" }); S.baroH = [];
});
$("#bCal").onclick = () => send({ cmd: "batt_cal", measured: +$("#bMeas").value });
$("#atGet").onclick = () => send({ cmd: "atune_get" });
$("#atSave").onclick = async () => { if (await ask("Áp dụng PID từ AutoTune", "Ghi P/I/D/D min/FF mới cho cả 3 trục và lưu vào flash?", "Áp dụng & lưu")) send({ cmd: "atune_save" }); };
function renderAtune() {
  const m = S.at; if (!m || !m.ax) return;
  if (!m.have) { $("#atModel").innerHTML = `<tr><td colspan="7" class="muted small">Chưa có kết quả</td></tr>`; $("#atGains").innerHTML = ""; return; }
  $("#atModel").innerHTML = m.ax.map((a, i) => `<tr><td>${AXN[i]}</td><td class="num">${fx(a.A, 0)}</td><td class="num">${fx(a.tau, 0)} ms</td><td class="num">${fx(a.d, 1)} ms</td><td class="num ${a.r2 < 0.85 ? "warn" : ""}">${fx(a.r2 * 100, 0)}%</td><td class="num">${fx(a.wc, 1)} Hz</td><td class="num">${fx(a.pm, 0)}°</td></tr>`).join("");
  const cell = (o, n) => `<td class="num">${fx(o, 0)}<span class="muted"> → </span><b>${fx(n, 0)}</b></td>`;
  $("#atGains").innerHTML = m.ax.map((a, i) => `<tr><td>${AXN[i]}</td>${cell(a.old[0], a.new[0])}${cell(a.old[1], a.new[1])}${cell(a.old[2], a.new[2])}${i < 2 ? cell(a.old[3], a.new[3]) : '<td class="num muted">—</td>'}${cell(a.old[4], a.new[4])}</tr>`).join("") +
    (m.ax.some(a => a.lim) ? `<tr><td colspan="6" class="small warn">Đã giới hạn mức tăng ×2,5 mỗi lần cho an toàn — bay thử, rồi chạy AutoTune thêm lần nữa để tiến tới giá trị tối ưu.</td></tr>` : "");
  $("#atSaved").textContent = m.saved ? "Đã lưu vào flash" : m.applied ? "Đang dùng (chưa lưu)" : "Chưa áp dụng";
}

$("#flCalGo").onclick = () => { $("#flCalRes").textContent = ""; send({ cmd: "flow_cal_start" }); };
$("#flCalFin").onclick = () => send({ cmd: "flow_cal_finish" });
$("#flCalNo").onclick = () => send({ cmd: "flow_cal_cancel" });
$("#escHi").onclick = async () => { if (await ask("Hiệu chuẩn ESC", "Đã tháo cánh và rút pin? FC sẽ xuất ga MAX ngay lập tức.", "Xuất ga MAX")) send({ cmd: "esc_cal_begin", confirm: true }); };
$("#escLo").onclick = () => send({ cmd: "esc_cal_low" });
$("#escEnd").onclick = () => send({ cmd: "esc_cal_end" });
$("#btnReboot").onclick = async () => { if (await ask("Khởi động lại FC?", "Kết nối sẽ mất khoảng 5 giây.", "Khởi động lại")) send({ cmd: "reboot" }); };
$("#wSave").onclick = () => send({ cmd: "set_wifi", mode: +$("#wMode").value, ssid: $("#wSsid").value, pass: $("#wPass").value, apSsid: $("#wApSsid").value, apPass: $("#wApPass").value });
$("#clrLog").onclick = () => $("#log").innerHTML = "";

const POS6 = [["Nằm phẳng", "Mặt trên hướng lên", 0, 0], ["Úp ngược", "Mặt trên chạm đất", 180, 0], ["Mũi hướng lên trời", "Đuôi chạm đất", 0, 90],
  ["Mũi chúc xuống đất", "Mũi chạm đất", 0, -90], ["Cạnh phải xuống", "Nghiêng 90° sang phải", 90, 0], ["Cạnh trái xuống", "Nghiêng 90° sang trái", -90, 0]];
// Mã vị trí FC (khung FLU): 0:+Z 1:-Z 2:+X 3:-X 4:+Y (trái hướng lên = cạnh phải chạm đất) 5:-Y
$("#pos6").innerHTML = POS6.map((p, i) => `<div class="pos" id="pos${i}"><b>${i + 1}. ${p[0]}</b><span class="small muted">${p[1]}</span><canvas data-r="${p[2]}" data-p="${p[3]}"></canvas><button class="btn" data-cap="${i}">Chụp</button></div>`).join("");
// map UI index -> FC position code
const POS_CODE = [0, 1, 2, 3, 4, 5];
$("#pos6").onclick = e => { const b = e.target.closest("[data-cap]"); if (b) send({ cmd: "acc6_capture", pos: POS_CODE[+b.dataset.cap] }); };


// Độ lệch chuẩn và biên độ đỉnh-đỉnh của độ cao baro (10 s), để so trước/sau khi chỉnh
function baroNoise() {
  const a = (S.baroH || []).map(h => h[1]); if (a.length < 20) return null;
  const m = a.reduce((x, y) => x + y, 0) / a.length, sd = Math.sqrt(a.reduce((x, y) => x + (y - m) ** 2, 0) / a.length);
  return { sd, pp: Math.max(...a) - Math.min(...a) };
}
function vibLabel(v) { return v < 7 ? "Tốt" : v < 15 ? "Chấp nhận được" : v < 30 ? "Cao — AltHold kém" : "Rất cao — sửa cơ khí"; }
function baroNoiseText() { const n = baroNoise(); return n ? `σ ${(n.sd * 100).toFixed(1)} cm, đỉnh-đỉnh ${(n.pp * 100).toFixed(0)} cm` : "đang đo…"; }
