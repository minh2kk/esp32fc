// Đèn LED WS2812B: tô màu từng pixel (Thiết lập → Đèn LED). FC giữ 64 màu; giao diện chỉ hiện LED_COUNT pixel đầu.
// Mỗi lần đổi màu gửi cả chuỗi (384 ký tự hex) sau 120 ms không đổi nữa — FC áp dụng ngay, tự lưu flash khi DISARM.
const LED = { c: null, sel: new Set(), last: -1, loaded: false, t: 0, n: -1 };
const ledHex = (r, g, b) => [r, g, b].map(v => v.toString(16).padStart(2, "0")).join("");
function ledOpen() { if (!LED.loaded && S.conn) { LED.loaded = true; send({ cmd: "led_get" }); } ledRender(); }
function ledRecv(c) { LED.c = []; for (let i = 0; i < 64; i++) LED.c.push(c.substr(i * 6, 6)); LED.loaded = true; ledRender(); }
function ledCount() { return Math.max(0, Math.min(64, Math.round(pval("LED_COUNT") ?? 0))); }
function ledRender() {
  const n = ledCount(), box = $("#ledStrip"); LED.n = n;
  if (!LED.c) { box.innerHTML = `<span class="small muted">${S.conn ? "Đang tải màu từ FC…" : "Chưa kết nối"}</span>`; return; }
  pill($("#ledPill"), n ? "ok" : "", n ? `${n} LED` : "Tắt (LED_COUNT = 0)");
  $("#ledNote").textContent = n ? `Chế độ ${["tắt", "màu tự đặt + cảnh báo", "trạng thái bay (màu tự đặt không dùng)", "chỉ màu tự đặt"][pval("LED_MODE") | 0] || "?"} · độ sáng ${pval("LED_BRIGHT") ?? "?"} %` : "Đặt LED_COUNT bằng số LED trên dải (tham số bên dưới), Ghi + Lưu flash.";
  box.innerHTML = Array.from({ length: n }, (_, i) => `<button data-i="${i}" class="${LED.sel.has(i) ? "sel" : ""}" style="background:#${LED.c[i]}" title="Pixel ${i + 1}: #${LED.c[i]}">${i + 1}</button>`).join("");
}
function ledPush() {
  clearTimeout(LED.t);
  LED.t = setTimeout(() => send({ cmd: "led_set", c: LED.c.join("") }), 120);
  ledRender();
}
$("#ledStrip").addEventListener("click", e => {
  const b = e.target.closest("button[data-i]"); if (!b) return;
  const i = +b.dataset.i;
  if (e.shiftKey && LED.last >= 0) { const [a, z] = i > LED.last ? [LED.last, i] : [i, LED.last]; for (let k = a; k <= z; k++) LED.sel.add(k); }
  else if (LED.sel.has(i)) LED.sel.delete(i); else LED.sel.add(i);
  LED.last = i; $("#ledCol").value = "#" + LED.c[i]; ledRender();
});
$("#ledPaint").onclick = () => {
  if (!LED.c) return; const v = $("#ledCol").value.slice(1);
  const n = ledCount(); if (!LED.sel.size) for (let i = 0; i < n; i++) LED.sel.add(i);
  LED.sel.forEach(i => LED.c[i] = v); ledPush();
};
$("#ledAll").onclick = () => { for (let i = 0; i < ledCount(); i++) LED.sel.add(i); ledRender(); };
$("#ledNone").onclick = () => { LED.sel.clear(); ledRender(); };
$$("[data-ledp]").forEach(b => b.onclick = () => {
  if (!LED.c) return; const n = ledCount() || 64, h = Math.ceil(n / 2), p = b.dataset.ledp;
  for (let i = 0; i < 64; i++) {
    const k = i % n;
    if (p === "fr") LED.c[i] = k < h ? "00ff00" : "ff0000";
    else if (p === "lr") LED.c[i] = k < h ? "ff0000" : "00ff00";
    else if (p === "w") LED.c[i] = "ffffff";
    else if (p === "off") LED.c[i] = "000000";
    else { const hh = k / n * 6, x = Math.round(255 * (1 - Math.abs(hh % 2 - 1))), q = Math.floor(hh) % 6;
      const rgb = [[255, x, 0], [x, 255, 0], [0, 255, x], [0, x, 255], [x, 0, 255], [255, 0, x]][q]; LED.c[i] = ledHex(...rgb); }
  }
  ledPush();
});
