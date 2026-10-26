// Kiểm tra telemetry nhị phân: bảng src/telemetry_fields.h <-> bộ giải mã web/js/core.js
//   node test/tlm_check.js
// 1) mã hóa giá trị ngẫu nhiên đúng như firmware (TlmW: little-endian, không đệm) rồi giải mã -> phải ra đúng giá trị
// 2) mọi trường T.xxx mà giao diện đọc phải có trong khung đầy đủ (thiếu = ô hiển thị trống)
const fs = require("fs"), path = require("path");
const root = path.join(__dirname, "..");
const hdr = fs.readFileSync(path.join(root, "src/telemetry_fields.h"), "utf8");
const core = fs.readFileSync(path.join(root, "web/js/core.js"), "utf8");
const grab = n => { const i = core.indexOf(`function ${n}(`); let d = 0, j = core.indexOf("{", i); for (; j < core.length; j++) { if (core[j] === "{") d++; else if (core[j] === "}" && --d === 0) break; } return core.slice(i, j + 1); };
const TLM = { v: -1 };
const tlmSchema = new Function("TLM", grab("tlmSchema") + "; return tlmSchema;")(TLM);
const tlmDecode = new Function("TLM", grab("tlmDecode") + "; return tlmDecode;")(TLM);

const list = name => { const s = hdr.slice(hdr.indexOf(`#define ${name}(X)`)); const e = s.search(/\n\s*\n|\n#define (?!\w+\(X\) \\)/); return [...(e > 0 ? s.slice(0, e) : s).matchAll(/X\("([^"]+)", (\w), (\d+),/g)].map(m => ({ p: m[1], t: m[2], d: +m[3] })); };
const FAST = list("TLM_FAST"), FULL = list("TLM_FULL");
const schema = L => L.map(f => `${f.p}:${f.t}:${f.d},`).join("");
tlmSchema({ v: 77, fast: schema(FAST), full: schema(FULL) });
let bad = 0, seed = 1; const rnd = () => { seed = (seed * 1103515245 + 12345) >>> 0; return seed / 4294967296; };

for (const [kind, L] of [[1, FAST], [2, FULL]]) {
  const size = 2 + L.reduce((s, f) => s + (f.t === "d" ? 8 : 4), 0), buf = new ArrayBuffer(size), dv = new DataView(buf), want = [];
  dv.setUint8(0, kind); dv.setUint8(1, 77); let o = 2;
  for (const f of L) {
    let v;
    if (f.t === "f") { v = Math.fround((rnd() - 0.5) * 2000); dv.setFloat32(o, v, true); o += 4; v = Math.round(v * 10 ** f.d) / 10 ** f.d; }
    else if (f.t === "d") { v = (rnd() - 0.5) * 180; dv.setFloat64(o, v, true); o += 8; v = Math.round(v * 10 ** f.d) / 10 ** f.d; }
    else if (f.t === "u") { v = Math.floor(rnd() * 4294967295); dv.setUint32(o, v, true); o += 4; }
    else { v = Math.floor((rnd() - 0.5) * 2e6); dv.setInt32(o, v, true); o += 4; }
    want.push(v);
  }
  const m = tlmDecode(buf);
  L.forEach((f, i) => { const got = f.p.split(".").reduce((a, k) => a == null ? a : a[k], m); if (got !== want[i]) { bad++; if (bad < 8) console.log(`SAI ${f.p}: ${got} != ${want[i]}`); } });
  if ((kind === 1) !== (m.f === 1) || m.t !== "tl") { bad++; console.log("SAI đầu khung", kind); }
  console.log(`khung ${kind === 1 ? "nhanh  " : "đầy đủ"}: ${L.length} trường, ${size} byte — giải mã ${bad ? "SAI" : "đúng"}`);
}
// khung sai phiên bản bảng phải bị bỏ
{ const b = new Uint8Array([2, 5, 0, 0]).buffer; if (tlmDecode(b) !== null) { bad++; console.log("SAI: không bỏ khung khác phiên bản"); } }
// phổ gyro
{ const b = new ArrayBuffer(2 + 4 + 384), dv = new DataView(b); dv.setUint8(0, 3); dv.setUint8(1, 77); dv.setFloat32(2, 1600, true); dv.setInt16(6 + (2 * 64 + 5) * 2, -42, true);
  const m = tlmDecode(b); if (!(m.t === "fft" && m.fs === 1600 && m.ax[2][5] === -42 && m.ax[0].length === 64)) { bad++; console.log("SAI khung phổ"); } else console.log("khung phổ: đúng"); }

// trường giao diện đọc
const keys = new Set(FULL.map(f => f.p.split(".")[0]));
const used = new Set();
for (const f of fs.readdirSync(path.join(root, "web/js"))) for (const m of fs.readFileSync(path.join(root, "web/js", f), "utf8").matchAll(/\bT\.([a-zA-Z]\w*)/g)) used.add(m[1]);
const miss = [...used].filter(k => !keys.has(k));
if (miss.length) { bad++; console.log("Giao diện đọc trường không có trong khung đầy đủ:", miss.join(", ")); }
else console.log(`Giao diện đọc ${used.size} trường — đều có trong bảng`);
console.log(bad ? `\n${bad} lỗi` : "\nTất cả đúng");
process.exit(bad ? 1 : 0);
