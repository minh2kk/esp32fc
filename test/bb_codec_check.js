// Giải mã các file .bbl do test/bb_codec_test.cpp tạo bằng chính bbParse của trang web và so với giá trị gốc.
//   node test/bb_codec_check.js <thư mục ra>
const fs = require("fs"), path = require("path");
const src = fs.readFileSync(path.join(__dirname, "../web/js/blackbox.js"), "utf8");
const grab = n => { const i = src.indexOf(`function ${n}(`); let d = 0, j = src.indexOf("{", i); for (; j < src.length; j++) { if (src[j] === "{") d++; else if (src[j] === "}" && --d === 0) break; } return src.slice(i, j + 1); };
const bbParse = new Function(grab("bbParse") + "\n" + grab("bbPrepare") + "\nreturn bbParse;")();
const dir = process.argv[2];
const exp = {}; let cur = null;
for (const l of fs.readFileSync(path.join(dir, "expected.txt"), "utf8").split("\n")) {
  const w = l.split(" "); if (w[0] === "S") exp[w[1]] = { n: +w[2], f: new Map() };
  else if (w[0] === "F") exp[w[1]].f.set(+w[3], { k: +w[2], v: w.slice(3).map(Number) });   // khóa = time
}
let bad = 0;
for (const name of fs.readdirSync(dir).filter(f => f.endsWith(".bbl")).sort()) {
  const b = fs.readFileSync(path.join(dir, name));
  const log = bbParse(b.buffer.slice(b.byteOffset, b.byteOffset + b.length));
  const parts = [];
  for (const s of log.sessions) {
    if (!s.params) { parts.push("PHIÊN THIẾU THAM SỐ"); bad++; continue; }
    const id = Math.round(s.params[log.hdr.params[0]] - 1000), e = exp[id];
    if (!e) { parts.push(`id lạ ${id}`); bad++; continue; }
    let ok = 0, miss = 0, kMin = 1e9, kMax = -1;
    const tcol = s.cols[0];
    for (let i = 0; i < s.n; i++) {
      const x = e.f.get(tcol[i]); if (!x) continue;
      kMin = Math.min(kMin, x.k); kMax = Math.max(kMax, x.k);
      let eq = true; for (let f = 0; f < x.v.length; f++) if (s.cols[f][i] !== x.v[f]) eq = false;
      eq ? ok++ : miss++;
    }
    if (miss || !ok) bad++;
    parts.push(`chuyến ${id}: ${s.n} khung (k ${kMin}..${kMax} / ${e.n})${miss ? ` SAI ${miss}` : ` khớp ${ok} mẫu`}`);
  }
  console.log(`${name.padEnd(22)} ${log.sessions.length} phiên | ${parts.join(" | ")}`);
}
console.log(bad ? `\nCÓ ${bad} LỖI` : "\nTất cả phiên đều có tham số và khớp 100 % giá trị gốc");
process.exit(bad ? 1 : 0);
