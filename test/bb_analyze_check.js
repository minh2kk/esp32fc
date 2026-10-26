// Chạy bộ phân tích blackbox (web/bb_analyze.js) trên file .bbl thật, dùng chính bộ giải mã của trang web.
//   node test/bb_analyze_check.js <file.bbl>
const fs = require("fs"), path = require("path");
const src = fs.readFileSync(path.join(__dirname, "../web/js/blackbox.js"), "utf8");
const grab = name => { const i = src.indexOf(`function ${name}(`); let d = 0, j = src.indexOf("{", i); for (; j < src.length; j++) { if (src[j] === "{") d++; else if (src[j] === "}" && --d === 0) break; } return src.slice(i, j + 1); };
const bbParse = new Function(grab("bbParse") + "\n" + grab("bbPrepare") + "\nreturn bbParse;")();
const { analyze } = require("../web/bb_analyze.js");
const buf = fs.readFileSync(process.argv[2]);
const t0 = Date.now();
const log = bbParse(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.length));
console.log(`Giải mã: ${log.sessions.length} phiên, ${Date.now() - t0} ms`);
log.sessions.forEach((s, si) => {
  const cols = {};
  log.hdr.fields.forEach((f, i) => { const src = s.cols[i], d = new Float32Array(s.n), k = 1 / f.s; for (let j = 0; j < s.n; j++) d[j] = src[j] * k; cols[f.n] = d; });
  const r = analyze({ hz: s.hz, odr: s.odr, params: s.params || {}, n: s.n, cols });
  console.log(`\n=== Phiên ${si + 1}: ${s.dur.toFixed(1)} s, ${s.hz.toFixed(0)} Hz, đang bay ${r.airS.toFixed(1)} s — phân tích ${r.ms} ms`);
  const S = ["OK ", "CHÚ Ý", "LỖI"];
  for (const f of r.findings) console.log(`  [${S[f.sev]}] ${f.title}\n        ${f.text}`);
  if (r.fixes.length) { console.log("  Gợi ý tham số:"); for (const x of r.fixes) console.log(`    ${x.p}: ${x.from} -> ${x.to}  (${x.why})`); }
  console.log("  Số liệu:", JSON.stringify({ ...r.metrics, step: r.metrics.step && r.metrics.step.map(s => s.segs >= 3 ? { axis: s.axis, peak: +s.peak.toFixed(2), t50: s.t50 && Math.round(s.t50 * 1000), steady: +s.steady.toFixed(2), ring: s.ring, segs: s.segs } : { axis: s.axis, segs: s.segs }) }));
});
