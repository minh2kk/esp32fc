// Khởi động
// (embed_web.py ghép các file js/*.js theo thứ tự trong index.html thành một <script>)
/* ------------ boot ------------ */
setConn("off");
requestAnimationFrame(frame);
const servedByFc = location.protocol === "http:" && location.host && !/^(localhost|127\.)/.test(location.hostname);
if (servedByFc) { $("#host").value = location.host; connect(location.host); }
else startDemo();
