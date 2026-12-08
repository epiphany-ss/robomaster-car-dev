"""在本机浏览器中查看实时黄线识别图层。"""

from contextlib import contextmanager
from html import escape
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Event, Thread
from urllib.parse import parse_qs, urlsplit

import cv2

from track_overlay import LAYERS, render_comparison


PAGE = """<!doctype html>
<html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>EP 实时黄线识别</title>
<style>
  body{margin:0;background:#101c26;color:#e4edf4;font:15px system-ui,sans-serif}
  main{max-width:1440px;margin:auto;padding:20px}
  h1{font-size:24px;margin:0 0 16px}
  fieldset{display:flex;flex-wrap:wrap;gap:10px 24px;border:1px solid #415c6d;padding:12px;margin:0 0 12px}
  label{cursor:pointer;white-space:nowrap}
  input{accent-color:#6bdb9d}
  figure{margin:0}
  figcaption{display:grid;grid-template-columns:1fr 1fr;text-align:center;padding:8px 0}
  figcaption span+span{border-left:1px solid #415c6d}
  .video{background:#0b141d;aspect-ratio:32/9;display:grid;place-items:center}
  img{display:block;width:100%;height:100%;object-fit:contain}
  [hidden]{display:none!important}
  p{white-space:pre-line;min-height:2em;line-height:1.6}
</style>
<main><h1>EP 实时黄线识别</h1>
<fieldset><legend>右侧显示图层</legend>__CONTROLS__</fieldset>
<figure>
  <figcaption><span>相机原始视频</span><span>HSV 识别结果</span></figcaption>
  <div class="video"><img alt="等待两格实时视频"></div>
</figure>
<p id="status" role="status"></p>
</main>
<script>
const toggles = [...document.querySelectorAll('input')];
const image = document.querySelector('img');
const status = document.querySelector('#status');
const selectedLayers = () => toggles.filter(box => box.checked).map(box => box.value).join(',');
function startVideo() {
  image.src = '/stream.mjpg?' + new URLSearchParams({layers:selectedLayers(), t:Date.now()});
}
async function showStatus() {
  try {
    const reply = await fetch('/status', {cache:'no-store'});
    status.textContent = reply.ok ? await reply.text() : '图传服务异常';
  } catch (_) {
    status.textContent = '本地图传服务已断开';
  }
  setTimeout(showStatus, 350);
}
toggles.forEach(box => box.addEventListener('change', () => {
  if (box.value === 'status') status.hidden = !box.checked;
  else startVideo();
}));
image.addEventListener('error', () => {
  setTimeout(startVideo, 800);
});
startVideo();
showStatus();
</script></html>
"""


@contextmanager
def serve_view(port, snapshot, describe, next_frame):
    allowed = {key for key, _, _ in LAYERS}
    defaults = {key for key, _, selected in LAYERS if selected}
    controls = "".join('<label><input type="checkbox" value="{}"{}> {}</label>'.format(
        escape(key), " checked" if selected else "", escape(label)) for key, label, selected in LAYERS)
    page = PAGE.replace("__CONTROLS__", controls).encode("utf-8")
    stopping = Event()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def reply(self, code, kind, payload=b"", stamp=None):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            if stamp is not None:
                self.send_header("X-Frame-Stamp", stamp)
            self.end_headers()
            if payload:
                self.wfile.write(payload)

        def do_GET(self):
            host = self.headers.get("Host", "").split(":")[0]
            if host not in ("127.0.0.1", "localhost"):
                self.send_error(403)
                return
            path = urlsplit(self.path)
            try:
                if path.path == "/":
                    self.reply(200, "text/html; charset=utf-8", page)
                elif path.path == "/stream.mjpg":
                    self.stream(self.layers(parse_qs(path.query, keep_blank_values=True)))
                elif path.path in ("/status", "/frame.jpg"):
                    result, fps = snapshot()
                    if path.path == "/status":
                        self.reply(200, "text/plain; charset=utf-8", describe(result, fps).encode("utf-8"))
                    else:
                        self.frame(result, parse_qs(path.query, keep_blank_values=True))
                else:
                    self.send_error(404)
            except (ConnectionError, TimeoutError):
                pass
            except (RuntimeError, cv2.error):
                self.reply(503, "text/plain; charset=utf-8", "图传暂不可用".encode("utf-8"))

        def layers(self, params):
            return allowed.intersection(params["layers"][0].split(",")) if "layers" in params else defaults

        def jpeg(self, result, layers):
            paired_frame = render_comparison(result, layers)
            ok, encoded = cv2.imencode(".jpg", paired_frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not ok:
                raise RuntimeError("JPEG 编码失败")
            return encoded.tobytes()

        def stream(self, layers):
            self.connection.settimeout(2)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            previous = None
            while not stopping.is_set():
                try:
                    result = next_frame(previous, 0.35)
                    if result is None:
                        continue
                    previous = result
                    payload = self.jpeg(result, layers)
                    header = ("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\n"
                              "X-Frame-Stamp: {}\r\n\r\n").format(len(payload), result.lane.received_at)
                    self.wfile.write(header.encode("ascii") + payload + b"\r\n")
                except (RuntimeError, cv2.error, OSError):
                    return

        def frame(self, result, params):
            stamp = str(result.lane.received_at) if result is not None else ""
            if not stamp or stamp == params.get("stamp", [""])[0]:
                self.reply(204, "image/jpeg")
                return
            self.reply(200, "image/jpeg", self.jpeg(result, self.layers(params)), stamp)

    try:
        server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    except OSError as error:
        raise RuntimeError("无法启动本机图传端口 {}：{}".format(port, error)) from error
    with server:
        worker = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        worker.start()
        try:
            url = "http://127.0.0.1:{}/".format(server.server_port)
            print("实时识别图传 · " + url, flush=True)
            yield url
        finally:
            stopping.set()
            server.shutdown()
            worker.join()
