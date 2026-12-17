"""
網頁影像監看（Flask）
用法：
    monitor = WebMonitor()
    monitor.start()
    monitor.publish(frame, {"fps": 40.0})   # Call once per frame
    monitor.stop()
網頁可以觀看、錄影、鎖定與解除鎖定目標，以及開關偵測資訊。
注意：YOLO 版鎖定目標時，會同時啟動馬達的自動追蹤。
"""

import logging
import socket
import threading
import time

import cv2
from flask import Flask, Response, abort, jsonify, request
from werkzeug.serving import make_server

from video_recorder import VideoRecorder

PAGE = """<!doctype html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>雲台影像監看</title>
<style>
  body { margin: 0; background: #14171a; color: #e8eaed;
         font-family: "Microsoft JhengHei", system-ui, sans-serif; }
  main { max-width: 1000px; margin: 0 auto; padding: 16px; }
  header { display: flex; justify-content: space-between;
           align-items: center; margin-bottom: 12px; }
  h1 { font-size: 20px; margin: 0; }
  #state { padding: 4px 12px; border-radius: 4px; background: #5f6368; }
  #state.ok { background: #1e7d3c; }
  #state.warn { background: #9a5b00; }
  #state.bad { background: #b3261e; }
  img { width: 100%; aspect-ratio: 8 / 5; object-fit: contain;
        background: #000; display: block; cursor: crosshair; }
  dl { display: grid; grid-template-columns: repeat(auto-fit, minmax(130px, 1fr));
       gap: 12px; margin: 16px 0; }
  dt { color: #9aa0a6; font-size: 13px; }
  dd { margin: 2px 0 0; font-size: 20px; font-variant-numeric: tabular-nums; }
  .actions { display: flex; flex-wrap: wrap; align-items: center;
            gap: 12px; margin-top: 12px; }
  button { font: inherit; font-size: 17px; padding: 12px 20px; border: 0;
           border-radius: 6px; color: #fff; cursor: pointer; }
  #lock { background: #1e7d3c; }
  #unlock { background: #9a5b00; }
  #start { background: #b3261e; }
  #stop { background: #3f5f8a; }
  #overlay { background: #4a4f55; }
  dl[hidden] { display: none; }
  #mic { color: #9aa0a6; font-size: 14px; }
  button:disabled { background: #33383d !important; color: #8b9197; cursor: default; }
</style>
</head>
<body>
<main>
  <header><h1>雲台影像監看</h1><span id="state">連線中</span></header>
  <img id="video" src="/video" alt="即時影像">
  <div class="actions">
    <button id="lock" disabled>鎖定</button>
    <button id="unlock" disabled>解除鎖定</button>
    <span id="target" role="status"></span>
  </div>
  <div class="actions">
    <button id="start" disabled>開始錄影</button>
    <button id="stop" disabled>停止錄影</button>
    <span id="record" role="status"></span>
    <span id="mic"></span>
  </div>
  <div class="actions">
    <button id="overlay" disabled>隱藏偵測資訊</button>
  </div>
  <dl id="data">
    <div><dt>FPS</dt><dd id="fps">-</dd></div>
    <div><dt>偵測處理 (ms)</dt><dd id="process_ms">-</dd></div>
    <div><dt>人數</dt><dd id="people">-</dd></div>
    <div><dt>信心度</dt><dd id="conf">-</dd></div>
    <div><dt>dx (px)</dt><dd id="dx">-</dd></div>
    <div><dt>dy (px)</dt><dd id="dy">-</dd></div>
  </dl>
</main>
<script>
const $ = id => document.getElementById(id);
let offline = false;

function show(text, cls) { $("state").textContent = text; $("state").className = cls; }

let busy = false;

function showRecord(s) {
  if (busy) return;
  $("start").disabled = s.recording;
  $("stop").disabled = !s.recording;
  $("mic").textContent = "麥克風：" + (s.microphone ?? "不錄聲音");
  const t = s.record_seconds;
  $("record").textContent = s.recording
    ? "● 錄影中 " + Math.floor(t / 60) + ":" + String(t % 60).padStart(2, "0")
    : s.record_message;
}

async function record(action) {
  busy = true;
  $("start").disabled = $("stop").disabled = true;
  let s = null;
  try {
    const r = await fetch("/record/" + action,
                          {method: "POST", headers: {"X-Gimbal": "1"}});
    s = await r.json();
  } catch (e) {
    $("record").textContent = "操作失敗，請重試";
  }
  busy = false;
  if (s) showRecord(s);
}
$("start").onclick = () => record("start");
$("stop").onclick = () => record("stop");

function showTarget(s) {
  // "locked" is missing when the program has no target control
  const known = typeof s.locked === "boolean";
  // Always available: they also start and stop the motor tracking
  $("lock").disabled = $("unlock").disabled = !known;
  $("target").textContent = s.target_message || (known ? "鎖定或點影像中的人，會啟動馬達追蹤" : "");
}

let overlay = true, overlayBusy = false;

function showOverlay(s) {
  if (overlayBusy) return;
  overlay = s.overlay;
  $("overlay").disabled = false;
  $("overlay").textContent = overlay ? "隱藏偵測資訊" : "顯示偵測資訊";
  $("data").hidden = !overlay;
}

$("overlay").onclick = async () => {
  overlayBusy = true;
  $("overlay").disabled = true;
  let s = null;
  try {
    const r = await fetch("/overlay/" + (overlay ? "off" : "on"),
                          {method: "POST", headers: {"X-Gimbal": "1"}});
    if (r.ok) s = await r.json();
  } catch (e) {}
  overlayBusy = false;
  if (s) showOverlay(s);    // Otherwise the next poll restores the button
};

async function target(action, point) {
  try {
    const r = await fetch("/target/" + action, {
      method: "POST",
      headers: {"X-Gimbal": "1", "Content-Type": "application/json"},
      body: JSON.stringify(point ?? {})});
    if (!r.ok) throw new Error(r.status);
  } catch (e) {
    $("target").textContent = "操作失敗，請重試";
  }
}
$("lock").onclick = () => target("lock");
$("unlock").onclick = () => target("unlock");
$("video").onclick = e => {
  const v = $("video"), box = v.getBoundingClientRect();
  if (!v.naturalWidth || $("state").className === "bad") return;
  // The picture may have black bars inside the box
  const scale = Math.min(box.width / v.naturalWidth, box.height / v.naturalHeight);
  const x = (e.clientX - box.left - box.width / 2) / (v.naturalWidth * scale) + 0.5;
  const y = (e.clientY - box.top - box.height / 2) / (v.naturalHeight * scale) + 0.5;
  if (x >= 0 && x <= 1 && y >= 0 && y <= 1) target("lock", {x, y});
};

async function poll() {
  try {
    const r = await fetch("/status", {cache: "no-store",
                                      signal: AbortSignal.timeout(2000)});
    const s = await r.json();
    // Reconnect the video after the program was restarted
    if (offline) { $("video").src = "/video?" + Date.now(); offline = false; }
    if (s.age === null || s.age > 2) show("影像停止更新", "bad");
    else if (s.detected) show("已鎖定目標", "ok");
    else if (s.locked === false && s.auto === false) show("未鎖定", "warn");
    else show("搜尋目標中", "warn");
    for (const k of ["fps", "process_ms", "people", "conf", "dx", "dy"])
      $(k).textContent = s[k] ?? "-";
    showRecord(s);
    showTarget(s);
    showOverlay(s);
  } catch (e) {
    offline = true;
    show("程式離線", "bad");
    $("start").disabled = $("stop").disabled = true;
    $("lock").disabled = $("unlock").disabled = true;
    $("overlay").disabled = true;
    $("record").textContent = $("target").textContent = "";
  }
  setTimeout(poll, 500);
}
poll();
</script>
</body>
</html>
"""


def local_ip():
    """Return the IP address that other devices on the network can use."""

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect(("8.8.8.8", 80))      # UDP: nothing is sent
            return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"      # No network


class WebMonitor:

    def __init__(self, host="127.0.0.1", port=5000, max_fps=20, quality=75,
                 microphone=None):
        self.host = host
        self.port = port
        self.interval = 1 / max_fps
        self.quality = quality

        self.cond = threading.Condition()
        self.frame = None
        self.record_frame = None
        self.frame_id = 0
        self.frame_time = None
        self.status = {}
        self.command = None
        self.overlay = True         # Draw boxes and text on the image
        self.running = False
        self.server = None
        self.recorder = VideoRecorder(self._latest_record_frame, microphone)

        # JPEG is shared by all viewers, so extra viewers cost little
        self.jpeg_lock = threading.Lock()
        self.jpeg = None
        self.jpeg_id = 0

    # ---------- 影像程式呼叫 ----------

    def start(self):
        """Start the web server in the background; return True on success."""

        # Windows may let two programs share a port, so test it first
        with socket.socket() as probe:
            probe.settimeout(0.5)
            if probe.connect_ex(("127.0.0.1", self.port)) == 0:
                print(f"網頁監看未啟動：連接埠 {self.port} 已被使用。")
                return False

        logging.getLogger("werkzeug").setLevel(logging.ERROR)

        try:
            self.server = make_server(
                self.host, self.port, self._create_app(), threaded=True)
        except (OSError, SystemExit) as e:
            print(f"網頁監看未啟動：{e}")
            return False

        self.running = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        print(f"網頁監看：http://127.0.0.1:{self.port}")
        if self.host == "0.0.0.0":
            print(f"其他裝置：http://<這台電腦的 IP>:{self.port}（沒有密碼保護）")
        return True

    def publish(self, frame, status, record_frame=None):
        """Share the newest frame. The caller must not modify it afterwards.

        record_frame: optional image to record instead, e.g. in full size
        """

        if not self.running:
            return

        with self.cond:
            self.frame = frame
            self.record_frame = frame if record_frame is None else record_frame
            self.frame_id += 1
            self.frame_time = time.monotonic()
            self.status = status
            self.cond.notify_all()

    def address(self):
        """Return "ip:port" of the web page, or "" when it is not running."""

        if not self.running:
            return ""
        host = local_ip() if self.host == "0.0.0.0" else self.host
        return f"{host}:{self.port}"

    def take_command(self):
        """Return the newest web command once, or None.

        ("lock", None), ("lock", (x, y)) with x, y in 0..1, or ("unlock", None)
        """
        with self.cond:
            command, self.command = self.command, None
            return command

    def stop(self):
        if not self.running:
            return

        with self.cond:
            self.running = False
            self.cond.notify_all()

        self.recorder.close()       # Finish the MP4 before the program exits
        self.server.shutdown()
        self.server.server_close()

    # ---------- 網頁伺服器 ----------

    def _latest_record_frame(self):
        with self.cond:
            return self.record_frame

    def _encode(self, frame, frame_id):
        with self.jpeg_lock:
            if frame_id > self.jpeg_id:
                ok, data = cv2.imencode(
                    ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                if ok:
                    self.jpeg = data.tobytes()
                    self.jpeg_id = frame_id
            return self.jpeg

    def _stream(self):
        last_id = 0

        while True:
            start = time.monotonic()

            with self.cond:
                self.cond.wait_for(
                    lambda: not self.running or self.frame_id != last_id)
                if not self.running:
                    return
                frame, last_id = self.frame, self.frame_id

            jpeg = self._encode(frame, last_id)
            if jpeg is not None:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                       + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")

            # Limit the rate, so tracking keeps most of the CPU
            time.sleep(max(0.0, self.interval - (time.monotonic() - start)))

    def _create_app(self):
        app = Flask(__name__)

        @app.get("/")
        def index():
            return PAGE

        @app.get("/video")
        def video():
            return Response(
                self._stream(), headers={"Cache-Control": "no-store"},
                mimetype="multipart/x-mixed-replace; boundary=frame")

        @app.get("/status")
        def status():
            with self.cond:
                data = dict(self.status)
                seen = self.frame_time
            data["age"] = None if seen is None else time.monotonic() - seen
            data["overlay"] = self.overlay
            data.update(self.recorder.status())
            return jsonify(data)

        @app.before_request
        def check_origin():
            # Other web sites cannot send this header, so they cannot
            # record or change the target
            if (request.method == "POST"
                    and request.headers.get("X-Gimbal") != "1"):
                abort(403)

        @app.post("/target/<action>")
        def target(action):
            if action not in ("lock", "unlock"):
                abort(404)

            point = None
            data = request.get_json(silent=True)
            if action == "lock" and data:
                try:
                    point = (float(data["x"]), float(data["y"]))
                except (KeyError, TypeError, ValueError):
                    abort(400)
                if not all(0 <= v <= 1 for v in point):
                    abort(400)

            # The tracking loop runs it, so the tracker is used by one thread
            with self.cond:
                self.command = (action, point)
            return jsonify(ok=True)

        @app.post("/overlay/<state>")
        def overlay(state):
            if state not in ("on", "off"):
                abort(404)
            self.overlay = state == "on"
            return jsonify(overlay=self.overlay)

        @app.post("/record/<action>")
        def record(action):
            if action == "start" and self.running:
                self.recorder.start()
            elif action == "stop":
                self.recorder.stop()
            else:
                abort(404)
            return jsonify(self.recorder.status())

        return app
