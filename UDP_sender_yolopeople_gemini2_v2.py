"""
YOLO 人物追蹤（Orbbec Gemini 2 RGB + CUDA）
偵測人物並以 UDP 送出 status,dx,dy，格式與 UDP_sender_adpative_HSV_gemini2_v2.py 相同。
相機以最高解析度擷取：縮小的畫面用來偵測與顯示，原始畫面用來錄影。
"""

import math
import socket
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from ultralytics import YOLO

from audio_recorder import choose_microphone
from gesture_control import create_gesture_control
from web_monitor import WebMonitor

try:
    from pygrabber.dshow_graph import FilterGraph
except ImportError:
    FilterGraph = None      # Fall back to CAMERA_ID

# =========================================================
# 基本設定
# =========================================================

# Select the camera by name: numeric IDs may change after re-plugging
CAMERA_NAME = "Orbbec Gemini 2 RGB Camera"
CAMERA_ID = 2               # Used only when pygrabber is not installed
CAMERA_FOURCC = "YUY2"

# Small image for detection, tracking, display and the web page
FRAME_WIDTH = 960
FRAME_HEIGHT = 540          # 16:9, the same shape as the captured image

# True : capture 1920x1080 @60, record the full-size image
# False: capture 1280x720 @60 for less USB load, record the small image
# The web page button decides whether boxes and text are shown and recorded
RECORD_HIGH_RES = True

if RECORD_HIGH_RES:
    CAPTURE_WIDTH, CAPTURE_HEIGHT, CAMERA_FPS = 1920, 1080, 60
else:
    CAPTURE_WIDTH, CAPTURE_HEIGHT, CAMERA_FPS = 1280, 720, 60

# No new image for this long means the camera stalled, so it is reopened
STALL_SECONDS = 0.5
SHOW_FPS = 25               # Window refresh rate; tracking is not limited by it

TEXT_COLOR = (0, 100, 0)    # Dark green (B, G, R), for all text on the image

# Mirror the image left-right (display, selection and detection)
MIRROR_IMAGE = False

UDP_IP = "127.0.0.1"
UDP_PORT = 15005
PLOT_IP = "127.0.0.1"
PLOT_PORT = 15006
COMMAND_PORT = 15007        # Key commands and the mode of the PID program
PID_REPORT_SECONDS = 1.0    # No mode report for this long = not tracking

# Web page monitor. "127.0.0.1" = this PC only, "0.0.0.0" = whole network
WEB_ENABLED = True
#WEB_HOST = "127.0.0.1"
WEB_HOST = "127.0.0.1"
WEB_PORT = 5000

# Scale dx/dy to the 320-pixel-wide scale expected by the PID receiver
UDP_ERROR_SCALE = 320 / FRAME_WIDTH

# =========================================================
# YOLO 與追蹤設定
# =========================================================

MODEL_PATH = Path(__file__).resolve().parent / "yolo26n.pt"
DEVICE = "cuda:0"
IMAGE_SIZE = 640            # Smaller was not faster here, and misses far people
PERSON_CLASS = 0            # COCO class 0 = person

ACQUIRE_CONF = 0.50         # Confidence needed to lock a new person
TRACK_CONF = 0.25           # Lower limit once locked (hysteresis)

AUTO_SELECT = True          # Lock the largest person when nobody is selected
LOCK_STARTS_PID = True      # Locking by click or web page starts the motors
HOME_AFTER_RECORDING = True # Recording stopped: end tracking, go home
# Aim point height in the person box, the point the PID keeps centered:
# 0.0 = top of the head, 0.3 = chest, 0.5 = middle, 1.0 = feet
AIM_Y = 0.4

GATE_SCALE = 0.6            # Search radius relative to the box size
GATE_MIN = 60               # Minimum search radius (px)
GATE_GROWTH = 8             # Radius growth per missed frame (px)
GATE_GROWTH_FRAMES = 15     # Stop growing here, so a far person is not taken
MAX_SIZE_RATIO = 2.5        # Reject sudden box area changes beyond this
HOLD_FRAMES = 3             # Keep the last error for brief dropouts
LOST_SECONDS = 1.0          # Then give up and look for a person again

# =========================================================
# UDP 傳送追蹤誤差
# 封包格式：1,dx,dy 或 0,0,0
# =========================================================

def send_error(sock, dx, dy, detected=True):
    """
    將追蹤狀態與 dx/dy 同時傳送給 PID 與繪圖接收端。
    封包格式：status,dx,dy
    status = 1：偵測到目標
    status = 0：未偵測到目標
    """

    status = 1 if detected else 0

    # Convert to the pixel scale expected by the PID receiver
    send_dx = int(round(dx * UDP_ERROR_SCALE))
    send_dy = int(round(dy * UDP_ERROR_SCALE))
    message = f"{status},{send_dx},{send_dy}"
    data = message.encode("utf-8")

    # 傳送給原本的 HSV / PID 接收程式
    try:
        sent_pid = sock.sendto(data, (UDP_IP, UDP_PORT))

        if sent_pid != len(data):
            print("警告：PID UDP 封包未完整送出")

    except OSError as e:
        print(f"PID UDP 傳送失敗 ({UDP_IP}:{UDP_PORT})：{e}")

    # 同步傳送給繪圖程式
    try:
        sent_plot = sock.sendto(data, (PLOT_IP, PLOT_PORT))

        if sent_plot != len(data):
            print("警告：繪圖 UDP 封包未完整送出")

        # 第一次傳送時顯示，之後每 30 個封包顯示一次
        send_error.packet_count = getattr(
            send_error, "packet_count", 0
        ) + 1

        if (
            send_error.packet_count == 1
            or send_error.packet_count % 30 == 0
        ):
            print(
                f"[PLOT TX #{send_error.packet_count}] "
                f"{PLOT_IP}:{PLOT_PORT} <- {message}"
            )

    except OSError as e:
        print(f"繪圖 UDP 傳送失敗 ({PLOT_IP}:{PLOT_PORT})：{e}")


def send_mode(sock, mode):
    """Ask the PID program to switch to "AUTO" or "MANUAL"."""

    if not LOCK_STARTS_PID:
        return

    try:
        sock.sendto(f"MODE,{mode}".encode("ascii"), (UDP_IP, UDP_PORT))
        print(f"通知 PID 切換模式：{mode}")
    except OSError as e:
        print(f"PID 模式切換傳送失敗：{e}")


def send_home(sock):
    """Ask the PID program to stop tracking and move pan and tilt home."""

    try:
        sock.sendto(b"MODE,HOME", (UDP_IP, UDP_PORT))
        print("錄影已停止：解除自動追蹤，Pan、Tilt 回到 Home")
    except OSError as e:
        print(f"PID 回到 Home 傳送失敗：{e}")


def toggle_pid(sock):
    """Ask the PID program to switch automatic tracking on or off."""

    # That program knows the real mode, which the keyboard can change too
    try:
        sock.sendto(b"MODE,TOGGLE", (UDP_IP, UDP_PORT))
    except OSError as e:
        print(f"PID 模式切換傳送失敗：{e}")


def open_command_socket():
    """Listen for messages of the PID program; None when not possible."""

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", COMMAND_PORT))
    except OSError as e:
        sock.close()
        print(f"UDP {COMMAND_PORT} 無法使用，I 鍵與 A 標示沒有作用：{e}")
        return None
    sock.setblocking(False)
    return sock


class PidLink:
    """Messages of the PID program: the I key and whether AUTO is on."""

    def __init__(self):
        self.sock = open_command_socket()
        self.auto_until = 0.0       # AUTO is shown until this time

    @property
    def auto(self):
        """True while the PID program reports automatic tracking."""
        return time.monotonic() < self.auto_until

    def poll(self):
        """Read all messages; return True when the I key was pressed."""

        toggled = False
        while self.sock is not None:
            try:
                data, _ = self.sock.recvfrom(64)
            except OSError:         # Nothing more to read
                break
            if data == b"OVERLAY,TOGGLE":
                toggled = not toggled
            elif data == b"PID,AUTO":
                # Times out if the PID program stops without saying so
                self.auto_until = time.monotonic() + PID_REPORT_SECONDS
            elif data == b"PID,MANUAL":
                self.auto_until = 0.0
        return toggled

    def close(self):
        if self.sock is not None:
            self.sock.close()


# =========================================================
# Gemini 2 RGB 攝影機
# =========================================================

def find_camera_id(name):
    """Return the DirectShow index of the named camera, or None."""

    if FilterGraph is None:
        print(f"未安裝 pygrabber，改用固定的攝影機 ID={CAMERA_ID}")
        return CAMERA_ID

    devices = FilterGraph().get_input_devices()

    print("\n========== VIDEO DEVICES ==========")
    for camera_id, device_name in enumerate(devices):
        print(f"ID: {camera_id} | Name: {device_name}")

    for camera_id, device_name in enumerate(devices):
        if device_name.strip() == name:
            return camera_id

    return None


def get_fourcc(cap):
    """Return the active pixel format as text."""

    value = int(cap.get(cv2.CAP_PROP_FOURCC))
    return "".join(chr((value >> (8 * i)) & 0xFF) for i in range(4))


def open_camera(width=CAPTURE_WIDTH, height=CAPTURE_HEIGHT, fps=CAMERA_FPS):
    """Open the Gemini 2 RGB camera; return None on failure."""

    camera_id = find_camera_id(CAMERA_NAME)

    if camera_id is None:
        print(f"找不到攝影機：{CAMERA_NAME}，請檢查 USB 連線。")
        return None

    # pygrabber indices match the DirectShow backend only
    cap = cv2.VideoCapture(camera_id, cv2.CAP_DSHOW)

    if not cap.isOpened():
        cap.release()
        print(f"無法開啟攝影機：{CAMERA_NAME} (ID={camera_id})")
        print("請確認沒有其他程式正在使用攝影機。")
        return None

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*CAMERA_FOURCC))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # Reduce latency if supported

    # Read back what the driver actually applied
    actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    driver_fps = cap.get(cv2.CAP_PROP_FPS)
    fourcc = get_fourcc(cap)

    print("\n========== CAMERA ==========")
    print(f"Camera       : {CAMERA_NAME} (ID={camera_id})")
    print(f"Resolution   : {actual_width}x{actual_height}")
    print(f"FOURCC       : {fourcc}")
    print(f"Driver FPS   : {driver_fps:.2f}")
    print("============================")

    if (
        (actual_width, actual_height) != (width, height)
        or fourcc != CAMERA_FOURCC
        or abs(driver_fps - fps) > 1
    ):
        print("警告：攝影機實際設定與要求不同。")

    return cap


def reopen_camera():
    """Restart a stalled camera; return None on failure."""

    # Reopening at the same size may stay stalled; switching the size resets it
    if RECORD_HIGH_RES:
        cap = open_camera(640, 480, 60)
        if cap is None:
            return None
        cap.read()
        cap.release()

    return open_camera()


class CameraReader:
    """Read the camera in the background and keep only the newest image."""

    def __init__(self, cap):
        self.cap = cap
        self.cond = threading.Condition()
        self.frame = None
        self.stalled = False
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        first = True
        while self.running:
            start = time.perf_counter()
            ok, frame = self.cap.read()
            # DirectShow returns the old image after a timeout, so check the
            # time too. The first read is slow because the camera is starting.
            late = time.perf_counter() - start > STALL_SECONDS and not first
            first = False

            with self.cond:
                if not ok or late:
                    self.stalled = True
                    self.frame = None
                    self.cond.notify_all()
                    return
                self.frame = frame
                self.cond.notify_all()

    def read(self):
        """Wait for a new image; return None when there is none in time."""
        with self.cond:
            self.cond.wait_for(
                lambda: self.frame is not None or self.stalled, STALL_SECONDS)
            frame, self.frame = self.frame, None
            return frame

    def close(self):
        self.running = False
        self.thread.join(5)
        self.cap.release()


# =========================================================
# YOLO 人物偵測
# =========================================================

class PersonDetector:

    def __init__(self):
        self.model = YOLO(str(MODEL_PATH))
        # The first calls are slow, so run them before tracking starts
        blank = np.zeros((FRAME_HEIGHT, FRAME_WIDTH, 3), np.uint8)
        for _ in range(5):
            self.detect(blank)

    def detect(self, frame):
        """Return an Nx5 array of people: x1, y1, x2, y2, confidence."""
        result = self.model.predict(
            frame, imgsz=IMAGE_SIZE, conf=TRACK_CONF, classes=[PERSON_CLASS],
            device=DEVICE, verbose=False)[0]
        return result.boxes.data[:, :5].cpu().numpy()


def create_detector():
    """Load YOLO on the GPU; return None on failure."""

    if not torch.cuda.is_available():
        print("目前的 Python 無法使用 CUDA（PyTorch 可能是 CPU 版）。")
        print("請用 run.bat 啟動 yolo_cuda128 環境後再執行。")
        return None

    if not MODEL_PATH.is_file():
        print(f"找不到模型檔：{MODEL_PATH}")
        return None

    print(f"載入 {MODEL_PATH.name}，GPU：{torch.cuda.get_device_name(0)}")
    return PersonDetector()


# =========================================================
# 單一人物追蹤器
# =========================================================

class PersonTracker:

    def __init__(self):
        self.auto = AUTO_SELECT     # May lock a person without being asked
        self.start_pid = False      # The user asked to lock: start the motors
        self.unlock()

    def release(self):
        """Forget the person and lock nobody until the user asks again."""
        self.unlock()
        self.auto = False
        self.start_pid = False

    def unlock(self):
        """Forget the current person."""
        self.box = None             # x1, y1, x2, y2
        self.conf = 0.0
        self.vel = np.zeros(2)
        self.missed = 0
        self.last_seen = 0.0

    @property
    def locked(self):
        return self.box is not None

    @staticmethod
    def center(box):
        return np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])

    @staticmethod
    def area(box):
        return max(1.0, float((box[2] - box[0]) * (box[3] - box[1])))

    @property
    def aim(self):
        """Point that the gimbal should center on."""
        x1, y1, x2, y2 = self.box
        return (float(x1 + x2) / 2, float(y1 + (y2 - y1) * AIM_Y))

    def lock(self, person, now):
        self.unlock()
        self.box = person[:4].copy()
        self.conf = float(person[4])
        self.last_seen = now
        self.auto = AUTO_SELECT     # Back to normal after a release

    def select(self, people, x, y, now):
        """Lock the person under the mouse; return True on success."""

        hits = [p for p in people if p[0] <= x <= p[2] and p[1] <= y <= p[3]]

        if not hits:
            print("點選的位置沒有偵測到人物。")
            return False

        # The smallest box is normally the one the user means
        self.lock(min(hits, key=self.area), now)
        self.start_pid = True
        return True

    def match(self, people):
        """Return the detection that best continues the locked person."""

        center = self.center(self.box) + self.vel
        size = max(self.box[2] - self.box[0], self.box[3] - self.box[1])
        radius = (max(GATE_MIN, GATE_SCALE * size)
                  + GATE_GROWTH * min(self.missed, GATE_GROWTH_FRAMES))

        best = None
        best_score = -math.inf

        for person in people:
            distance = float(np.linalg.norm(self.center(person) - center))
            ratio = abs(math.log(self.area(person) / self.area(self.box)))

            if distance > radius or ratio > math.log(MAX_SIZE_RATIO):
                continue

            # Prefer the nearest person with a similar size
            score = -distance / radius - 0.5 * ratio
            if score > best_score:
                best_score = score
                best = person

        return best

    def update(self, people, now):
        """Follow the locked person; return True while the target is valid."""

        if not self.locked:
            candidates = [p for p in people if p[4] >= ACQUIRE_CONF]
            if not self.auto or not candidates:
                return False
            self.lock(max(candidates, key=self.area), now)
            return True

        person = self.match(people)

        if person is None:
            self.missed += 1
            self.vel *= 0.5
            if now - self.last_seen > LOST_SECONDS:
                self.unlock()
                return False
            # Brief dropout: keep the last error instead of stopping the motor
            return self.missed <= HOLD_FRAMES

        if self.missed == 0:
            step = self.center(person) - self.center(self.box)
            self.vel = 0.5 * self.vel + 0.5 * step
        else:
            self.vel = np.zeros(2)

        self.box = person[:4].copy()
        self.conf = float(person[4])
        self.missed = 0
        self.last_seen = now
        return True


# =========================================================
# 滑鼠點選
# =========================================================

click = None


def on_mouse(event, x, y, flags, param):
    global click
    if event == cv2.EVENT_LBUTTONDOWN:
        click = (x, y)


# =========================================================
# 畫面資訊
# =========================================================

def draw_overlay(frame, people, tracker, detected, dx, dy, fps, process_ms,
                 gesture_text, gesture_active, show_info):
    """Draw boxes and text; works on the small and the full-size image.

    show_info: False draws only the red gesture border
    """

    height, width = frame.shape[:2]
    center = (width // 2, height // 2)
    scale = width / FRAME_WIDTH     # Positions are in small-image pixels

    def px(value):
        return max(1, int(round(value * scale)))

    def corners(box):
        x1, y1, x2, y2 = (box[:4] * scale).astype(int).tolist()
        return (x1, y1), (x2, y2)

    def text(message, row):
        cv2.putText(frame, message, (px(10), px(30 * row)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6 * scale, TEXT_COLOR, px(2))

    # Always visible while a gesture is seen
    if gesture_active:
        cv2.rectangle(frame, (0, 0), (width - 1, height - 1),
                      (0, 0, 255), px(16))

    if not show_info:
        return

    cv2.drawMarker(frame, center, (255, 255, 0), cv2.MARKER_CROSS,
                   px(30), px(2))

    # Everyone in grey, the locked person in red
    for person in people:
        cv2.rectangle(frame, *corners(person), (160, 160, 160), px(1))

    if detected:
        target = tuple(int(round(v * scale)) for v in tracker.aim)
        cv2.rectangle(frame, *corners(tracker.box), (0, 0, 255), px(2))
        cv2.circle(frame, target, px(6), (0, 255, 0), -1)
        cv2.line(frame, center, target, (255, 0, 255), px(2))
        text("HOLD" if tracker.missed else "PERSON LOCKED", 1)
        text(f"dx={dx:.1f}, dy={dy:.1f}  Conf={tracker.conf:.2f}", 2)
    elif tracker.locked:
        text("PERSON LOST", 1)
    elif tracker.auto:
        text("SEARCHING FOR A PERSON", 1)
    else:
        text("UNLOCKED - CLICK A PERSON", 1)

    text(f"FPS: {fps:.1f}  Process: {process_ms:.1f} ms  "
         f"People: {len(people)}", 3)

    # Row 4 is the web address in the Video window
    if gesture_text:
        text(gesture_text, 5)


def draw_status(frame, recording, auto):
    """Red dot while recording, "A" while the PID tracks.

    Only for the Video window: never recorded, not switched by the I key.
    """

    width = frame.shape[1]
    red = (0, 0, 255)               # Same color for both marks

    if recording:
        cv2.circle(frame, (width - 30, 30), 12, red, -1)
    if auto:
        cv2.putText(frame, "A", (width - 80, 42),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1, red, 3)


# =========================================================
# 網頁操作
# =========================================================

def apply_web_command(command, tracker, people, now):
    """Run a lock / unlock request from the web page; return a message."""

    action, point = command

    if action == "unlock":
        tracker.release()
        return "已解除鎖定"

    if point is None:
        # update() locks the largest person as soon as one is visible
        tracker.auto = True
        tracker.start_pid = True
        return "已鎖定" if tracker.locked else ""

    if tracker.select(people, point[0] * FRAME_WIDTH,
                      point[1] * FRAME_HEIGHT, now):
        return "已鎖定點選的人物"
    return "點選的位置沒有人物"


# =========================================================
# 主程式
# =========================================================

def main():
    global click

    # Recording is started on the web page, so it is needed for sound too
    microphone = choose_microphone() if WEB_ENABLED else None

    # Load the model first, so the camera is not left waiting
    detector = create_detector()

    if detector is None:
        return

    cap = open_camera()

    if cap is None:
        return

    reader = CameraReader(cap)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pid_link = PidLink()
    tracker = PersonTracker()
    monitor = WebMonitor(WEB_HOST, WEB_PORT, microphone=microphone)

    gesture = None

    if WEB_ENABLED and monitor.start():
        gesture = create_gesture_control(
            monitor.recorder, lambda: toggle_pid(sock))

    cv2.namedWindow("Video", cv2.WINDOW_NORMAL)
    cv2.setMouseCallback("Video", on_mouse)

    print("\n滑鼠左鍵：點選人物；R：重新選擇目標；Q：離開")
    print(f"UDP 傳送目標：{UDP_IP}:{UDP_PORT}，誤差縮放 x{UDP_ERROR_SCALE:.3f}")

    fps = process_ms = 0.0
    frames = 0
    process_total = 0.0
    fps_start = time.perf_counter()
    web_message = ""
    web_message_until = 0.0
    next_show = 0.0
    address = ""
    next_address = 0.0
    was_recording = False

    try:
        while True:
            frame = reader.read()

            if frame is None:
                # Stop the motors first: the last error is no longer valid
                send_error(sock, 0, 0, False)

                if reader.stalled:
                    print("攝影機停止送出影像，重新開啟中...")
                    reader.close()
                    cap = reopen_camera()
                    while cap is None:
                        send_error(sock, 0, 0, False)
                        if cv2.waitKey(1000) & 0xFF == ord("q"):
                            return
                        cap = reopen_camera()
                    reader = CameraReader(cap)

                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                continue

            start = time.perf_counter()  # Excludes camera waiting time

            if MIRROR_IMAGE:
                frame = cv2.flip(frame, 1)

            # Keep the full-size image for recording
            record_frame = frame if RECORD_HIGH_RES else None

            if frame.shape[:2] != (FRAME_HEIGHT, FRAME_WIDTH):
                frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT),
                                   interpolation=cv2.INTER_AREA)
            elif RECORD_HIGH_RES:
                frame = frame.copy()    # Keep the two images separate

            people = detector.detect(frame)
            now = time.perf_counter()

            if click is not None:
                tracker.select(people, *click, now)
                click = None

            command = monitor.take_command()
            if command is not None:
                web_message = apply_web_command(command, tracker, people, now)
                web_message_until = now + 3
                if command[0] == "unlock":
                    send_mode(sock, "MANUAL")
            elif now > web_message_until:
                web_message = ""

            # Any stop: gesture, web page, time limit or full disk.
            # A start that failed has no start time and does not count.
            recording = monitor.recorder.recording
            if (was_recording and not recording and HOME_AFTER_RECORDING
                    and monitor.recorder.started is not None):
                send_home(sock)
            was_recording = recording

            detected = tracker.update(people, now)
            dx = dy = 0.0

            if detected:
                aim_x, aim_y = tracker.aim
                dx = aim_x - FRAME_WIDTH / 2
                dy = aim_y - FRAME_HEIGHT / 2

            # Undo the mirror for UDP, so the pan motor direction is unchanged
            send_error(sock, -dx if MIRROR_IMAGE else dx, dy, detected)

            # After the error packet, so the PID starts with fresh data.
            # Automatic selection alone never starts the motors.
            if tracker.start_pid and detected:
                tracker.start_pid = False
                send_mode(sock, "AUTO")

            process_total += time.perf_counter() - start
            frames += 1

            elapsed = time.perf_counter() - fps_start

            if elapsed >= 1.0:
                fps = frames / elapsed
                process_ms = process_total / frames * 1000
                print(f"FPS: {fps:.1f} | 偵測處理: {process_ms:.2f} ms | "
                      f"人數: {len(people)} | 目標: {detected} | "
                      f"dx={dx:.1f}, dy={dy:.1f}")
                frames = 0
                process_total = 0.0
                fps_start = time.perf_counter()

            # Before drawing, so the boxes do not cover the hands
            if gesture is not None:
                image = frame if record_frame is None else record_frame
                gesture.submit(image, tracker.box if detected else None,
                               image.shape[1] / FRAME_WIDTH)

            # Switched by the I key of the PID program or by the web page
            if pid_link.poll():
                monitor.overlay = not monitor.overlay
                print("偵測資訊：" + ("顯示" if monitor.overlay else "隱藏"))

            info = (people, tracker, detected, dx, dy, fps, process_ms,
                    gesture.text if gesture is not None else "",
                    gesture is not None and gesture.active, monitor.overlay)
            draw_overlay(frame, *info)
            if record_frame is not None and monitor.recorder.recording:
                draw_overlay(record_frame, *info)
            monitor.publish(frame, {
                "fps": round(fps, 1),
                "process_ms": round(process_ms, 1),
                "people": len(people),
                "detected": bool(detected),
                "locked": tracker.locked,
                "auto": tracker.auto,
                "target_message": web_message,
                "conf": round(tracker.conf, 2) if detected else None,
                "dx": round(dx, 1) if detected else None,
                "dy": round(dy, 1) if detected else None,
            }, record_frame)

            # waitKey takes several ms, so do not call it for every image
            if now < next_show:
                continue
            next_show = now + 1 / SHOW_FPS

            # On a copy: the web page and the recording use this image too
            frame = frame.copy()
            if monitor.overlay:
                if now >= next_address:     # The IP changes with the network
                    address = monitor.address()
                    next_address = now + 5
                cv2.putText(frame, address, (10, 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, TEXT_COLOR, 2)
            draw_status(frame, monitor.recorder.recording, pid_link.auto)

            cv2.imshow("Video", frame)
            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                break
            if key == ord("r"):
                tracker.unlock()
                tracker.auto = AUTO_SELECT

    finally:
        # No gesture may start the motors while the program is closing
        if gesture is not None:
            gesture.running = False
        # Always tell the PID side that the target is gone
        send_error(sock, 0, 0, False)
        # The motors must not start by themselves when this program restarts
        send_mode(sock, "MANUAL")
        sock.close()
        pid_link.close()
        if gesture is not None:
            gesture.stop()
        monitor.stop()
        reader.close()
        cv2.destroyAllWindows()
        print("YOLO 人物追蹤程式已結束")


if __name__ == "__main__":
    main()
