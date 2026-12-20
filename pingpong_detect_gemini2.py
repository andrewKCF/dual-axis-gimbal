"""
乒乓球辨識與擊球計數（Orbbec Gemini 2 RGB + CUDA）
用 YOLO 或夠大的橘色色塊找到球，再用「橘色 + 軌跡預測」逐格追蹤。
擊球計數有兩種模式，按 J 切換：
  對打：球左右反向一次算一次；相機要固定，並從球桌側面拍攝。
  顛球：球由下落變成上升一次算一次；掉到地板的反彈不算。
手勢（只有用相機時）：手掌全開開始錄影，比讚停止錄影，比「1」切換計數模式。
只顯示辨識結果，不送 UDP，馬達不會動。

用相機： python pingpong_detect_gemini2.py
用影片： python pingpong_detect_gemini2.py 影片檔.mp4
"""

import math
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np
import torch
from ultralytics import YOLO

# Camera code and model path are shared with the person tracking program
import UDP_sender_yolopeople_gemini2_v2 as gemini
from audio_recorder import choose_microphone
from gesture_control import create_gesture_control
from video_recorder import VideoRecorder

# =========================================================
# 基本設定
# =========================================================

# Image used for detection; the ball is too small in a reduced image
FRAME_WIDTH = 1920
FRAME_HEIGHT = 1080
SHOW_WIDTH = 960            # Window size only
SHOW_HEIGHT = 540
SHOW_FPS = 25               # Window refresh rate with the camera
PRINT_STATUS = False        # True: print FPS and state every second

# Shutter time as a power of 2: -9 = 1/512 s. None = automatic.
# A short time keeps a fast ball sharp but needs more light.
EXPOSURE = None

# Gestures are read from one person: the largest, until that person leaves
PERSON_CONF = 0.50
PERSON_SECONDS = 0.3        # Time between two searches for the person

# Ball color (OpenCV scale: H 0-179, S and V 0-255), orange ball.
# S of 110 or less also accepts skin. A click on the ball measures new values.
HSV_LOW = (5, 120, 150)
HSV_HIGH = (16, 255, 255)

# =========================================================
# YOLO 與追蹤設定
# =========================================================

# COCO classes: 32 = sports ball, 49 = orange (a near ball looks like one)
BALL_CLASSES = [32, 49]
YOLO_CONF = 0.10            # Low, because the color is checked as well
SEARCH_SIZE = 1920          # Whole image: 640 cannot see the ball
CHECK_SIZE = 640            # Cut-out around the ball, not reduced

# The tracked spot must still look like a ball from time to time, so an
# orange object in the background is not followed forever
CHECK_SECONDS = 0.5
RECHECK_SECONDS = 0.05      # After a failed check, and after a sudden jump
MAX_FAILED_CHECKS = 3       # In a row; then the whole image is searched
JUMP = 40                   # Distance from the prediction that is sudden (px)

# YOLO misses a ball held in the hand or in a noisy indoor image. An orange
# spot of this size is taken as the ball without YOLO. Raise it when large
# orange things in the background are followed.
SURE_AREA = 300
SURE_RATIO = 2.5            # Longest side / shortest side of such a spot
MOVED = 10                  # A spot that moved this far is no background (px)

MIN_AREA = 50               # Orange spot size (px)
MAX_AREA = 20000
MAX_AREA_RATIO = 5          # Largest size change between two images

GATE_MIN = 130              # Search radius around the predicted position (px)
GATE_SPEED = 2.5            # ...or this many times the last step: hits turn it
GATE_GROWTH = 60            # Extra radius for each missed image (px)
MAX_MISSED = 5              # Then search the whole image with YOLO again

TRAIL_LENGTH = 30           # Points of the drawn path

# =========================================================
# 擊球計數設定
# =========================================================

# "RALLY" : a hit turns the ball left-right; a bounce on the table does not
# "JUGGLE": a hit turns the falling ball upward
START_MODE = "RALLY"        # The J key switches

# Speeds and distances are in pixels, so they depend on the camera distance.
HIT_TRAVEL = 80             # Way back after the turn that proves a hit (px)
HIT_POINTS = 3              # Positions needed on the way back
HIT_MIN_SPEED = 400         # Slower ball after the turn: net, hand... (px/s)
HIT_MIN_GAP = 0.25          # Shortest time between two hits (s)
STEP_MIN_SPEED = 100        # Ignore positions that stand still (px/s)...
STEP_MAX_SPEED = 5000       # ...or jump: not the ball (px/s)
RALLY_TIMEOUT = 2.0         # No hit for this long ends the rally (s)
COUNT_SERVE = False         # True: add 1 for the serve of every rally
# Juggling: a turn this far below the last hits is the floor, not the racket.
# Nothing is counted again until the ball has stopped bouncing for a while.
DROP_DISTANCE = 300         # (px)
DROP_PAUSE = 1.0            # (s)
HIT_FLASH = 0.3             # Show the mark of a new hit this long (s)


# =========================================================
# 辨識
# =========================================================

def in_color(image, low, high):
    """Return the mask of ball-colored pixels."""
    return cv2.inRange(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), low, high)


def find_spots(mask, x0=0, y0=0):
    """Return the orange spots as (x, y, width, height, area)."""

    count, _, stats, centers = cv2.connectedComponentsWithStats(mask)
    return [
        (centers[i][0] + x0, centers[i][1] + y0,
         int(stats[i][2]), int(stats[i][3]), int(stats[i][4]))
        for i in range(1, count) if MIN_AREA <= stats[i][4] <= MAX_AREA
    ]


def cut(image, x, y, radius):
    """Cut a square around a point; return it with its top-left corner."""

    height, width = image.shape[:2]
    x0, x1 = (int(np.clip(v, 0, width)) for v in (x - radius, x + radius))
    y0, y1 = (int(np.clip(v, 0, height)) for v in (y - radius, y + radius))
    return image[y0:y1, x0:x1], x0, y0


def is_sure(spot):
    """True when the spot is large and round enough to be the ball."""
    width, height, area = spot[2:]
    return (area >= SURE_AREA
            and max(width, height) <= SURE_RATIO * min(width, height))


class BallDetector:
    """YOLO, used to find the ball and to check the tracked spot."""

    def __init__(self):
        self.model = YOLO(str(gemini.MODEL_PATH))
        # The first calls are slow, so run them before tracking starts
        for _ in range(3):
            self.detect(np.zeros((FRAME_HEIGHT, FRAME_WIDTH, 3), np.uint8),
                        SEARCH_SIZE)
            self.detect(np.zeros((CHECK_SIZE, CHECK_SIZE, 3), np.uint8),
                        CHECK_SIZE)

    def detect(self, image, size):
        """Return balls as x1, y1, x2, y2, confidence; best first."""
        result = self.model.predict(
            image, imgsz=size, conf=YOLO_CONF, classes=BALL_CLASSES,
            device=gemini.DEVICE, verbose=False)[0]
        balls = result.boxes.data[:, :5].cpu().numpy()
        return balls[np.argsort(-balls[:, 4])]


class PersonFinder:
    """Find the person whose hands give the commands."""

    def __init__(self, model):
        self.model = model
        self.box = None             # x1, y1, x2, y2 in the full-size image
        self.next_time = 0.0

    def update(self, frame):
        """Search now and then only, so the ball tracking stays fast."""

        now = time.perf_counter()
        if now < self.next_time:
            return self.box
        self.next_time = now + PERSON_SECONDS

        small = cv2.resize(frame, (SHOW_WIDTH, SHOW_HEIGHT),
                           interpolation=cv2.INTER_AREA)
        result = self.model.predict(
            small, imgsz=640, conf=PERSON_CONF, classes=[gemini.PERSON_CLASS],
            device=gemini.DEVICE, verbose=False)[0]
        people = result.boxes.xyxy.cpu().numpy() * (FRAME_WIDTH / SHOW_WIDTH)

        if not len(people):
            self.box = None
            return None

        # Stay with the same person: the one that overlaps the last box
        if self.box is not None:
            overlap = [self.overlap(p, self.box) for p in people]
            if max(overlap) > 0.3:
                self.box = people[int(np.argmax(overlap))]
                return self.box

        self.box = max(people, key=lambda p: (p[2] - p[0]) * (p[3] - p[1]))
        return self.box

    @staticmethod
    def overlap(a, b):
        """Shared area divided by the total area of two boxes."""
        width = min(a[2], b[2]) - max(a[0], b[0])
        height = min(a[3], b[3]) - max(a[1], b[1])
        if width <= 0 or height <= 0:
            return 0.0
        shared = width * height
        return float(shared / ((a[2] - a[0]) * (a[3] - a[1])
                               + (b[2] - b[0]) * (b[3] - b[1]) - shared))


class BallTracker:
    """Find the ball with YOLO, then follow it by color."""

    def __init__(self, detector):
        self.detector = detector
        self.low = HSV_LOW
        self.high = HSV_HIGH
        self.trail = deque(maxlen=TRAIL_LENGTH)
        self.unlock()

    def unlock(self):
        """Forget the ball; the next image is searched with YOLO."""
        self.spot = None            # x, y, width, height, area
        self.vel = np.zeros(2)      # px per second
        self.seen = 0.0             # Time of the last position
        self.missed = 0
        self.failed_checks = 0
        self.next_check = 0.0
        self.check_place = None     # Place at the last check; None = jumped
        self.state = "SEARCHING"
        self.trail.clear()

    def lock(self, spot, now):
        self.unlock()
        self.spot = spot
        self.seen = now
        self.next_check = now + CHECK_SECONDS
        self.state = "TRACKING"
        self.trail.append(spot[:2])

    def update(self, frame, now):
        """Return the ball as (x, y, width, height, area), or None."""

        if self.spot is None:
            return self.search(frame, now)

        spot = self.follow(frame, now)

        if spot is None:
            self.missed += 1
            self.state = "LOST"
            if self.missed > MAX_MISSED:
                self.unlock()
            return None

        if now >= self.next_check:
            if not self.check(frame):
                self.unlock()
                return None
            self.next_check = now + (
                RECHECK_SECONDS if self.failed_checks else CHECK_SECONDS)
        return spot

    def search(self, frame, now):
        """Look for the ball in the whole image."""

        self.state = "SEARCHING"
        balls = self.detector.detect(frame, SEARCH_SIZE)

        for x1, y1, x2, y2, _ in balls:
            x, y = (x1 + x2) / 2, (y1 + y2) / 2
            radius = max(x2 - x1, y2 - y1) / 2 + 4
            part, x0, y0 = cut(frame, x, y, radius)
            spots = find_spots(in_color(part, self.low, self.high), x0, y0)
            if spots:
                self.lock(max(spots, key=lambda s: s[4]), now)
                return self.spot

        # Color alone, when YOLO does not know the ball
        spots = [s for s in find_spots(in_color(frame, self.low, self.high))
                 if is_sure(s)]
        if spots:
            self.lock(max(spots, key=lambda s: s[4]), now)
            return self.spot

        if len(balls):
            # Seen by YOLO, but the color range does not fit this ball
            x1, y1, x2, y2, _ = balls[0]
            self.state = "WRONG COLOR - CLICK THE BALL"
            return ((x1 + x2) / 2, (y1 + y2) / 2, int(x2 - x1),
                    int(y2 - y1), int((x2 - x1) * (y2 - y1)))
        return None

    def follow(self, frame, now):
        """Find the orange spot nearest to the predicted position."""

        dt = max(now - self.seen, 1e-3)
        step = self.vel * dt
        px, py = np.array(self.spot[:2]) + step
        radius = (max(GATE_MIN, 2 * max(self.spot[2:4]),
                      GATE_SPEED * float(np.linalg.norm(step)))
                  + GATE_GROWTH * self.missed)

        part, x0, y0 = cut(frame, px, py, radius)
        if part.size == 0:          # The ball left the image
            return None

        spots = [
            s for s in find_spots(in_color(part, self.low, self.high), x0, y0)
            if abs(math.log(s[4] / self.spot[4])) < math.log(MAX_AREA_RATIO)
        ]
        if not spots:
            return None

        spot = min(spots, key=lambda s: math.hypot(s[0] - px, s[1] - py))
        # A hit, a bounce, or another orange object: ask YOLO right away
        if math.hypot(spot[0] - px, spot[1] - py) > JUMP and len(self.trail) > 1:
            self.next_check = now
            self.check_place = None
        self.vel = (np.array(spot[:2]) - self.spot[:2]) / dt
        self.spot = spot
        self.seen = now
        self.missed = 0
        self.state = "TRACKING"
        self.trail.append(spot[:2])
        return spot

    def check(self, frame):
        """Is the spot still the ball? False after too many failures."""

        x, y = self.spot[:2]
        place, self.check_place = self.check_place, (x, y)
        moved = (place is not None
                 and math.hypot(x - place[0], y - place[1]) > MOVED)

        if moved or is_sure(self.spot):
            self.failed_checks = 0
            return True

        # Keep the cut-out inside the image, so its size is always the same
        half = CHECK_SIZE / 2
        cx = float(np.clip(x, half, frame.shape[1] - half))
        cy = float(np.clip(y, half, frame.shape[0] - half))
        part, x0, y0 = cut(frame, cx, cy, half)

        margin = 10
        found = any(
            b[0] - margin <= x - x0 <= b[2] + margin
            and b[1] - margin <= y - y0 <= b[3] + margin
            for b in self.detector.detect(part.copy(), CHECK_SIZE))

        self.failed_checks = 0 if found else self.failed_checks + 1
        return self.failed_checks < MAX_FAILED_CHECKS

    def learn_color(self, frame, x, y):
        """Measure the ball color around a clicked point."""

        part, _, _ = cut(frame, x, y, 5)
        if part.size == 0:
            return
        h, s, v = np.median(
            cv2.cvtColor(part, cv2.COLOR_BGR2HSV).reshape(-1, 3), axis=0)

        if s < 80:
            print("點選的位置顏色太淡，無法用顏色追蹤，請點在球的中央。")
            return

        self.low = (int(max(0, h - 7)), int(max(60, s - 25)),
                    int(max(60, v - 90)))
        self.high = (int(min(179, h + 5)), 255, 255)
        self.unlock()
        print(f"新的球色範圍：HSV_LOW = {self.low}  HSV_HIGH = {self.high}")

    def reset_color(self):
        self.low, self.high = HSV_LOW, HSV_HIGH
        self.unlock()
        print("球色範圍恢復為預設值")


# =========================================================
# 擊球計數
# =========================================================

class HitCounter:
    """Count hits from the turns of the ball, see START_MODE."""

    def __init__(self, mode=START_MODE):
        self.set_mode(mode)

    def set_mode(self, mode):
        """Change the mode and start counting from 0."""
        self.mode = mode
        self.axis = 2 if mode == "JUGGLE" else 1    # Of (time, x, y)
        self.reset()

    def reset(self):
        self.left = self.right = self.serves = self.juggles = 0
        self.dropped_until = 0.0    # Juggling: the ball is on the floor
        self.rally = 0              # Hits of the running rally
        self.best = 0
        self.rallies = []           # Hits of every finished rally
        self.last_hit = None        # time, x, y, side
        self.previous = None        # Last position, good or not
        self.restart()

    def restart(self):
        """Forget the path, keep the counts."""
        # 1 = moving right (juggling: down), -1 = left (up), 0 = unknown
        self.direction = 0
        self.turn = None            # Farthest position: time, x, y
        self.back = 0               # Positions seen on the way back

    @property
    def total(self):
        return self.left + self.right + self.serves + self.juggles

    def update(self, ball, now):
        """Add the ball of one image (or None); return True on a new hit."""

        if self.rally and now - self.last_hit[0] > RALLY_TIMEOUT:
            self.end_rally()

        if ball is None:
            return False

        x, y = float(ball[0]), float(ball[1])
        previous, self.previous = self.previous, (now, x, y)
        if previous is None or now <= previous[0]:
            return False

        # A wrong spot in the background jumps there and then stands still
        speed = math.hypot(x - previous[1], y - previous[2]) / (
            now - previous[0])
        if not STEP_MIN_SPEED <= speed <= STEP_MAX_SPEED:
            return False

        if self.turn is None:
            self.turn = (now, x, y)
            return False

        way = (now, x, y)[self.axis] - self.turn[self.axis]

        if self.direction == 0:
            if abs(way) > HIT_TRAVEL:
                self.direction = 1 if way > 0 else -1
                self.turn = (now, x, y)
            return False

        if way * self.direction >= 0:       # Still the same direction
            self.turn = (now, x, y)
            self.back = 0
            return False

        self.back += 1
        if self.back < HIT_POINTS or abs(way) <= HIT_TRAVEL:
            return False

        # The ball has turned: the farthest position is where it was hit
        hit = (*self.turn, "R" if self.direction > 0 else "L")
        falling = self.direction > 0
        fast = abs(way) / (now - self.turn[0]) >= HIT_MIN_SPEED
        self.direction = -self.direction
        self.turn = (now, x, y)
        self.back = 0

        if not fast or (self.last_hit is not None
                        and hit[0] - self.last_hit[0] < HIT_MIN_GAP):
            return False

        if self.mode == "JUGGLE" and (not falling or self.on_floor(hit, now)):
            return False

        self.add(hit)
        return True

    def on_floor(self, hit, now):
        """Juggling: True when the ball bounced on the floor."""

        dropped = now < self.dropped_until or (
            self.rally and hit[2] - self.last_hit[2] > DROP_DISTANCE)
        if dropped:
            self.dropped_until = now + DROP_PAUSE
            self.end_rally()
        return dropped

    def add(self, hit):
        if self.mode == "JUGGLE":
            self.juggles += 1
        elif self.rally == 0 and COUNT_SERVE:
            self.serves += 1
            self.rally += 1
        if self.mode == "JUGGLE":
            pass                    # No sides
        elif hit[3] == "L":
            self.left += 1
        else:
            self.right += 1
        self.rally += 1
        self.best = max(self.best, self.rally)
        self.last_hit = hit

    def end_rally(self):
        """Close the running rally and wait for the next one."""
        if self.rally:
            self.rallies.append(self.rally)
            print(f"第 {len(self.rallies)} 回合結束：{self.rally} 次擊球")
        self.rally = 0
        self.restart()

    def summary(self):
        self.end_rally()
        print("\n========== 擊球統計 ==========")
        if self.mode == "JUGGLE":
            print(f"總顛球數：{self.total}")
        else:
            print(f"總擊球數：{self.total}（左 {self.left}，右 {self.right}"
                  + (f"，發球 {self.serves}" if COUNT_SERVE else "") + "）")
        print(f"回合數  ：{len(self.rallies)}，最長 {self.best} 次")
        print("==============================")


# =========================================================
# 影像來源
# =========================================================

class CameraSource:
    """Newest image of the Gemini 2; restarts a stalled camera."""

    def __init__(self):
        self.reader = None
        self.start(gemini.open_camera(FRAME_WIDTH, FRAME_HEIGHT, 60))

    def start(self, cap):
        if cap is None:
            return
        if EXPOSURE is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)   # Manual (DirectShow)
            cap.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE)
            print(f"曝光設定值：{cap.get(cv2.CAP_PROP_EXPOSURE)}")
        self.reader = gemini.CameraReader(cap)

    @property
    def ready(self):
        return self.reader is not None

    def read(self):
        """Return (image, time); the image is None when there is no new one."""

        if self.reader is None:
            time.sleep(0.5)
            self.start(gemini.reopen_camera())
            return None, 0.0

        frame = self.reader.read()
        if frame is None and self.reader.stalled:
            print("攝影機停止送出影像，重新開啟中...")
            self.close()
        return frame, time.perf_counter()

    def close(self):
        if self.reader is not None:
            self.reader.close()
            self.reader = None


class VideoSource:
    """Every image of a video file, not faster than its real speed."""

    def __init__(self, path):
        self.cap = cv2.VideoCapture(path)
        self.fps = self.cap.get(cv2.CAP_PROP_FPS) or 30
        self.count = 0
        self.next_time = 0.0
        self.ended = False

    @property
    def ready(self):
        return self.cap.isOpened()

    def read(self):
        time.sleep(max(0.0, self.next_time - time.perf_counter()))
        self.next_time = time.perf_counter() + 1 / self.fps

        ok, frame = self.cap.read()
        if not ok:
            self.ended = True
            return None, 0.0
        self.count += 1
        # Time inside the video, so a slow computer does not change speeds
        return frame, self.count / self.fps

    def close(self):
        self.cap.release()


# =========================================================
# 畫面資訊
# =========================================================

def draw_person(view, box):
    """Box of the person whose gestures count: window only, never recorded."""

    if box is None:
        return
    scale = view.shape[1] / FRAME_WIDTH
    x1, y1, x2, y2 = (int(v * scale) for v in box[:4])
    cv2.rectangle(view, (x1, y1), (x2, y2), (255, 0, 255), 2)
    cv2.putText(view, "GESTURE", (x1 + 4, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)


def draw(frame, tracker, counter, ball, now, fps, process_ms,
         gesture=None, full_size=False):
    """Return a new image with the result: window size, or full for recording."""

    if full_size:
        view = frame.copy()
    else:
        view = cv2.resize(frame, (SHOW_WIDTH, SHOW_HEIGHT),
                          interpolation=cv2.INTER_AREA)
    height, width = view.shape[:2]
    scale = width / FRAME_WIDTH     # Positions are in full-size pixels

    def px(value):
        """Sizes below are written for the window."""
        return int(round(value * width / SHOW_WIDTH))

    def text(message, x, y, size, color, thickness):
        cv2.putText(view, message, (px(x), px(y)), cv2.FONT_HERSHEY_SIMPLEX,
                    size * width / SHOW_WIDTH, color, px(thickness))

    # Always visible while a gesture is seen
    if gesture is not None and gesture.active:
        cv2.rectangle(view, (0, 0), (width - 1, height - 1),
                      (0, 0, 255), px(16))

    if len(tracker.trail) > 1:
        points = (np.array(tracker.trail) * scale).astype(np.int32)
        cv2.polylines(view, [points], False, (0, 255, 255), px(2))

    lines = [tracker.state]
    if ball is not None:
        x, y, w, h, _ = ball
        center = (int(x * scale), int(y * scale))
        cv2.circle(view, center, int(max(w, h) * scale / 2) + px(6),
                   (0, 0, 255), px(2))
        # Distance from the image center, the value the PID will need later
        lines.append(f"dx={x - FRAME_WIDTH / 2:.0f}, "
                     f"dy={y - FRAME_HEIGHT / 2:.0f}  Size={w}x{h} px  "
                     f"Speed={np.linalg.norm(tracker.vel):.0f} px/s")
    lines.append(f"FPS: {fps:.1f}  Process: {process_ms:.1f} ms")
    if gesture is not None and gesture.text:
        lines.append(gesture.text)

    # Place of the newest hit
    hit = counter.last_hit
    if hit is not None and now - hit[0] < HIT_FLASH:
        cv2.circle(view, (int(hit[1] * scale), int(hit[2] * scale)),
                   px(30), (0, 255, 0), px(4))

    # Counts in the lower left corner, large enough to read from far away
    text(f"HITS {counter.total}", 10, SHOW_HEIGHT - 50, 1.6, (0, 0, 255), 4)
    if counter.mode == "JUGGLE":
        detail = "JUGGLE"
    else:
        detail = f"RALLY  Left {counter.left}  Right {counter.right}"
    text(f"{detail}  Now {counter.rally}  Best {counter.best}",
         10, SHOW_HEIGHT - 15, 0.7, (0, 0, 255), 2)

    cv2.drawMarker(view, (width // 2, height // 2),
                   (255, 255, 0), cv2.MARKER_CROSS, px(30), px(2))
    for row, line in enumerate(lines, 1):
        text(line, 10, 30 * row, 0.6, gemini.TEXT_COLOR, 2)
    return view


# =========================================================
# 主程式
# =========================================================

def main():
    if not torch.cuda.is_available():
        print("目前的 Python 無法使用 CUDA，請先執行 .\\run.bat 啟動環境。")
        return

    path = sys.argv[1] if len(sys.argv) > 1 else None

    # Gestures and recording work with the camera only
    microphone = None if path else choose_microphone()

    # Load the model first, so the camera is not left waiting
    print("載入 YOLO 模型...")
    detector = BallDetector()
    tracker = BallTracker(detector)
    counter = HitCounter()
    source = VideoSource(path) if path else CameraSource()

    if not source.ready:
        if path:
            print(f"無法開啟影片：{path}")
        return

    newest = [None]                 # Image for the recording
    recorder = VideoRecorder(lambda: newest[0], microphone)
    switch_mode = threading.Event() # Set by the gesture thread
    person = gesture = None
    if not path:
        person = PersonFinder(detector.model)
        gesture = create_gesture_control(
            recorder, switch_mode.set, "RALLY / JUGGLE", "切換對打/顛球計數")

    clicks = []

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            clicks.append((x, y))

    cv2.namedWindow("Ping-pong", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Ping-pong", SHOW_WIDTH, SHOW_HEIGHT)
    cv2.setMouseCallback("Ping-pong", on_mouse)
    print("\n滑鼠左鍵：點選球，重新測量球色；C：恢復預設球色")
    print("J：切換對打 / 顛球計數；Z：擊球數歸零")
    print("R：重新找球；M：顯示或隱藏顏色遮罩；空白鍵：暫停；Q：離開")

    fps = process_ms = 0.0
    frames = found = 0
    process_total = 0.0
    fps_start = time.perf_counter()
    next_show = 0.0
    show_mask = paused = False
    frame = ball = None
    now = 0.0

    try:
        while True:
            if not paused:
                new_frame, new_time = source.read()

                if new_frame is None:
                    if path:
                        print("影片播放結束")
                        break
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
                    continue

                frame, now = new_frame, new_time
                if frame.shape[:2] != (FRAME_HEIGHT, FRAME_WIDTH):
                    frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT),
                                       interpolation=cv2.INTER_AREA)

                start = time.perf_counter()     # Excludes waiting for images
                ball = tracker.update(frame, now)
                counter.update(ball, now)
                process_total += time.perf_counter() - start
                frames += 1
                found += ball is not None

                if gesture is not None:
                    gesture.submit(frame, person.update(frame), 1.0)
                # The result is recorded too, but not the red dot
                newest[0] = draw(
                    frame, tracker, counter, ball, now, fps, process_ms,
                    gesture, full_size=True) if recorder.recording else frame

            elapsed = time.perf_counter() - fps_start
            if elapsed >= 1.0:
                if frames:
                    fps = frames / elapsed
                    process_ms = process_total / frames * 1000
                    if PRINT_STATUS:
                        print(f"FPS: {fps:.1f} | 處理: {process_ms:.1f} ms | "
                              f"有球: {found}/{frames} | {tracker.state} | "
                              f"擊球: {counter.total}")
                frames = found = 0
                process_total = 0.0
                fps_start = time.perf_counter()

            # waitKey takes several ms, so do not call it for every image
            if not paused and time.perf_counter() < next_show:
                continue
            next_show = time.perf_counter() + 1 / SHOW_FPS

            view = draw(frame, tracker, counter, ball, now, fps, process_ms,
                        gesture)
            gemini.draw_status(view, recorder.recording, False)
            if person is not None:
                draw_person(view, person.box)
            cv2.imshow("Ping-pong", view)
            if show_mask:
                mask = in_color(frame, tracker.low, tracker.high)
                cv2.imshow("Mask", cv2.resize(mask, (SHOW_WIDTH, SHOW_HEIGHT)))

            key = cv2.waitKey(20 if paused else 1) & 0xFF

            if clicks:
                x, y = clicks.pop()
                clicks.clear()
                tracker.learn_color(frame, x * FRAME_WIDTH / SHOW_WIDTH,
                                    y * FRAME_HEIGHT / SHOW_HEIGHT)
            if key == ord("q"):
                break
            if key == ord("r"):
                tracker.unlock()
            elif key == ord("j") or switch_mode.is_set():
                switch_mode.clear()
                counter.summary()
                juggle = counter.mode != "JUGGLE"
                counter.set_mode("JUGGLE" if juggle else "RALLY")
                print("計數模式：" + ("顛球" if juggle else "對打")
                      + "，次數從 0 開始")
            elif key == ord("z"):
                counter.reset()
                print("擊球數已歸零")
            elif key == ord("c"):
                tracker.reset_color()
            elif key == ord(" "):
                paused = not paused
            elif key == ord("m"):
                show_mask = not show_mask
                if not show_mask:
                    cv2.destroyWindow("Mask")
    finally:
        if gesture is not None:
            gesture.stop()
        recorder.close()            # Finish the MP4 before the program exits
        source.close()
        cv2.destroyAllWindows()
        counter.summary()
        print("乒乓球辨識程式已結束")


if __name__ == "__main__":
    main()
