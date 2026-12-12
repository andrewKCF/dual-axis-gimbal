import math
import socket
import time

import cv2
import numpy as np
from pygrabber.dshow_graph import FilterGraph

# =========================================================
# 基本設定
# =========================================================

# Select the camera by name: numeric IDs may change after re-plugging
CAMERA_NAME = "Arducam B0495 (USB3 2.3MP)"
FRAME_WIDTH = 960
FRAME_HEIGHT = 600
CAMERA_FOURCC = "YUY2"
CAMERA_FPS = 80

# Mirror the image left-right (display, color selection and detection)
MIRROR_IMAGE = False

UDP_IP = "127.0.0.1"
UDP_PORT = 15005
PLOT_IP = "127.0.0.1"
PLOT_PORT = 15006

# Scale dx/dy to the 320-pixel-wide scale expected by the PID receiver
UDP_ERROR_SCALE = 320 / FRAME_WIDTH

# =========================================================
# 偵測設定
# =========================================================

BLUR_SIZE = 5               # Gaussian blur before HSV, reduces hue noise
OPEN_SIZE = 5               # Removes small specks
CLOSE_SIZE = 9              # Fills small holes

ACQUIRE_AREA = 600          # Minimum area to lock a new target
TRACK_AREA = 250            # Smaller limit once locked (hysteresis)

MIN_SELECT_S = 45           # Below this, hue is unreliable (grey/white/black)
S_FLOOR = 35                # S/V limits never go below these values
V_FLOOR = 25
S_MARGIN = 30
V_MARGIN = 40

ADAPT_ALPHA = 0.10          # S/V adaptation speed per frame
RELAX_S = 0.70              # Looser S limit near the locked target
RELAX_V = 0.40              # Looser V limit, tolerates sudden dimming

GATE_MIN = 70               # Minimum search radius around the prediction (px)
GATE_GROWTH = 8             # Radius growth per missed frame (px)
HOLD_FRAMES = 3             # Keep the last error for brief dropouts (~50 ms)
LOST_FRAMES = 20            # Then search the whole image again (~330 ms)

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


# =========================================================
# Arducam B0495 攝影機
# =========================================================

def find_camera_id(name):
    """Return the DirectShow index of the named camera, or None."""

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


def open_camera():
    """Open the Arducam B0495 camera; return None on failure."""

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
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # Reduce latency if supported

    # Read back what the driver actually applied
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    driver_fps = cap.get(cv2.CAP_PROP_FPS)
    fourcc = get_fourcc(cap)

    print("\n========== CAMERA ==========")
    print(f"Camera       : {CAMERA_NAME} (ID={camera_id})")
    print(f"Resolution   : {width}x{height}")
    print(f"FOURCC       : {fourcc}")
    print(f"Driver FPS   : {driver_fps:.2f}")
    print("============================")

    if (
        (width, height) != (FRAME_WIDTH, FRAME_HEIGHT)
        or fourcc != CAMERA_FOURCC
        or abs(driver_fps - CAMERA_FPS) > 1
    ):
        print("警告：攝影機實際設定與要求不同。")

    return cap


# =========================================================
# HSV 追蹤器
# =========================================================

class HSVTracker:

    def __init__(self):
        self.open_kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (OPEN_SIZE, OPEN_SIZE))
        self.close_kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (CLOSE_SIZE, CLOSE_SIZE))
        self.reset()

    def reset(self):
        """Forget both the color model and the target."""
        self.ready = False
        self.h_center = 0
        self.h_tol = 10
        self.s_min = self.v_min = 0.0
        self.s_limit = self.v_limit = 0.0
        self.unlock()

    def unlock(self):
        """Forget the target but keep the color model."""
        self.locked = False
        self.missed = 0
        self.pos = None
        self.vel = np.zeros(2)
        self.area = 0.0
        self.box = None

    @staticmethod
    def preprocess(frame):
        blurred = cv2.GaussianBlur(frame, (BLUR_SIZE, BLUR_SIZE), 0)
        return cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    @staticmethod
    def hue_distance(hue, center):
        """Circular distance, since OpenCV hue wraps at 180."""
        diff = np.abs(hue.astype(np.int16) - center)
        return np.minimum(diff, 180 - diff)

    # ---------- 選色 ----------

    def select(self, hsv, xa, ya, xb, yb):
        """Build the color model from a dragged box; return True on success."""

        height, width = hsv.shape[:2]
        left, right = sorted((max(0, min(width, xa)), max(0, min(width, xb))))
        top, bottom = sorted((max(0, min(height, ya)), max(0, min(height, yb))))

        if right - left < 5 or bottom - top < 5:
            print("選取區域太小，請重新拖曳選取。")
            return False

        pixels = hsv[top:bottom, left:right].reshape(-1, 3)
        colored = pixels[(pixels[:, 1] >= MIN_SELECT_S)
                         & (pixels[:, 2] >= V_FLOOR)]

        if len(colored) < max(20, 0.2 * len(pixels)):
            print("選取區域顏色太淡或太暗，Hue 不可靠，請改選鮮明的顏色。")
            return False

        # Dominant hue from a smoothed circular histogram, weighted by
        # saturation, so background inside the box has little effect.
        hist = np.bincount(colored[:, 0], weights=colored[:, 1],
                           minlength=180)
        smooth = sum(np.roll(hist, k) for k in range(-4, 5))
        h_center = int(np.argmax(smooth))

        diff = self.hue_distance(colored[:, 0], h_center)
        target = colored[diff <= 15]

        self.reset()
        self.h_center = h_center
        self.h_tol = int(np.clip(
            np.percentile(diff[diff <= 15], 95) + 4, 8, 18))

        # Only lower limits: upper limits would reject bright highlights
        self.s_min = max(S_FLOOR, np.percentile(target[:, 1], 10) - S_MARGIN)
        self.v_min = max(V_FLOOR, np.percentile(target[:, 2], 10) - V_MARGIN)

        # Adaptation can never loosen beyond these, which prevents drift
        self.s_limit = max(S_FLOOR, self.s_min * 0.6)
        self.v_limit = max(V_FLOOR, self.v_min * 0.3)
        self.ready = True

        # Prefer the object the user selected over a larger similar one
        self.locked = True
        self.pos = np.array([(left + right) / 2, (top + bottom) / 2])

        print("\n========== HSV 顏色設定 ==========")
        print(f"H：{self.h_center} ± {self.h_tol}")
        print(f"S 下限：{self.s_min:.0f}，V 下限：{self.v_min:.0f}")
        print("==================================\n")
        return True

    # ---------- 遮罩 ----------

    def color_mask(self, hsv, s_min, v_min):
        low = self.h_center - self.h_tol
        high = self.h_center + self.h_tol

        def in_range(h0, h1):
            return cv2.inRange(hsv, (h0, int(s_min), int(v_min)),
                               (h1, 255, 255))

        # Split the range when it crosses the 0/179 boundary (red)
        if low < 0:
            return in_range(0, high) | in_range(180 + low, 179)
        if high > 179:
            return in_range(low, 179) | in_range(0, high - 180)
        return in_range(low, high)

    def build_mask(self, hsv, center, radius):
        mask = self.color_mask(hsv, self.s_min, self.v_min)

        # Accept weaker pixels only near the locked target
        if center is not None:
            x0 = int(np.clip(center[0] - radius, 0, hsv.shape[1] - 1))
            y0 = int(np.clip(center[1] - radius, 0, hsv.shape[0] - 1))
            x1 = int(np.clip(center[0] + radius, x0 + 1, hsv.shape[1]))
            y1 = int(np.clip(center[1] + radius, y0 + 1, hsv.shape[0]))
            mask[y0:y1, x0:x1] |= self.color_mask(
                hsv[y0:y1, x0:x1],
                max(S_FLOOR, self.s_min * RELAX_S),
                max(V_FLOOR, self.v_min * RELAX_V))

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.open_kernel)
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.close_kernel)

    # ---------- 追蹤 ----------

    def update(self, hsv):
        """Return (mask, detected). Position is in self.pos."""

        if not self.ready:
            return np.zeros(hsv.shape[:2], np.uint8), False

        center = None
        radius = 0.0

        if self.locked:
            center = self.pos + self.vel
            size = max(self.box[2:]) if self.box else 0
            radius = max(GATE_MIN, size) + GATE_GROWTH * self.missed

        mask = self.build_mask(hsv, center, radius)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best = None
        best_score = -math.inf

        for contour in contours:
            area = cv2.contourArea(contour)

            if area < (TRACK_AREA if self.locked else ACQUIRE_AREA):
                continue

            m = cv2.moments(contour)
            pos = np.array([m["m10"] / m["m00"], m["m01"] / m["m00"]])

            if self.locked:
                distance = float(np.linalg.norm(pos - center))
                if distance > radius:
                    continue
                # Prefer the nearest blob with a similar size
                score = -distance / radius
                if self.area > 0:
                    score -= 0.5 * abs(math.log(area / self.area))
            else:
                score = area

            if score > best_score:
                best_score = score
                best = (contour, pos, area)

        if best is None:
            self.missed += 1
            self.vel *= 0.5
            if self.missed > LOST_FRAMES:
                self.unlock()
            # Brief dropout: keep the last error instead of stopping the motor
            hold = self.locked and self.box and self.missed <= HOLD_FRAMES
            return mask, bool(hold)

        contour, pos, area = best

        if self.locked and self.box and self.missed == 0:
            self.vel = 0.5 * self.vel + 0.5 * (pos - self.pos)
        else:
            self.vel = np.zeros(2)

        self.pos = pos
        self.area = area if self.area == 0 else 0.8 * self.area + 0.2 * area
        self.box = cv2.boundingRect(contour)
        self.locked = True
        self.missed = 0
        self.adapt(hsv)
        return mask, True

    def adapt(self, hsv):
        """Slowly follow lighting changes using the middle of the target."""

        x, y, w, h = self.box
        patch = hsv[y + h // 4:y + h - h // 4,
                    x + w // 4:x + w - w // 4].reshape(-1, 3)

        # Check hue only, so pixels below the current S/V limits still count
        good = patch[(self.hue_distance(patch[:, 0], self.h_center)
                      <= self.h_tol)
                     & (patch[:, 1] >= S_FLOOR) & (patch[:, 2] >= V_FLOOR)]

        if len(good) < 30 or len(good) < 0.5 * len(patch):
            return

        s_goal = np.percentile(good[:, 1], 10) - S_MARGIN
        v_goal = np.percentile(good[:, 2], 10) - V_MARGIN
        self.s_min += ADAPT_ALPHA * (max(self.s_limit, s_goal) - self.s_min)
        self.v_min += ADAPT_ALPHA * (max(self.v_limit, v_goal) - self.v_min)


# =========================================================
# 滑鼠選取
# =========================================================

class Selection:
    dragging = False
    done = False
    x0 = y0 = x1 = y1 = 0


selection = Selection()


def on_mouse(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        selection.dragging, selection.done = True, False
        selection.x0, selection.y0 = selection.x1, selection.y1 = x, y
    elif event == cv2.EVENT_MOUSEMOVE and selection.dragging:
        selection.x1, selection.y1 = x, y
    elif event == cv2.EVENT_LBUTTONUP and selection.dragging:
        selection.dragging, selection.done = False, True
        selection.x1, selection.y1 = x, y


# =========================================================
# 畫面資訊
# =========================================================

def draw_overlay(frame, tracker, detected, dx, dy, fps, process_ms):
    height, width = frame.shape[:2]
    center = (width // 2, height // 2)

    def text(message, row, color):
        cv2.putText(frame, message, (10, 30 * row),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

    cv2.drawMarker(frame, center, (255, 255, 0), cv2.MARKER_CROSS, 30, 2)

    if selection.dragging:
        cv2.rectangle(frame, (selection.x0, selection.y0),
                      (selection.x1, selection.y1), (255, 255, 0), 2)

    if detected:
        x, y, w, h = tracker.box
        target = (int(round(tracker.pos[0])), int(round(tracker.pos[1])))
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 0, 255), 2)
        cv2.circle(frame, target, 6, (0, 255, 0), -1)
        cv2.line(frame, center, target, (255, 0, 255), 2)
        text("HOLD" if tracker.missed else "TARGET FOUND", 1, (0, 255, 0))
        text(f"dx={dx:.1f}, dy={dy:.1f}  Area={int(tracker.area)}",
             2, (0, 255, 0))
    elif tracker.ready:
        text("TARGET LOST", 1, (0, 0, 255))
    else:
        text("DRAG MOUSE TO SELECT COLOR", 1, (0, 255, 255))

    text(f"FPS: {fps:.1f}  Process: {process_ms:.1f} ms", 3, (0, 255, 255))

    if tracker.ready:
        text(f"H={tracker.h_center}+-{tracker.h_tol}  "
             f"S>={tracker.s_min:.0f}  V>={tracker.v_min:.0f}",
             4, (255, 255, 0))


# =========================================================
# 主程式
# =========================================================

def main():
    cap = open_camera()

    if cap is None:
        return

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tracker = HSVTracker()

    cv2.namedWindow("Video", cv2.WINDOW_NORMAL)
    cv2.namedWindow("Mask", cv2.WINDOW_NORMAL)
    cv2.setMouseCallback("Video", on_mouse)

    print("\n拖曳滑鼠選取顏色；R：清除目標；Q：離開")
    print(f"UDP 傳送目標：{UDP_IP}:{UDP_PORT}，誤差縮放 x{UDP_ERROR_SCALE:.3f}")

    fps = process_ms = 0.0
    frames = 0
    process_total = 0.0
    fps_start = time.perf_counter()

    try:
        while True:
            ok, frame = cap.read()

            if not ok:
                print("無法讀取攝影機畫面")
                send_error(sock, 0, 0, False)
                if cv2.waitKey(50) & 0xFF == ord("q"):
                    break
                continue

            start = time.perf_counter()  # Excludes camera waiting time

            if frame.shape[:2] != (FRAME_HEIGHT, FRAME_WIDTH):
                frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))

            if MIRROR_IMAGE:
                frame = cv2.flip(frame, 1)

            hsv = tracker.preprocess(frame)

            if selection.done:
                selection.done = False
                tracker.select(hsv, selection.x0, selection.y0,
                               selection.x1, selection.y1)

            mask, detected = tracker.update(hsv)
            dx = dy = 0.0

            if detected:
                dx = float(tracker.pos[0]) - FRAME_WIDTH / 2
                dy = float(tracker.pos[1]) - FRAME_HEIGHT / 2

            # Undo the mirror for UDP, so the pan motor direction is unchanged
            send_error(sock, -dx if MIRROR_IMAGE else dx, dy, detected)
            process_total += time.perf_counter() - start
            frames += 1

            elapsed = time.perf_counter() - fps_start

            if elapsed >= 1.0:
                fps = frames / elapsed
                process_ms = process_total / frames * 1000
                print(f"FPS: {fps:.1f} | 偵測處理: {process_ms:.2f} ms | "
                      f"目標: {detected} | dx={dx:.1f}, dy={dy:.1f}")
                frames = 0
                process_total = 0.0
                fps_start = time.perf_counter()

            draw_overlay(frame, tracker, detected, dx, dy, fps, process_ms)
            cv2.imshow("Video", frame)
            cv2.imshow("Mask", mask)

            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                break
            if key == ord("r"):
                tracker.reset()

    finally:
        # Always tell the PID side that the target is gone
        send_error(sock, 0, 0, False)
        sock.close()
        cap.release()
        cv2.destroyAllWindows()
        print("HSV 追蹤程式已結束")


if __name__ == "__main__":
    main()
