"""
手勢控制（MediaPipe）：手掌全開開始錄影，比讚停止錄影，手勢「1」切換自動 PID 追蹤。
只看已鎖定的人，在背景執行緒以 CPU 辨識，不影響追蹤。
"""

import math
import threading
import time
import winsound
from pathlib import Path

import cv2

try:
    import mediapipe as mp
except ImportError:
    mp = None                   # The programs still work without gestures

GESTURE_ENABLED = True
GESTURE_MODEL = Path(__file__).resolve().parent / "gesture_recognizer.task"

# Keep the gesture this long to trigger (s)
START_SECONDS = 2.0             # Open palm: start recording
STOP_SECONDS = 3.0              # Thumb up while recording: stop
PID_SECONDS = 2.0               # One finger: automatic PID tracking on/off

GAP_SECONDS = 0.5               # A shorter dropout does not restart the timer
MIN_SCORE = 0.4                 # Confidence needed for a gesture
MAX_HAND_Y = 0.4                # Lowest hand position in the person box:
                                # 0 = top of the box, 1 = bottom
CHECKS_PER_SECOND = 8
MAX_IMAGE_SIZE = 640            # Larger person images are reduced to this

BEEP_HZ = 1000
START_BEEP_MS = 3000            # One long beep, then recording starts
SHORT_BEEP_MS = 250             # Three: recording stopped, two: PID switched

# Names used by the MediaPipe model
PALM = "Open_Palm"
THUMB = "Thumb_Up"
ONE = "Pointing_Up"


class HoldTimer:
    """Report when a gesture has been held long enough."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.since = None
        self.last_seen = 0.0
        self.fired = False

    def update(self, seen, now, seconds):
        """Return True once per hold; the hand must be released in between."""

        if seen:
            if self.since is None:
                self.since = now
            self.last_seen = now
            if not self.fired and now - self.since >= seconds:
                self.fired = True
                return True
        elif self.since is not None and now - self.last_seen > GAP_SECONDS:
            self.reset()
        return False

    def require_release(self, now):
        """Ignore the current hold, so it cannot trigger anything (again)."""

        if self.since is not None:
            self.fired = True
            self.last_seen = now

    def progress(self):
        if self.since is None or self.fired:
            return 0.0
        return self.last_seen - self.since


def beep(milliseconds, count=1):
    try:
        for _ in range(count):
            winsound.Beep(BEEP_HZ, milliseconds)
            time.sleep(0.15)
    except RuntimeError as e:
        print(f"喇叭無法發出嗶聲：{e}")


class GestureControl:

    def __init__(self, recorder, toggle_pid, one_text, one_name):
        self.recorder = recorder
        self.toggle_pid = toggle_pid
        self.one_text = one_text    # On the image
        self.one_name = one_name    # In the terminal
        self.text = ""              # Shown on the image
        self.active = False         # A gesture is seen: draw the red border
        self.timers = {PALM: HoldTimer(), THUMB: HoldTimer(), ONE: HoldTimer()}
        self.was_recording = False

        options = mp.tasks.vision.GestureRecognizerOptions(
            # A buffer also works when the folder has a Chinese name
            base_options=mp.tasks.BaseOptions(
                model_asset_buffer=GESTURE_MODEL.read_bytes()),
            num_hands=2)
        self.recognizer = (
            mp.tasks.vision.GestureRecognizer.create_from_options(options))

        self.cond = threading.Condition()
        self.job = None
        self.next_time = 0.0
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    # ---------- 影像程式呼叫 ----------

    def submit(self, frame, box, scale):
        """Offer an image without overlay; only the needed part is copied.

        box: the locked person in small-image pixels, or None
        scale: size of this image relative to the small image
        """
        now = time.monotonic()
        if now < self.next_time or self.job is not None:
            return
        self.next_time = now + 1 / CHECKS_PER_SECOND

        job = (None, None)
        if box is not None:
            x1, y1, x2, y2 = (float(v) * scale for v in box[:4])
            width, height = x2 - x1, y2 - y1
            # The hand is in the upper part; leave some room around the arms
            left = int(max(0, x1 - 0.15 * width))
            right = int(min(frame.shape[1], x2 + 0.15 * width))
            top = int(max(0, y1 - 0.1 * height))
            bottom = int(min(frame.shape[0],
                             y1 + (MAX_HAND_Y + 0.15) * height))
            if right - left > 20 and bottom - top > 20:
                # Hands below this line, in crop pixels, are ignored
                limit = y1 + MAX_HAND_Y * height - top
                job = (frame[top:bottom, left:right].copy(), limit)

        with self.cond:
            self.job = job
            self.cond.notify()

    def stop(self):
        with self.cond:
            self.running = False
            self.cond.notify()
        self.thread.join()
        self.recognizer.close()

    # ---------- 背景辨識 ----------

    def _run(self):
        while True:
            with self.cond:
                self.cond.wait_for(
                    lambda: self.job is not None or not self.running)
                if not self.running:
                    return
                image, limit = self.job

            try:
                self._check(image, limit)
            except Exception as e:      # Tracking must go on
                print(f"手勢辨識錯誤：{e}")
                self.text = ""
                self.active = False
                time.sleep(1)
            self.job = None

    def _check(self, image, limit):
        recording = self.recorder.recording
        if recording != self.was_recording:
            # Changed on the web page: a hand that is up now must not undo it
            self.was_recording = recording
            for gesture in (PALM, THUMB):
                self.timers[gesture].require_release(time.monotonic())

        # Palm only starts and thumb up only stops a recording
        steps = {ONE: (PID_SECONDS, f"ONE: {self.one_text}")}
        if recording:
            steps[THUMB] = (STOP_SECONDS, "THUMB UP: STOP REC")
        else:
            steps[PALM] = (START_SECONDS, "PALM: START REC")
        seen = set() if image is None else self._find_gestures(image, limit)
        now = time.monotonic()
        fired = None
        text = ""
        active = False

        for gesture, timer in self.timers.items():
            if gesture not in steps:
                # Followed but never fires, so a hand already up when the
                # recording state changes must be released first
                timer.update(gesture in seen, now, math.inf)
                continue
            seconds, label = steps[gesture]
            if timer.update(gesture in seen, now, seconds):
                fired = fired or gesture
            # Off once triggered: no detection runs during the beep
            active = active or (timer.since is not None and not timer.fired)
            if timer.progress() > 0:
                text = f"{label} {timer.progress():.1f} / {seconds:.0f} s"

        self.active = active
        self.text = text

        if fired is None or not self.running:
            return

        self.active = False
        self.text = ""
        if fired == ONE:
            print(f"手勢：{self.one_name}")
            self.toggle_pid()
            beep(SHORT_BEEP_MS, 2)
        elif fired == PALM:
            # Beep first, so the beep is not in the recording
            self.text = "RECORDING STARTS AFTER THE BEEP"
            print("手勢：開始錄影")
            beep(START_BEEP_MS)
            self.text = ""
            if self.running and not self.recorder.start():
                print(f"手勢錄影失敗：{self.recorder.message}")
        else:
            print("手勢：停止錄影")
            self.recorder.stop()
            beep(SHORT_BEEP_MS, 3)

        # The hand may still be up after the beep: it must go down first
        self.was_recording = self.recorder.recording
        for timer in self.timers.values():
            timer.require_release(time.monotonic())

    def _find_gestures(self, image, limit):
        """Return the names of the gestures shown by raised hands."""

        height, width = image.shape[:2]
        factor = min(1.0, MAX_IMAGE_SIZE / max(height, width))
        small = cv2.resize(image, None, fx=factor, fy=factor,
                           interpolation=cv2.INTER_AREA)
        result = self.recognizer.recognize(mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data=cv2.cvtColor(small, cv2.COLOR_BGR2RGB)))

        found = set()
        for gestures, hand in zip(result.gestures, result.hand_landmarks):
            if not gestures:
                continue
            name = gestures[0].category_name
            wrist, knuckle = hand[0], hand[9]
            # Fingers point up; for thumb up the thumb tip must be above
            tip = hand[4] if name == THUMB else knuckle
            if (gestures[0].score >= MIN_SCORE
                    # The hand must point up and be in the upper part of the
                    # person, so a hanging arm does not count
                    and tip.y < wrist.y
                    and knuckle.y * height < limit):
                found.add(name)
        return found


def create_gesture_control(recorder, toggle_pid,
                           one_text="AUTO PID ON/OFF",
                           one_name="啟動/取消自動 PID 追蹤"):
    """Return a GestureControl, or None when it is not available.

    toggle_pid: function for one finger, normally it switches the automatic
    PID tracking on or off; one_text and one_name describe it
    """

    if not GESTURE_ENABLED:
        return None
    if mp is None:
        print("未安裝 mediapipe，手勢功能停用：python -m pip install mediapipe")
        return None
    if not GESTURE_MODEL.is_file():
        print(f"找不到手勢模型 {GESTURE_MODEL.name}，手勢功能停用（下載方式見 README）")
        return None

    try:
        control = GestureControl(recorder, toggle_pid, one_text, one_name)
    except Exception as e:
        print(f"手勢功能無法啟動：{e}")
        return None
    print(f"手勢：手掌全開 {START_SECONDS:.0f} 秒開始錄影，"
          f"錄影中比讚 {STOP_SECONDS:.0f} 秒停止")
    print(f"手勢：食指比 1，{PID_SECONDS:.0f} 秒{one_name}"
          "（每次要先放下手）")
    return control
