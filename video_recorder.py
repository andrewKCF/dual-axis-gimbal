"""
背景錄影：以固定 FPS 將最新畫面存成 MP4，不影響追蹤速度。
有選麥克風時同時錄音，停止後在背景把聲音合併進 MP4。
"""

import shutil
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2

from audio_recorder import AudioRecorder, merge_audio

RECORD_DIR = Path(__file__).resolve().parent / "recordings"
RECORD_FPS = 30
MAX_MINUTES = 30            # Stop automatically, so the disk cannot fill up
MIN_FREE_GB = 2             # Refuse to record, or stop, below this


class VideoRecorder:

    def __init__(self, get_frame, microphone=None):
        """get_frame() returns the newest image, or None if there is none.

        microphone: name from choose_microphone(), or None for no sound
        """
        self.get_frame = get_frame
        self.microphone = microphone
        self.merges = []                  # Threads that add the sound
        self.lock = threading.Lock()      # Serializes start and stop
        self.stop_event = threading.Event()
        self.thread = None
        self.started = None
        self.path = None
        self.message = ""

    @property
    def recording(self):
        return self.thread is not None and self.thread.is_alive()

    def status(self):
        recording = self.recording
        started = self.started
        return {
            "recording": recording,
            "record_seconds": int(time.monotonic() - started)
            if recording and started is not None else 0,
            "record_message": self.message,
            "microphone": self.microphone,
        }

    def start(self):
        """Start recording; return True on success."""

        with self.lock:
            if self.recording:
                return True

            frame = self.get_frame()
            if frame is None:
                self.message = "目前沒有影像，無法錄影"
                return False

            RECORD_DIR.mkdir(exist_ok=True)
            if self._disk_low():
                self.message = "磁碟空間不足，無法錄影"
                return False

            # ASCII name: the Windows H.264 writer cannot open Chinese names
            name = datetime.now().strftime("gimbal_%Y%m%d_%H%M%S.mp4")
            self.path = RECORD_DIR / name
            self.message = ""
            self.started = None
            self.stop_event.clear()

            ready = threading.Event()
            self.thread = threading.Thread(
                target=self._run, args=(frame, ready))
            self.thread.start()
            ready.wait(10)
            return self.started is not None

    def stop(self):
        """Stop recording and wait until the file is complete."""

        with self.lock:
            self.stop_event.set()
            if self.thread is not None:
                self.thread.join()
                self.thread = None

    def close(self):
        """Stop recording and wait until the sound is merged as well."""

        self.stop()
        waiting = [t for t in self.merges if t.is_alive()]
        if waiting:
            print("正在合併影像與聲音，請稍候，不要關閉視窗...")
        for thread in waiting:
            thread.join()

    def _merge(self, video, audio, seconds, note):
        problem = merge_audio(video, audio, seconds)
        message = f"已儲存 {video.name}{note}"
        if problem:
            message += f"（{problem}）"
        print(message)
        if not self.recording:      # Do not disturb a newer recording
            self.message = message

    @staticmethod
    def _disk_low():
        return shutil.disk_usage(RECORD_DIR).free < MIN_FREE_GB * 1024 ** 3

    def _open_writer(self, size):
        # H.264 plays on phones and in browsers; mp4v is only a fallback
        for api, codec in ((cv2.CAP_MSMF, "H264"), (cv2.CAP_FFMPEG, "mp4v")):
            writer = cv2.VideoWriter(
                str(self.path), api, cv2.VideoWriter_fourcc(*codec),
                float(RECORD_FPS), size)
            if writer.isOpened():
                return writer
            writer.release()
        return None

    def _run(self, frame, ready):
        size = (frame.shape[1], frame.shape[0])
        path = self.path
        writer = None
        audio = None
        written = 0
        reason = ""

        try:
            if self.microphone:     # Open it first, so no sound is missed
                audio = AudioRecorder(self.microphone, path.with_suffix(".wav"))

            writer = self._open_writer(size)
            if writer is None:
                self.message = "無法建立錄影檔"
                return

            self.started = start = time.monotonic()
            if audio is not None:
                audio.begin(start)
            ready.set()
            print(f"開始錄影：{self.path}")

            while not self.stop_event.is_set():
                elapsed = time.monotonic() - start

                if elapsed > MAX_MINUTES * 60:
                    reason = f"（已達 {MAX_MINUTES} 分鐘上限）"
                    break
                if written % (RECORD_FPS * 5) == 0 and self._disk_low():
                    reason = "（磁碟空間不足）"
                    break

                newest = self.get_frame()
                if newest is not None:
                    frame = newest

                # Repeat frames when late, so playback speed stays correct
                while written <= elapsed * RECORD_FPS:
                    writer.write(frame)
                    written += 1

                next_time = start + written / RECORD_FPS
                self.stop_event.wait(max(0.0, next_time - time.monotonic()))

        except Exception as e:      # Keep tracking alive if recording fails
            reason = f"（錄影錯誤：{e}）"
        finally:
            has_sound = audio is not None and audio.stop()
            if audio is not None and audio.error:
                reason += f"（{audio.error}）"

            if writer is not None:
                writer.release()
                print(f"停止錄影：{path}{reason}")

                if has_sound:
                    self.message = "正在合併聲音..."
                    self.merges = [t for t in self.merges if t.is_alive()]
                    merge = threading.Thread(target=self._merge, args=(
                        path, audio.path, written / RECORD_FPS, reason))
                    self.merges.append(merge)
                    merge.start()
                else:
                    self.message = f"已儲存 {path.name}{reason}"
            ready.set()
