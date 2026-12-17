"""
麥克風選單、背景錄音，以及把聲音合併到 MP4。
可單獨執行來測試麥克風：python audio_recorder.py
"""

import ctypes
import os
import queue
import shutil
import subprocess
import threading
import time
import wave

import numpy as np

try:
    import imageio_ffmpeg
    import sounddevice as sd
except (ImportError, OSError):
    sd = None               # Recording still works, but without sound

SAMPLE_RATE = 48000
CHANNELS = 1
AUDIO_BITRATE = "160k"

# Fine tuning of the sound position in the video, in milliseconds.
# Positive = play the sound later, negative = earlier
AUDIO_OFFSET_MS = 0

MAX_DRIFT = 0.1             # Larger timing errors are corrected (s)
LOW_LEVEL_DB = -60          # Warn below this level in the microphone test

# =========================================================
# 麥克風選單
# =========================================================


def list_microphones():
    """Return the names of the connected microphones."""

    # PortAudio keeps the old device list until it is restarted
    sd._terminate()
    sd._initialize()
    return [d["name"] for _, d in _wasapi_inputs()]


def _wasapi_inputs():
    # Other Windows APIs list the same microphones again
    for api in sd.query_hostapis():
        if "WASAPI" in api["name"]:
            for index in api["devices"]:
                device = sd.query_devices(index)
                if device["max_input_channels"] > 0:
                    yield index, device


def _open_stream(name, callback):
    for index, device in _wasapi_inputs():
        if device["name"] == name:
            return sd.RawInputStream(
                device=index, samplerate=SAMPLE_RATE, channels=CHANNELS,
                dtype="int16", callback=callback,
                extra_settings=sd.WasapiSettings(auto_convert=True))
    raise RuntimeError("找不到麥克風")


def measure_level(name, seconds=1.5):
    """Listen briefly and return the peak level in dB (0 = maximum)."""

    peak = [1]

    def callback(data, frames, time_info, status):
        samples = np.frombuffer(data, np.int16).astype(np.int32)
        peak[0] = max(peak[0], int(np.abs(samples).max()))

    with _open_stream(name, callback):
        time.sleep(seconds)
    return 20 * np.log10(peak[0] / 32768)


def choose_microphone():
    """Let the user pick a microphone; return its name, or None for silence."""

    if sd is None:
        print("未安裝錄音套件，錄影不會有聲音。需要時請執行：")
        print("  python -m pip install sounddevice imageio-ffmpeg")
        return None

    while True:
        try:
            names = list_microphones()
        except Exception as e:
            print(f"無法取得麥克風列表，錄影不會有聲音：{e}")
            return None

        print("\n========== 麥克風列表 ==========")
        print("  0 : 不錄聲音")
        for number, name in enumerate(names, 1):
            print(f"  {number} : {name}")
        print("================================")

        try:
            answer = input(
                "請選擇麥克風（R=重新搜尋，直接按 Enter=不錄聲音）：").strip()
        except EOFError:
            answer = ""

        if answer.lower() == "r":
            continue
        if answer in ("", "0"):
            print("錄影不會有聲音。")
            return None
        if not (answer.isascii() and answer.isdigit()
                and int(answer) <= len(names)):
            print("輸入錯誤，請輸入列表中的數字。")
            continue

        name = names[int(answer) - 1]
        print(f"測試 {name}，請說話...")
        try:
            level = measure_level(name)
        except Exception as e:
            print(f"無法使用這支麥克風：{e}")
            print("請確認 Windows 設定允許傳統型應用程式存取麥克風。")
            continue

        print(f"最大音量：{level:.0f} dB")
        if level < LOW_LEVEL_DB:
            print("警告：幾乎沒有聲音，請檢查麥克風是否靜音或選錯。")
            try:
                again = input("按 Enter 仍使用這支，R=重新選擇：").strip()
            except EOFError:
                again = ""
            if again.lower() == "r":
                continue
        return name


# =========================================================
# 背景錄音
# =========================================================

class AudioRecorder:
    """Record one WAV file whose start matches the start of the video."""

    def __init__(self, name, path):
        self.name = name
        self.path = path
        self.error = ""
        self.blocks = queue.Queue()
        self.ready = threading.Event()
        self.begin_event = threading.Event()
        self.stop_event = threading.Event()
        self.video_start = 0.0
        self.thread = threading.Thread(target=self._run)
        self.thread.start()
        self.ready.wait(5)

    def begin(self, video_start):
        """Set the time.monotonic() value of the first video frame."""
        self.video_start = video_start - AUDIO_OFFSET_MS / 1000
        self.begin_event.set()

    def stop(self):
        """Finish the WAV file; return True when it contains sound."""
        self.stop_event.set()
        self.begin_event.set()
        self.thread.join()
        return os.path.exists(self.path) and os.path.getsize(self.path) > 44

    def _callback(self, data, frames, time_info, status):
        # Time of the first sample in this block
        self.blocks.put((time.monotonic() - frames / SAMPLE_RATE, bytes(data)))

    def _run(self):
        # WASAPI needs COM in the thread that opens the microphone
        ctypes.windll.ole32.CoInitializeEx(None, 0)
        try:
            with _open_stream(self.name, self._callback):
                self.ready.set()
                self.begin_event.wait()
                if self.video_start:
                    self._write()
        except Exception as e:      # The video must go on without sound
            self.error = f"聲音錯誤：{e}"
            print(self.error)
        finally:
            self.ready.set()
            ctypes.windll.ole32.CoUninitialize()

    def _write(self):
        width = 2 * CHANNELS        # Bytes per sample
        written = 0
        last_block = time.monotonic()

        with wave.open(str(self.path), "wb") as output:
            output.setnchannels(CHANNELS)
            output.setsampwidth(2)
            output.setframerate(SAMPLE_RATE)

            while True:
                try:
                    start, data = self.blocks.get(timeout=0.2)
                except queue.Empty:
                    if self.stop_event.is_set():
                        break
                    if time.monotonic() - last_block > 2 and not self.error:
                        self.error = "麥克風中斷，後面沒有聲音"
                        print(self.error)
                    continue

                last_block = time.monotonic()

                # Where this block belongs in the video
                position = int((start - self.video_start) * SAMPLE_RATE)
                gap = position - written

                if written == 0 or abs(gap) > MAX_DRIFT * SAMPLE_RATE:
                    if gap > 0:     # Missing sound: fill with silence
                        output.writeframes(bytes(gap * width))
                        written += gap
                    else:           # Too early: drop the extra samples
                        data = data[-gap * width:]

                output.writeframes(data)
                written += len(data) // width

                if self.stop_event.is_set() and self.blocks.empty():
                    break


# =========================================================
# 合併影像與聲音
# =========================================================

def merge_audio(video, audio, seconds):
    """Add the sound to the MP4 in place; return an error text or ""."""

    size = os.path.getsize(video)
    if shutil.disk_usage(video.parent).free < size * 1.05 + 1024 ** 3:
        return "磁碟空間不足，聲音另存為 WAV"

    merged = video.with_name(video.stem + "_merging.mp4")
    command = [
        imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-nostdin", "-v", "error",
        "-i", str(video), "-i", str(audio), "-map", "0:v", "-map", "1:a",
        "-c:v", "copy",             # Keep the picture quality
        "-c:a", "aac", "-b:a", AUDIO_BITRATE,
        "-t", f"{seconds + 0.02:.3f}", str(merged)]

    try:
        # Low priority, so tracking is not slowed down
        result = subprocess.run(
            command, stdin=subprocess.DEVNULL, capture_output=True,
            creationflags=subprocess.CREATE_NO_WINDOW
            | subprocess.BELOW_NORMAL_PRIORITY_CLASS)
        if result.returncode == 0 and os.path.getsize(merged) > size * 0.9:
            os.replace(merged, video)
            os.remove(audio)
            return ""
        print(result.stderr.decode("utf-8", "replace"))
    except OSError as e:
        print(f"合併失敗：{e}")

    # Both original files are still there
    try:
        merged.unlink(missing_ok=True)
    except OSError:
        pass
    return "聲音合併失敗，另存為 WAV"


if __name__ == "__main__":
    print("選擇結果：", choose_microphone())
