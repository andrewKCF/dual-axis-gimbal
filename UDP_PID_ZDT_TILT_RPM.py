# =========================================================
# UDP_PID_ZDT_TILT_RPM.py
#
# UDP_sender_*.py --UDP--> PID --> ZDT motors
#
# Pan  (address 2): velocity mode, PID output = RPM
# Tilt (address 1): velocity mode, PID output = RPM
# Tilt limits use the real motor angle, read while tilt is moving
# =========================================================

import math
import socket
import time

import keyboard
from simple_pid import PID

from zdt_dual import ZDTDualMotor


# =========================================================
# 1. 通訊設定
# =========================================================

COM_PORT = "COM5"

TILT_ADDR = 1
PAN_ADDR = 2

# Must match the HSV sender
UDP_IP = "127.0.0.1"
UDP_PORT = 15005
UDP_TIMEOUT = 0.15          # No packet for this long = target lost (s)

LOOP_PERIOD = 0.005         # Main loop period (s)
MAX_COMM_ERRORS = 3         # Consecutive motor errors before exiting


# =========================================================
# 2. 馬達設定
# =========================================================

TILT_UP_DIR = 0
TILT_DOWN_DIR = 1
PAN_RIGHT_DIR = 0
PAN_LEFT_DIR = 1

# Set to True if AUTO mode moves away from the target
PAN_INVERT = True
TILT_INVERT = False

# ---------- 手動模式（同 keyboard_crl_03.py） ----------
TILT_MANUAL_RPM = 6         # About the same speed as holding the key there
TILT_MANUAL_ACCELERATION = 20
PAN_VELOCITY = 300
PAN_ACCELERATION = 20

# ---------- 自動模式 ----------
# Ramp time per 1 RPM = (256 - acc) * 50 us, so a higher value reacts faster
PAN_AUTO_MAX_RPM = 60       # Start low, raise after the direction is verified
PAN_AUTO_ACCELERATION = 200
TILT_AUTO_MAX_RPM = 40
TILT_AUTO_ACCELERATION = 200

# Tilt limits in motor degrees, relative to the power-on position
TILT_MIN_DEG = -45.0
TILT_MAX_DEG = 45.0
TILT_BRAKE = 0.8            # Max RPM per remaining degree, slows near a limit
TILT_HOME_RPM = 20


# =========================================================
# 3. PID 參數
# =========================================================

# Error unit: UDP pixel (320x240 scale). Positive = right / down.
KP_PAN, KI_PAN, KD_PAN = 0.15, 0.0, 0.0         # pixel -> RPM
KP_TILT, KI_TILT, KD_TILT = 0.20, 0.0, 0.0      # pixel -> RPM

DEADBAND = 6                # No correction inside this error (pixel)


# =========================================================
# 4. 馬達通訊
# =========================================================

class QuietZDTMotor(ZDTDualMotor):
    """ZDTDualMotor without per-command printing, which slows the loop."""

    # Response length by function code; all other replies are 4 bytes.
    # Fixed lengths are needed because data may also contain 0x6B.
    RESPONSE_LENGTH = {0x36: 8}

    def send_command(self, data, wait_response=True):
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(bytes(data))
            self.ser.flush()

            if not wait_response:
                return None
            return self.ser.read(self.RESPONSE_LENGTH.get(data[1], 4))

    def check_response(self, response, address, function):
        # Expected reply: address, function, 0x02 (accepted), 0x6B
        if response != bytes([address, function, 0x02, 0x6B]):
            raise RuntimeError("Motor {} command 0x{:02X} failed: {}".format(
                address, function,
                response.hex(" ") if response else "timeout"))


# =========================================================
# 5. UDP 接收
# =========================================================

class ErrorReceiver:
    """Receive 'status,dx,dy' packets and keep only the newest one.

    'MODE,AUTO' and 'MODE,MANUAL' packets request a mode change.
    """

    MODE_REQUESTS = {b"MODE,AUTO": "AUTO", b"MODE,MANUAL": "MANUAL"}

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((UDP_IP, UDP_PORT))
        self.sock.setblocking(False)
        self.detected = False
        self.dx = self.dy = 0.0
        self.last_time = -math.inf
        self.mode_request = None

    def take_mode_request(self):
        """Return the newest mode request once, or None."""
        request, self.mode_request = self.mode_request, None
        return request

    def poll(self):
        """Return True when at least one new valid packet arrived."""

        updated = False

        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
            except BlockingIOError:
                break

            if data in self.MODE_REQUESTS:
                self.mode_request = self.MODE_REQUESTS[data]
                continue

            try:
                status, dx, dy = data.decode("utf-8").split(",")
                status, dx, dy = int(status), float(dx), float(dy)
            except ValueError:      # Also covers UnicodeDecodeError
                continue

            if status not in (0, 1) or not math.isfinite(dx + dy):
                continue

            self.detected = status == 1
            self.dx, self.dy = dx, dy
            self.last_time = time.monotonic()
            updated = True

        # Sender closed or frozen
        if time.monotonic() - self.last_time > UDP_TIMEOUT:
            self.detected = False

        return updated

    def close(self):
        self.sock.close()


# =========================================================
# 6. 雲台控制
# =========================================================

class DirectionError(Exception):
    """Tilt moved opposite to the command; continuing is unsafe."""


class Axis:
    """One motor in velocity mode, with signed RPM."""

    def __init__(self, motor, address, positive_dir, negative_dir):
        self.motor = motor
        self.address = address
        self.positive_dir = positive_dir
        self.negative_dir = negative_dir
        self.rpm = 0                # None = unknown (no valid reply)

    def set_rpm(self, rpm, acceleration):
        """Identical commands are not resent."""

        rpm = int(round(rpm))

        if rpm == self.rpm:
            return
        if rpm == 0:
            self.stop()
            return

        # Stop before reversing, same as keyboard_crl_03.py
        if self.rpm is None or self.rpm * rpm < 0:
            self.stop()

        self.rpm = None             # Unknown until the motor replies
        self.motor.velocity_control(
            address=self.address,
            direction=self.positive_dir if rpm > 0 else self.negative_dir,
            velocity=abs(rpm),
            acceleration=acceleration,
            sync=False)
        self.rpm = rpm

    def stop(self):
        if self.rpm != 0:
            self.rpm = None
            self.motor.motor_stop(self.address)
            self.rpm = 0


class Gimbal:

    def __init__(self, motor):
        self.motor = motor
        self.mode = "MANUAL"
        self.pan = Axis(motor, PAN_ADDR, PAN_RIGHT_DIR, PAN_LEFT_DIR)
        self.tilt = Axis(motor, TILT_ADDR, TILT_UP_DIR, TILT_DOWN_DIR)

        self.tilt_origin = 0.0      # Encoder angle at power-on
        self.tilt_raw = 0.0         # Encoder angle relative to the origin
        self.tilt_sign = None       # Encoder sign for "up", learned on first move
        self.tilt_start = 0.0       # tilt_raw when the current move started
        self.tilt_target_rpm = 0.0  # Latest tilt PID output

        # sample_time=None: compute on every call, once per new image
        self.pid_pan = PID(
            KP_PAN, KI_PAN, KD_PAN, setpoint=0, sample_time=None,
            output_limits=(-PAN_AUTO_MAX_RPM, PAN_AUTO_MAX_RPM))
        self.pid_tilt = PID(
            KP_TILT, KI_TILT, KD_TILT, setpoint=0, sample_time=None,
            output_limits=(-TILT_AUTO_MAX_RPM, TILT_AUTO_MAX_RPM))

    def enable(self):
        self.motor.motor_enable(TILT_ADDR)
        self.motor.motor_enable(PAN_ADDR)
        self.tilt_origin = self.motor.read_position(TILT_ADDR)

    # ---------- Tilt：速度模式 + 實際角度限位 ----------

    @property
    def tilt_deg(self):
        """Tilt angle in degrees, + = up."""
        return self.tilt_raw * (self.tilt_sign or 1)

    def update_tilt_angle(self):
        """Read the encoder and check that it agrees with the command."""

        self.tilt_raw = (self.motor.read_position(TILT_ADDR)
                         - self.tilt_origin)

        if not self.tilt.rpm:
            return

        # Positive when the encoder moves the same way as an "up" command
        moved = (self.tilt_raw - self.tilt_start) * (
            1 if self.tilt.rpm > 0 else -1)

        if self.tilt_sign is None:
            if abs(moved) >= 1.0:
                self.tilt_sign = 1 if moved > 0 else -1
        elif moved * self.tilt_sign > 0:
            self.tilt_start = self.tilt_raw     # Keep the farthest progress
        elif moved * self.tilt_sign < -3.0:
            raise DirectionError("Tilt 實際轉向與命令相反")

    def drive_tilt(self, rpm, acceleration):
        """Signed RPM, + = up. Must run every loop while tilt is moving."""

        rpm = int(round(rpm))

        if rpm == 0 and self.tilt.rpm == 0:
            return

        self.update_tilt_angle()

        # Slow down near a limit, and stop at the limit
        if rpm != 0:
            if rpm > 0:
                remaining = TILT_MAX_DEG - self.tilt_deg
            else:
                remaining = self.tilt_deg - TILT_MIN_DEG

            allowed = (max(1, int(remaining * TILT_BRAKE))
                       if remaining > 0.3 else 0)
            rpm = max(-allowed, min(allowed, rpm))

        # A new move starts here: remember the angle for the direction check
        if (self.tilt.rpm or 0) * rpm <= 0:
            self.tilt_start = self.tilt_raw

        self.tilt.set_rpm(rpm, acceleration)

    # ---------- 模式 ----------

    def stop_all(self):
        self.tilt_target_rpm = 0.0
        self.pid_pan.reset()
        self.pid_tilt.reset()

        # Try both motors even if the first one fails
        try:
            self.pan.stop()
        finally:
            self.tilt.stop()

    def set_mode(self, mode):
        if mode != self.mode:
            self.mode = mode
            print("\n模式：" + {"AUTO": "自動 PID 追蹤", "MANUAL": "手動",
                              "HOME": "Tilt 回到啟動位置"}[mode])
            self.stop_all()

    def manual(self, right, left, up, down):
        self.pan.set_rpm(PAN_VELOCITY * (int(right) - int(left)),
                         PAN_ACCELERATION)
        self.drive_tilt(TILT_MANUAL_RPM * (int(up) - int(down)),
                        TILT_MANUAL_ACCELERATION)

    def home(self):
        self.update_tilt_angle()
        angle = self.tilt_deg

        if abs(angle) < 0.3:
            self.set_mode("MANUAL")
            return

        speed = max(1.0, min(TILT_HOME_RPM, abs(angle) * TILT_BRAKE))
        self.drive_tilt(-math.copysign(speed, angle), TILT_AUTO_ACCELERATION)

    def auto(self, updated, detected, dx, dy):
        if not detected:
            self.stop_all()
            return

        # Run the PID only on new images, not on repeated data
        if updated:
            error_x = dx if abs(dx) > DEADBAND else 0.0
            error_y = dy if abs(dy) > DEADBAND else 0.0

            # simple_pid returns Kp * (setpoint - input), so pass -error_x:
            # target on the right (+dx) -> positive output -> pan right
            pan = self.pid_pan(-error_x)
            self.pan.set_rpm(-pan if PAN_INVERT else pan,
                             PAN_AUTO_ACCELERATION)

            # Target below center (+dy) -> negative output -> tilt down
            tilt = self.pid_tilt(error_y)
            self.tilt_target_rpm = -tilt if TILT_INVERT else tilt

        # Every loop, so the angle limit also works between images
        self.drive_tilt(self.tilt_target_rpm, TILT_AUTO_ACCELERATION)

    def shutdown(self):
        """Always try to stop both motors, with retries."""

        for address in (PAN_ADDR, TILT_ADDR):
            for _ in range(3):
                try:
                    self.motor.motor_stop(address)
                    break
                except Exception as e:
                    error = e
                    time.sleep(0.05)
            else:
                print(f"馬達 {address} 停止失敗，請關閉馬達電源：{error}")


# =========================================================
# 7. 主迴圈
# =========================================================

def print_help():
    print("\n========== ZDT 雙軸 RPM 追蹤 ==========")
    print("A      ：自動 PID 追蹤")
    print("M      ：手動控制")
    print("← →    ：Pan 連續轉動（手動）")
    print("↑ ↓    ：Tilt 連續轉動（手動，有限位）")
    print("Home   ：Tilt 回到啟動位置，並切回手動")
    print("Space  ：立即停止兩軸，並切回手動")
    print("Esc    ：結束程式")
    print("YOLO 版鎖定人物時會自動切到 A，解除鎖定時切回 M")
    print("注意：按鍵為全域偵測，在其他視窗打字也會觸發")
    print("==================================\n")


def control_loop(gimbal, receiver):
    previous_home = False
    errors = 0
    next_print = 0.0
    pressed = keyboard.is_pressed

    # Ignore requests sent before the motors were ready
    receiver.poll()
    receiver.take_mode_request()

    while not pressed("esc"):
        start = time.monotonic()
        updated = receiver.poll()
        # Taken every loop, so a request during Space or Home is dropped
        request = receiver.take_mode_request()

        try:
            home = pressed("home")

            # Stop has priority over every other key
            if pressed("space"):
                gimbal.set_mode("MANUAL")
                gimbal.stop_all()
            elif home:
                if not previous_home:
                    gimbal.set_mode("HOME")
            else:
                if pressed("m"):
                    gimbal.set_mode("MANUAL")
                elif pressed("a"):
                    gimbal.set_mode("AUTO")
                elif request is not None:
                    gimbal.set_mode(request)

                if gimbal.mode == "AUTO":
                    gimbal.auto(updated, receiver.detected,
                                receiver.dx, receiver.dy)
                elif gimbal.mode == "HOME":
                    gimbal.home()
                else:
                    gimbal.manual(pressed("right"), pressed("left"),
                                  pressed("up"), pressed("down"))

            previous_home = home
            errors = 0

        except DirectionError as e:
            print(f"\n{e}，程式停止。請檢查 Tilt 機構與接線。")
            return

        except Exception as e:
            errors += 1
            # In velocity mode a motor keeps turning, so stop both at once.
            # MANUAL: tracking must not resume by itself after a failure.
            gimbal.mode = "MANUAL"
            try:
                gimbal.stop_all()
            except Exception:
                pass
            print(f"\n馬達通訊錯誤 ({errors}/{MAX_COMM_ERRORS})：{e}")
            if errors >= MAX_COMM_ERRORS:
                print("連續通訊失敗，程式結束。")
                return

        if gimbal.mode == "AUTO" and start >= next_print:
            next_print = start + 0.5
            target = (f"dx={receiver.dx:6.1f} dy={receiver.dy:6.1f}"
                      if receiver.detected else "尚未偵測到目標")
            print(f"{target} | Pan={gimbal.pan.rpm} RPM | "
                  f"Tilt={gimbal.tilt.rpm} RPM ({gimbal.tilt_deg:.1f} deg)")

        time.sleep(max(0.0, LOOP_PERIOD - (time.monotonic() - start)))


def main():
    # Bind UDP first: if the port is busy, the motors are never enabled
    try:
        receiver = ErrorReceiver()
    except OSError as e:
        print(f"UDP {UDP_PORT} 無法使用，請先關閉其他 PID 程式：{e}")
        return

    motor = None
    gimbal = None

    try:
        motor = QuietZDTMotor(COM_PORT, timeout=0.1)
        gimbal = Gimbal(motor)
        gimbal.enable()
        time.sleep(0.5)

        print("馬達已啟用，目前位置視為 Tilt 原點")
        print_help()
        control_loop(gimbal, receiver)

    except KeyboardInterrupt:
        print("\n使用者中斷程式")
    except Exception as e:
        print(f"程式錯誤：{e}")

    finally:
        if gimbal is not None:
            gimbal.shutdown()
        if motor is not None:
            motor.close()
        receiver.close()
        print("程式結束")


if __name__ == "__main__":
    main()
