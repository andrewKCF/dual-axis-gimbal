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
import msvcrt
import os
import socket
import time

import keyboard
from serial.tools import list_ports
from simple_pid import PID

from zdt_dual import ZDTDualMotor


# =========================================================
# 1. 通訊設定
# =========================================================

# The COM port is selected by the user at startup

TILT_ADDR = 1
PAN_ADDR = 2

# Must match the HSV sender
UDP_IP = "127.0.0.1"
UDP_PORT = 15005
COMMAND_PORT = 15007        # Key commands and mode reports to the YOLO programs
MODE_REPORT_PERIOD = 0.25   # Resend the mode this often (s)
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

# ---------- 啟動時設定 Home，按 Q 離開時反向走回 ----------
HOME_STEPS = 255            # Tilt moves this many pulses, then that is home
HOME_DIR = TILT_UP_DIR      # Use TILT_DOWN_DIR to move down instead
HOME_MOVE_RPM = 30
HOME_MOVE_ACCELERATION = 20
HOME_TIMEOUT = 5.0          # Give up if the move is not finished (s)

# Tilt limits in motor degrees, relative to the home position
TILT_MIN_DEG = -45.0
TILT_MAX_DEG = 45.0
TILT_BRAKE = 0.8            # Max RPM per remaining degree, slows near a limit
TILT_HOME_RPM = 20

# Pan home = the pan angle at startup (pan does not move at startup)
PAN_HOME_RPM = 30           # Top speed when pan turns back to home
PAN_BRAKE = 0.5             # Max RPM per remaining degree, slows near home
PAN_HOME_TIMEOUT = 30.0     # Give up turning back after this long (s)
PAN_READ_PERIOD = 0.1       # Read the pan angle this often while moving (s)


# =========================================================
# 3. PID 參數
# =========================================================

# Error unit: UDP pixel (320x240 scale). Positive = right / down.
KP_PAN, KI_PAN, KD_PAN = 0.15, 0.0, 0.0         # pixel -> RPM
KP_TILT, KI_TILT, KD_TILT = 0.20, 0.0, 0.0      # pixel -> RPM

DEADBAND = 6                # No correction inside this error (pixel)

PARK_KEY = "q"              # Go home, undo HOME_STEPS, then exit (Q = q)
EXIT_KEY = "esc"            # Exit at once without moving


# =========================================================
# 4. 馬達通訊
# =========================================================

def select_com_port():
    """List the COM ports and let the user choose; return None to quit."""

    while True:
        ports = sorted(list_ports.comports(),
                       key=lambda p: (len(p.device), p.device))

        print("\n========== COM PORT 列表 ==========")
        for port in ports:
            print(f"  {port.device} : {port.description}")
        if not ports:
            print("  找不到 COM port，請檢查 USB 連線")
        print("===================================", flush=True)

        example = ports[0].device[3:] if ports else "5"
        answer = input(f"請選擇 port 號（例如 {example}，R=重新搜尋，Q=離開）：")
        answer = answer.strip().upper()

        if answer == "Q":
            return None
        if answer in ("R", ""):
            continue

        # Accept both "5" and "COM5"
        name = answer if answer.startswith("COM") else "COM" + answer
        for port in ports:
            if port.device.upper() == name:
                print(f"已選擇 {port.device}")
                return port.device

        print(f"沒有 {name}，請重新選擇。")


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

    'MODE,AUTO', 'MODE,MANUAL', 'MODE,TOGGLE' and 'MODE,HOME' packets
    request a mode change. HOME = the Home key: stop, tilt home, then MANUAL.
    """

    MODE_REQUESTS = {b"MODE,AUTO": "AUTO", b"MODE,MANUAL": "MANUAL",
                     b"MODE,TOGGLE": "TOGGLE", b"MODE,HOME": "HOME"}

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

        self.tilt_origin = 0.0      # Encoder angle at home
        self.tilt_raw = 0.0         # Encoder angle relative to the origin
        self.tilt_sign = None       # Encoder sign for "up", learned on first move
        self.tilt_start = 0.0       # tilt_raw when the current move started
        self.tilt_target_rpm = 0.0  # Latest tilt PID output
        self.deg_per_step = None    # Measured during the first home move

        self.pan_origin = 0.0       # Encoder angle at startup = pan home
        self.pan_raw = 0.0          # Encoder angle relative to the origin
        self.pan_sign = None        # Encoder sign for "right", learned on moves
        self.pan_start = 0.0        # pan_raw when the current move started
        self.next_pan_read = 0.0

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

    def set_pan_home(self):
        """Use the current pan angle as home; pan does not move."""

        self.pan_origin = self.motor.read_position(PAN_ADDR)
        self.pan_raw = self.pan_start = 0.0
        print("Pan 目前位置設為 Home")

    def move_steps(self, direction, steps, cancel_keys, min_degrees):
        """Move tilt by a number of pulses and wait until it stands still.

        Return the encoder movement in degrees, or None if cancelled.
        """

        start_angle = last_angle = self.motor.read_position(TILT_ADDR)

        self.motor.position_control(
            address=TILT_ADDR,
            direction=direction,
            velocity=HOME_MOVE_RPM,
            acceleration=HOME_MOVE_ACCELERATION,
            pulses=steps,
            relative=True,
            sync=False)

        begin = still_since = time.monotonic()

        while True:
            time.sleep(0.02)

            if any(keyboard.is_pressed(key) for key in cancel_keys):
                self.motor.motor_stop(TILT_ADDR)
                return None

            now = time.monotonic()
            angle = self.motor.read_position(TILT_ADDR)

            if abs(angle - last_angle) > 0.1:
                last_angle = angle
                still_since = now

            moved = angle - start_angle
            still = now - still_since

            # Finished: it has moved far enough, and then stayed still
            if abs(moved) >= min_degrees and still > 0.3:
                return moved

            if still > 1.5 or now - begin > HOME_TIMEOUT:
                raise RuntimeError("Tilt 沒有走到指定位置，請檢查馬達與機構")

    def move_to_home(self):
        """Move tilt by HOME_STEPS and use that position as home.

        Return False if the user cancelled.
        """

        moved = self.move_steps(HOME_DIR, HOME_STEPS,
                                ("space", PARK_KEY, EXIT_KEY), 1.0)
        if moved is None:
            return False

        self.tilt_origin = self.motor.read_position(TILT_ADDR)
        self.tilt_raw = self.tilt_start = 0.0
        self.deg_per_step = abs(moved) / HOME_STEPS

        # The encoder sign for "up" is now known
        up = moved if HOME_DIR == TILT_UP_DIR else -moved
        self.tilt_sign = 1 if up > 0 else -1

        print(f"Tilt 已移動 {HOME_STEPS} 步（{abs(moved):.1f} 度），"
              "目前位置設為 Home")
        return True

    def park(self):
        """Return to home, then undo HOME_STEPS. Space or Esc cancels."""

        self.stop_all()
        time.sleep(0.3)             # Let the motor stand still first

        print("Pan 回到 Home")
        if not self.move_pan_home(("space", EXIT_KEY)):
            print("已取消歸位，Pan、Tilt 停在目前位置")
            return

        self.tilt_raw = self.motor.read_position(TILT_ADDR) - self.tilt_origin
        angle = self.tilt_deg
        back_dir = TILT_DOWN_DIR if HOME_DIR == TILT_UP_DIR else TILT_UP_DIR

        for text, direction, steps in (
                ("Tilt 回到 Home",
                 TILT_DOWN_DIR if angle > 0 else TILT_UP_DIR,
                 round(abs(angle) / self.deg_per_step)),
                (f"Tilt 走 -{HOME_STEPS} 步", back_dir, HOME_STEPS)):
            print(text)
            if steps == 0:
                continue
            if self.move_steps(direction, steps, ("space", EXIT_KEY),
                               0.8 * steps * self.deg_per_step) is None:
                print("已取消歸位，Tilt 停在目前位置")
                return

        print("Pan 已回到 Home，Tilt 已回到啟動前的位置")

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

    # ---------- Pan：速度模式 + 實際角度（回 Home 用） ----------

    @property
    def pan_deg(self):
        """Pan angle in degrees from home, + = right."""
        return self.pan_raw * (self.pan_sign or 1)

    def update_pan_angle(self, force=False):
        """Read the pan encoder and learn its direction while pan moves.

        Without force it reads at most every PAN_READ_PERIOD, and only while
        pan is moving: a pan that stands still keeps its angle.
        """

        now = time.monotonic()
        if not force and (not self.pan.rpm or now < self.next_pan_read):
            return
        self.next_pan_read = now + PAN_READ_PERIOD

        self.pan_raw = self.motor.read_position(PAN_ADDR) - self.pan_origin

        if not self.pan.rpm:
            return

        # Positive when the encoder moves the same way as a "right" command
        moved = (self.pan_raw - self.pan_start) * (
            1 if self.pan.rpm > 0 else -1)

        if self.pan_sign is None:
            if abs(moved) >= 2.0:
                self.pan_sign = 1 if moved > 0 else -1
        elif moved * self.pan_sign > 0:
            self.pan_start = self.pan_raw       # Keep the farthest progress
        elif moved * self.pan_sign < -5.0:
            raise DirectionError("Pan 實際轉向與命令相反")

    def drive_pan(self, rpm, acceleration):
        """Signed RPM, + = right. Keeps the pan angle up to date."""

        rpm = int(round(rpm))

        if rpm == 0 and self.pan.rpm == 0:
            return

        # A new move starts here: remember the angle for the direction check.
        # When reversing, stop first: the angle read while still turning
        # would make the new move look like the wrong direction.
        if rpm != 0 and (self.pan.rpm or 0) * rpm <= 0:
            if self.pan.rpm != 0:
                self.pan.stop()
            self.update_pan_angle(force=True)
            self.pan.set_rpm(rpm, acceleration)
            self.pan_start = self.pan_raw
            return

        self.update_pan_angle()
        self.pan.set_rpm(rpm, acceleration)

    def pan_home_step(self):
        """Turn pan toward home once; return True when it is there."""

        self.update_pan_angle(force=True)
        angle = self.pan_deg

        if abs(angle) < 0.3:
            self.drive_pan(0, PAN_AUTO_ACCELERATION)
            return True

        # An unknown direction is learned within a few degrees, then reversed
        speed = max(1.0, min(PAN_HOME_RPM, abs(angle) * PAN_BRAKE))
        self.drive_pan(-math.copysign(speed, angle), PAN_AUTO_ACCELERATION)
        return False

    def move_pan_home(self, cancel_keys):
        """Turn pan back to home and wait; return False if cancelled."""

        begin = time.monotonic()

        while not self.pan_home_step():
            if any(keyboard.is_pressed(key) for key in cancel_keys):
                self.pan.stop()
                return False
            if time.monotonic() - begin > PAN_HOME_TIMEOUT:
                self.pan.stop()
                raise RuntimeError("Pan 沒有回到 Home，請檢查馬達與機構")
            time.sleep(LOOP_PERIOD)

        time.sleep(0.3)             # Let it stand still before tilt moves
        return True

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
                              "HOME": "Pan、Tilt 回到 Home 位置"}[mode])
            self.stop_all()

    def manual(self, right, left, up, down):
        self.drive_pan(PAN_VELOCITY * (int(right) - int(left)),
                       PAN_ACCELERATION)
        self.drive_tilt(TILT_MANUAL_RPM * (int(up) - int(down)),
                        TILT_MANUAL_ACCELERATION)

    def home(self):
        """Move pan and tilt toward home; switch to MANUAL when both are."""

        pan_done = self.pan_home_step()

        self.update_tilt_angle()
        angle = self.tilt_deg

        if abs(angle) < 0.3:
            self.drive_tilt(0, TILT_AUTO_ACCELERATION)
            if pan_done:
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
            self.drive_pan(-pan if PAN_INVERT else pan,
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

def toggle_overlay():
    """Ask the YOLO program to show or hide the detection information."""

    try:
        # Not the receiver socket: Windows reports a missing YOLO program as
        # an error on the next receive
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.sendto(b"OVERLAY,TOGGLE", (UDP_IP, COMMAND_PORT))
        print("切換偵測資訊")
    except OSError as e:
        print(f"偵測資訊切換傳送失敗：{e}")


class ModeReporter:
    """Tell the YOLO program whether AUTO tracking is on (the "A" mark)."""

    def __init__(self):
        # Separate socket, see toggle_overlay()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.auto = None
        self.next_time = 0.0

    def report(self, auto):
        """Send at once on a change, otherwise every MODE_REPORT_PERIOD."""

        now = time.monotonic()
        if auto == self.auto and now < self.next_time:
            return
        self.auto = auto
        self.next_time = now + MODE_REPORT_PERIOD
        try:
            self.sock.sendto(b"PID,AUTO" if auto else b"PID,MANUAL",
                             (UDP_IP, COMMAND_PORT))
        except OSError:
            pass                    # No YOLO program running

    def close(self):
        self.report(False)          # The mark must not stay on after exit
        self.sock.close()


def print_help():
    print("\n========== ZDT 雙軸 RPM 追蹤 ==========")
    print("A      ：自動 PID 追蹤")
    print("M      ：手動控制")
    print("← →    ：Pan 連續轉動（手動）")
    print("↑ ↓    ：Tilt 連續轉動（手動，有限位）")
    print("Home   ：Pan、Tilt 回到 Home 位置，並切回手動")
    print("Space  ：立即停止兩軸，並切回手動")
    print("I      ：顯示/隱藏偵測資訊與人物框（YOLO 版）")
    print(f"Q      ：Pan、Tilt 回 Home，Tilt 再走 -{HOME_STEPS} 步，然後結束程式")
    print("Esc    ：立即停止並結束程式（不歸位）")
    print("YOLO 版鎖定人物時會自動切到 A，解除鎖定時切回 M")
    print("YOLO 版對鏡頭比 1（食指）也會切換 A / M")
    print("YOLO 版停止錄影時會解除自動追蹤，Pan、Tilt 回到 Home")
    print("注意：按鍵為全域偵測，在其他視窗打字也會觸發")
    print("==================================\n")


def control_loop(gimbal, receiver, reporter):
    """Return True when the user asked to park tilt before exiting."""

    previous_home = False
    previous_info = False
    errors = 0
    next_print = 0.0
    pressed = keyboard.is_pressed

    # Ignore requests sent before the motors were ready
    receiver.poll()
    receiver.take_mode_request()

    while not pressed(EXIT_KEY):
        if pressed(PARK_KEY):
            return True

        start = time.monotonic()
        updated = receiver.poll()
        # Taken every loop, so a request during Space or Home is dropped
        request = receiver.take_mode_request()

        # Once per press; does not affect the motors
        info = pressed("i")
        if info and not previous_info:
            toggle_overlay()
        previous_info = info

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
                elif request == "TOGGLE":
                    gimbal.set_mode("MANUAL" if gimbal.mode == "AUTO"
                                    else "AUTO")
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
            return False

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
                return False

        if gimbal.mode == "AUTO" and start >= next_print:
            next_print = start + 0.5
            target = (f"dx={receiver.dx:6.1f} dy={receiver.dy:6.1f}"
                      if receiver.detected else "尚未偵測到目標")
            print(f"{target} | Pan={gimbal.pan.rpm} RPM "
                  f"({gimbal.pan_deg:.1f} deg) | "
                  f"Tilt={gimbal.tilt.rpm} RPM ({gimbal.tilt_deg:.1f} deg)")

        reporter.report(gimbal.mode == "AUTO")
        time.sleep(max(0.0, LOOP_PERIOD - (time.monotonic() - start)))

    return False


def main():
    # Show which copy is running, then always ask for the port first
    print(f"執行檔案：{os.path.abspath(__file__)}")
    com_port = select_com_port()
    if com_port is None:
        print("程式結束")
        return

    # Bind UDP first: if the port is busy, the motors are never enabled
    try:
        receiver = ErrorReceiver()
    except OSError as e:
        print(f"UDP {UDP_PORT} 無法使用，請先關閉其他 PID 程式：{e}")
        return

    motor = None
    gimbal = None
    reporter = ModeReporter()

    try:
        motor = QuietZDTMotor(com_port, timeout=0.1)
        gimbal = Gimbal(motor)
        gimbal.enable()
        time.sleep(0.5)
        gimbal.set_pan_home()

        print(f"馬達已啟用，Tilt 即將移動 {HOME_STEPS} 步（Space / Q 取消）")
        if not gimbal.move_to_home():
            print("已取消")
            return

        print_help()
        if control_loop(gimbal, receiver, reporter):
            reporter.report(False)      # Parking is not tracking
            gimbal.park()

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
        reporter.close()

        # Discard typed control keys, so they do not appear at the prompt
        while msvcrt.kbhit():
            msvcrt.getwch()
        print("程式結束")


if __name__ == "__main__":
    main()
