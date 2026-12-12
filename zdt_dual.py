
# ============================================================
# zdt_dual.py
#
# ZDT EMM V5 Dual Motor Controller
# Python 3.8 / Windows 11 / pyserial 3.5
#
# Single TTL UART
# Motor 1 : Address 1
# Motor 2 : Address 2
#
# Functions:
#   1. Serial communication
#   2. Motor enable / disable
#   3. Position control
#   4. Velocity control
#   5. Synchronous start
#   6. Motor stop
#   7. Read motor position
#   8. Read both motor positions
#   9. Continuous position monitoring
# ============================================================

import serial
import time
import threading


class ZDTDualMotor:

    # ========================================================
    # 1. 初始化
    # ========================================================

    def __init__(
        self,
        port="COM12",
        baudrate=115200,
        timeout=0.5
    ):

        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout

        self.lock = threading.RLock()

        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout
        )

        print("================================")
        print("ZDT Dual Motor Controller")
        print("Port:", port)
        print("Baudrate:", baudrate)
        print("================================")


    # ========================================================
    # 2. 傳送命令與接收回覆
    # ========================================================

    def send_command(
        self,
        data,
        wait_response=True
    ):

        with self.lock:

            packet = bytes(data)

            self.ser.reset_input_buffer()

            print(
                "TX:",
                packet.hex(" ").upper()
            )

            self.ser.write(packet)
            self.ser.flush()

            if not wait_response:
                return None

            response = self.ser.read_until(
                b"\x6B",
                size=64
            )

            if response:

                print(
                    "RX:",
                    response.hex(" ").upper()
                )

            else:

                print("RX: TIMEOUT")

            return response


    # ========================================================
    # 3. 檢查回覆
    # ========================================================

    def check_response(
        self,
        response,
        address,
        function
    ):

        if not response:

            raise RuntimeError(
                "Motor {} response timeout".format(
                    address
                )
            )

        if len(response) < 4:

            raise RuntimeError(
                "Invalid response: {}".format(
                    response.hex(" ")
                )
            )

        if response[0] != address:

            raise RuntimeError(
                "Wrong motor address"
            )

        if response[1] != function:

            raise RuntimeError(
                "Wrong function code"
            )

        if response[-1] != 0x6B:

            raise RuntimeError(
                "Invalid frame ending"
            )

        if response[2] != 0x02:

            raise RuntimeError(
                "Motor {} command failed: {}".format(
                    address,
                    response.hex(" ")
                )
            )

        print(
            "Motor {} OK".format(address)
        )


    # ========================================================
    # 4. 馬達使能 / 關閉使能
    # ========================================================

    def motor_enable(
        self,
        address,
        state=True,
        sync=False
    ):

        cmd = [
            address,
            0xF3,
            0xAB,
            0x01 if state else 0x00,
            0x01 if sync else 0x00,
            0x6B
        ]

        response = self.send_command(cmd)

        self.check_response(
            response,
            address,
            0xF3
        )


    # ========================================================
    # 5. 位置控制
    # ========================================================

    def position_control(
        self,
        address,
        direction,
        velocity,
        acceleration,
        pulses,
        relative=True,
        sync=True
    ):

        if direction not in (0, 1):

            raise ValueError(
                "direction must be 0 or 1"
            )

        if not 0 <= velocity <= 65535:

            raise ValueError(
                "velocity out of range"
            )

        if not 0 <= acceleration <= 255:

            raise ValueError(
                "acceleration out of range"
            )

        if not 0 <= pulses <= 0xFFFFFFFF:

            raise ValueError(
                "pulses out of range"
            )

        vel = int(velocity).to_bytes(
            2,
            "big"
        )

        pulse = int(pulses).to_bytes(
            4,
            "big"
        )

        # 位置模式旗標
        # 0 = 相對位置
        # 1 = 絕對位置
        raF = 0 if relative else 1

        # 同步暫存旗標
        # 1 = 等待同步觸發
        snF = 1 if sync else 0

        cmd = [
            address,
            0xFD,
            direction,
            vel[0],
            vel[1],
            acceleration
        ]

        cmd.extend(pulse)

        cmd.extend([
            raF,
            snF,
            0x6B
        ])

        response = self.send_command(cmd)

        self.check_response(
            response,
            address,
            0xFD
        )


    # ========================================================
    # 6. 速度控制
    # ========================================================

    def velocity_control(
        self,
        address,
        direction,
        velocity,
        acceleration,
        sync=False
    ):

        if direction not in (0, 1):

            raise ValueError(
                "direction must be 0 or 1"
            )

        if not 0 <= velocity <= 65535:

            raise ValueError(
                "velocity out of range"
            )

        if not 0 <= acceleration <= 255:

            raise ValueError(
                "acceleration out of range"
            )

        vel = int(velocity).to_bytes(
            2,
            "big"
        )

        cmd = [
            address,
            0xF6,
            direction,
            vel[0],
            vel[1],
            acceleration,
            0x01 if sync else 0x00,
            0x6B
        ]

        response = self.send_command(cmd)

        self.check_response(
            response,
            address,
            0xF6
        )


    # ========================================================
    # 7. 雙馬達同步啟動
    # ========================================================

    def synchronous_start(self):

        cmd = [
            0x00,
            0xFF,
            0x66,
            0x6B
        ]

        response = self.send_command(cmd)

        self.check_response(
            response,
            1,
            0xFF
        )


    # ========================================================
    # 8. 停止馬達
    # ========================================================

    def motor_stop(
        self,
        address,
        sync=False
    ):

        cmd = [
            address,
            0xFE,
            0x98,
            0x01 if sync else 0x00,
            0x6B
        ]

        response = self.send_command(cmd)

        self.check_response(
            response,
            address,
            0xFE
        )


    # ========================================================
    # 9. 讀取單台馬達位置
    # ========================================================

    def read_position(self, address):

        cmd = [
            address,
            0x36,
            0x6B
        ]

        response = self.send_command(cmd)

        if not response:

            raise RuntimeError(
                "Motor {} position read timeout".format(
                    address
                )
            )

        if len(response) < 8:

            raise RuntimeError(
                "Invalid position response: {}".format(
                    response.hex(" ")
                )
            )

        if response[0] != address:

            raise RuntimeError(
                "Wrong motor address"
            )

        if response[1] != 0x36:

            raise RuntimeError(
                "Wrong position function code"
            )

        if response[-1] != 0x6B:

            raise RuntimeError(
                "Invalid frame ending"
            )

        # 位置正負號
        sign = response[2]

        # 4 bytes Big Endian
        position_raw = int.from_bytes(
            response[3:7],
            byteorder="big",
            signed=False
        )

        # 依原始 Pico 範例換算角度
        angle = (
            position_raw * 360.0 / 65536.0
        )

        if sign != 0:
            angle = -angle

        return angle


    # ========================================================
    # 10. 讀取兩台馬達位置
    # ========================================================

    def read_both_positions(self):

        pos1 = self.read_position(1)

        pos2 = self.read_position(2)

        return pos1, pos2


    # ========================================================
    # 11. 連續位置監控
    # ========================================================

    def read_position_loop(
        self,
        interval=0.05
    ):

        try:

            while True:

                pos1, pos2 = (
                    self.read_both_positions()
                )

                print(
                    "\r"
                    "M1: {:9.3f} deg | "
                    "M2: {:9.3f} deg".format(
                        pos1,
                        pos2
                    ),
                    end="",
                    flush=True
                )

                time.sleep(interval)

        except KeyboardInterrupt:

            print(
                "\nPosition monitor stopped."
            )


    # ========================================================
    # 12. 關閉串口
    # ========================================================

    def close(self):

        with self.lock:

            if self.ser.is_open:

                self.ser.close()

                print(
                    "Serial closed:",
                    self.port
                )


    # ========================================================
    # 13. Context Manager
    # ========================================================

    def __enter__(self):

        return self


    def __exit__(
        self,
        exc_type,
        exc_value,
        traceback
    ):

        self.close()
