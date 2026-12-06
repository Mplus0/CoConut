"""底盘9字节协议纯编解码，可用于PC/X3；不导入串口库、不打开硬件。"""
from dataclasses import dataclass
import struct

TARGETS, COMMAND, SPEEDS, STATE = 0x01, 0x02, 0x81, 0x82
START, STOP, TAKEOVER = 1, 2, 3
STATE_NAMES = {0: "IDLE", 1: "RUN", 2: "STOPPING", 3: "FAULT"}
FAULT_NAMES = {0: "NONE", 1: "COMMAND_TIMEOUT", 2: "CONTROL_GAP", 3: "UART",
               4: "ENCODER_REVERSE", 5: "STALL_OR_NO_ENCODER", 6: "MOTION_DISABLED"}


def encode(kind, data):
    data = bytes(data)
    if len(data) != 4 or not 0 <= kind <= 255:
        raise ValueError("类型须为字节，正文必须4字节")
    check = kind
    for value in data:
        check ^= value
    return bytes((0xAA, 0x55, kind))+data+bytes((check, 0x0D))


def encode_targets(left, right):
    if type(left) is not int or type(right) is not int or not 0 <= left <= 500 or not 0 <= right <= 500:
        raise ValueError("当前固件只接受0～500 mm/s整数目标")
    return encode(TARGETS, struct.pack("<hh", left, right))


def encode_command(command):
    if command not in (START, STOP, TAKEOVER):
        raise ValueError("未知底盘命令")
    return encode(COMMAND, bytes((command, 0, 0, 0)))


@dataclass(frozen=True)
class Frame:
    kind: int
    data: bytes

    def wheel_speeds(self):
        if self.kind != SPEEDS:
            raise ValueError("不是轮速反馈")
        return struct.unpack("<hh", self.data)

    def state(self):
        if self.kind != STATE or self.data[3] != 0:
            raise ValueError("不是有效状态反馈")
        return tuple(self.data[:3])  # state,fault,last_accepted_command


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_frames = 0

    def feed(self, data):
        frames = []
        for byte in data:
            self.buffer.append(byte)
            while self.buffer:
                if self.buffer[0] != 0xAA or (len(self.buffer) >= 2 and self.buffer[1] != 0x55):
                    del self.buffer[0]
                    continue
                if len(self.buffer) < 9:
                    break
                check = 0
                for value in self.buffer[2:7]:
                    check ^= value
                if self.buffer[7] != check or self.buffer[8] != 0x0D:
                    self.bad_frames += 1
                    del self.buffer[0]
                    continue
                frames.append(Frame(self.buffer[2], bytes(self.buffer[3:7])))
                del self.buffer[:9]
        return frames

# Online tuning extension; coefficients are unsigned thousandths, RAM only.
PID_SET, PID_GET, SAMPLE = 0x03, 0x04, 0x05
PID_ACK, PID_VALUE, PID_ERROR = 0x83, 0x84, 0x85
SAMPLE_TARGETS, SAMPLE_DUTY, SAMPLE_TIME = 0x86, 0x87, 0x88
PID_LIMITS = (20., 50., 2.)


def encode_pid(side, coefficient, value=None):
    import math
    if type(side) is not int or side not in (0, 1) or type(coefficient) is not int or coefficient not in (0, 1, 2):
        raise ValueError('side须0/1，coefficient须0(P)/1(I)/2(D)')
    if value is None:
        return encode(PID_GET, bytes((side, coefficient, 0, 0)))
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 <= value <= PID_LIMITS[coefficient]:
        raise ValueError('PID系数越界或不是有限数值')
    milli = round(value * 1000)
    return encode(PID_SET, bytes((side, coefficient)) + struct.pack('<H', milli))


def encode_sample():
    return encode(SAMPLE, bytes(4))
