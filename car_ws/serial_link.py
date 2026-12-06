"""底盘轮速协议的非阻塞适配；仅open显式打开端口，唯一写入者为控制循环。"""
from dataclasses import dataclass, replace
from pathlib import Path
import sys
import time

# 复用仓库唯一协议实现，兼容python car_ws/main.py和在car_ws内运行。
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from stm32.tools.protocol_codec import (Decoder, SPEEDS, STATE, START, STOP, TAKEOVER,
                                      encode_command, encode_targets)


@dataclass(frozen=True)
class Telemetry:
    state: int = -1
    fault: int = -1
    last_command: int = 0
    left_mm_s: float = 0
    right_mm_s: float = 0
    state_at: float = -float('inf')
    speed_at: float = -float('inf')
    generation: int = 0

    def fresh(self, now, timeout):
        return (0 <= now-self.state_at <= timeout and 0 <= now-self.speed_at <= timeout)


class SerialLink:
    def __init__(self, transport=None, clock=time.monotonic):
        self.port = transport
        self.clock = clock
        self.decoder = Decoder()
        self.telemetry = Telemetry()
        self.last_rx = None

    def open(self, port, baudrate=115200):
        if self.port is not None:
            raise RuntimeError('串口已经打开')
        import serial
        self.port = serial.Serial(port, baudrate, timeout=0, write_timeout=0.02, exclusive=True)
        self.port.reset_input_buffer()
        return self

    def _write(self, frame):
        if self.port is None:
            raise RuntimeError('串口未打开')
        if self.port.write(frame) != len(frame):
            raise OSError('底盘帧未完整写入')

    def send_targets(self, targets):
        self._write(encode_targets(targets.left_mm_s, targets.right_mm_s))

    def send_command(self, command):
        self._write(encode_command(command))

    def read_status(self, now=None):
        now = self.clock() if now is None else now
        # 半帧超时与STM32一致；坏帧/噪声不刷新反馈新鲜度。
        if self.last_rx is not None and now-self.last_rx >= .1:
            self.decoder.buffer.clear()
        data = self.port.read(min(512, self.port.in_waiting)) if self.port is not None else b''
        if data:
            self.last_rx = now
        for frame in self.decoder.feed(data):
            if frame.kind == SPEEDS:
                left, right = frame.wheel_speeds()
                self.telemetry = replace(self.telemetry, left_mm_s=left, right_mm_s=right, speed_at=now)
            elif frame.kind == STATE:
                try:
                    state, fault, command = frame.state()
                except ValueError:
                    continue
                if state not in range(4) or fault not in range(7) or command not in range(4):
                    continue
                self.telemetry = replace(self.telemetry, state=state, fault=fault,
                                         last_command=command, state_at=now,
                                         generation=self.telemetry.generation+1)
        return self.telemetry

    def close(self):
        if self.port is None:
            return
        try:
            # 最佳努力停车；链路失效还由STM32本地300ms超时兜底。
            for _ in range(3):
                try:
                    self.send_command(STOP)
                    time.sleep(.01)
                except (OSError, RuntimeError):
                    break
        finally:
            self.port.close()
            self.port = None
