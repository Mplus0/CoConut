"""X3侧语音接口，复用原STM32的四字节模块协议。

纯编解码已实现；实际串口与底盘串口分开。导入不连接设备。
后续识别、应答及LLM都在X3，识别出的事件统一交mission处理。
"""
from enum import IntEnum


class VoiceEvent(IntEnum):
    START = 1
    STOP = 2
    TAKEOVER = 3
    CYCLE = 4
    SLOW = 5


def encode_reply(command: int) -> bytes:
    """AA 55 CMD CHK；播报编号须核对，不假设与识别事件相同。"""
    if not 0 <= command <= 255:
        raise ValueError("播报编号必须是0～255")
    return bytes((0xAA, 0x55, command, 0xAA ^ 0x55 ^ command))


class VoiceParser:
    """支持分段输入、噪声和连续帧，只接受原模块01～05命令。"""
    def __init__(self):
        self._buffer = bytearray()

    def feed(self, data: bytes):
        events = []
        for byte in data:
            self._buffer.append(byte)
            while self._buffer:
                if self._buffer[0] != 0xAA:
                    del self._buffer[0]
                elif len(self._buffer) < 2:
                    break
                elif self._buffer[1] != 0x55:
                    del self._buffer[0]
                elif len(self._buffer) < 4:
                    break
                else:
                    command, checksum = self._buffer[2:4]
                    if checksum != (0xAA ^ 0x55 ^ command):
                        del self._buffer[0]
                        continue
                    if command in VoiceEvent._value2member_map_:
                        events.append(VoiceEvent(command))
                    del self._buffer[:4]
        return events


class VoiceModule:
    def open(self, port, baudrate=9600):
        raise NotImplementedError("语音模块串口待接入，先核对接线和词条")

    def poll(self):
        raise NotImplementedError("非阻塞读取语音事件待实现")

    def reply(self, command):
        raise NotImplementedError("播报发送与模块编号映射待实现")

    def close(self):
        raise NotImplementedError("语音串口关闭待实现")
