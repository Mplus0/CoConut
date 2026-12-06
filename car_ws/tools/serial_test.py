"""Explicit bench checks for the installed legacy offset protocol; no import side effects."""
import argparse
import json
from pathlib import Path
import signal
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from stm32.tools.protocol_codec import Decoder, SPEEDS, STATE


def legacy_command(code):
    if code not in (1, 2):
        raise ValueError('旧固件这里只验收 START/STOP')
    return bytes((0xAB, code, code ^ 0xFF, 0x55))


def legacy_offset(offset):
    if type(offset) is not int or not -100 <= offset <= 100:
        raise ValueError('架空偏差限幅 ±100；不是轮速')
    return b'\xAA' + struct.pack('>hh', offset, 0) + b'\x55'


class LegacyDecoder:
    """No checksum exists; expose raw status and both endian interpretations, without inventing fault/ACK."""
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        rows = []
        while self.buffer:
            if self.buffer[0] != 0xBB:
                del self.buffer[0]
            elif len(self.buffer) < 7:
                break
            elif self.buffer[6] != 0x55:
                del self.buffer[0]
            else:
                raw = bytes(self.buffer[:7]); del self.buffer[:7]
                rows.append(dict(protocol='legacy7', state_raw=raw[1],
                                 speeds_le=struct.unpack('<hh', raw[2:6]),
                                 speeds_be=struct.unpack('>hh', raw[2:6]), raw=raw.hex(' ')))
        return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('mode', choices=('monitor', 'stop', 'legacy-run', 'legacy-lock-test'))
    parser.add_argument('--duration', type=float, default=1.)
    parser.add_argument('--offset', type=int, default=0)
    args = parser.parse_args(argv)
    if not 0 < args.duration <= 10 or not -100 <= args.offset <= 100:
        parser.error('duration须0～10秒，offset须±100以内')
    if args.mode in ('legacy-run', 'legacy-lock-test') and args.duration > 2:
        parser.error('运动/锁存测试最多2秒')
    import serial
    decoder, v9 = LegacyDecoder(), Decoder()
    rows, samples, handlers = [], [], {}
    stopped = False
    def interrupted(*_):
        nonlocal stopped
        stopped = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        handlers[sig] = signal.signal(sig, interrupted)
    try:
        with serial.Serial(args.port, args.baud, timeout=.01, write_timeout=.1, exclusive=True) as port:
            port.reset_input_buffer()
            def poll():
                data = port.read(max(1, min(4096, port.in_waiting)))
                found = decoder.feed(data)
                for frame in v9.feed(data):
                    if frame.kind == SPEEDS:
                        found.append(dict(protocol='v9', speeds=frame.wheel_speeds()))
                    elif frame.kind == STATE:
                        found.append(dict(protocol='v9', state=frame.state()))
                rows.extend(found)
                return found
            def halt():
                for _ in range(5):
                    try:
                        port.write(legacy_command(2))
                    except (OSError, serial.SerialException):
                        break
                    time.sleep(.02)
            try:
                # Gather stationary baseline before any START. monitor sends nothing.
                if args.mode != 'monitor':
                    halt()
                    until=time.monotonic()+.4
                    while time.monotonic()<until and not stopped: poll()
                if args.mode in ('legacy-run', 'legacy-lock-test'):
                    if stopped:
                        raise RuntimeError('已请求中断，保持停车')
                    baseline=[r for r in rows if r['protocol']=='legacy7']
                    if len(baseline)<2 or any(r['speeds_le'] != (0, 0) for r in baseline[-2:]):
                        raise RuntimeError('未取得连续零速旧协议基线，禁止动作')
                    if args.mode=='legacy-run':
                        port.write(legacy_command(1))
                start, next_send=time.monotonic(), 0.
                while time.monotonic()-start<args.duration and not stopped:
                    now=time.monotonic()
                    if args.mode in ('legacy-run', 'legacy-lock-test') and now>=next_send:
                        port.write(legacy_offset(args.offset)); next_send=now+.04
                    for row in poll():
                        samples.append(dict(row, elapsed_s=round(time.monotonic()-start,3)))
            finally:
                if args.mode!='monitor':
                    halt()
                    until=time.monotonic()+.6
                    while time.monotonic()<until: poll()
            print(json.dumps(dict(mode=args.mode, offset=args.offset, duration=args.duration,
                                  motion_samples=samples, final=rows[-5:],
                                  stop_frames_sent=args.mode!='monitor'),ensure_ascii=False),flush=True)
    finally:
        for sig,handler in handlers.items(): signal.signal(sig,handler)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
