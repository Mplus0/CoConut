#!/usr/bin/env python3
"""v9 firmware only: read/set wheel PID while stopped, or record a bounded speed test."""
import argparse
import csv
import json
import math
import signal
from pathlib import Path
import struct
import time

from protocol_codec import (Decoder, SPEEDS, STATE, START, STOP, PID_ACK, PID_VALUE,
                            PID_ERROR, SAMPLE_TARGETS, SAMPLE_DUTY, SAMPLE_TIME,
                            encode_command, encode_targets, encode_pid, encode_sample)


class TuningLink:
    def __init__(self, port, clock=time.monotonic):
        self.port, self.clock = port, clock
        self.decoder = Decoder()
        self.state = self.speeds = None
        self.state_at = self.speed_at = -math.inf
        self.samples = []
        self.replies = []
        self.partial = []
        self.gains = {}
        self.sample_at = -math.inf

    def write(self, frame):
        if self.port.write(frame) != len(frame):
            raise OSError('串口短写')

    def poll(self):
        data = self.port.read(max(1, min(4096, self.port.in_waiting)))
        for frame in self.decoder.feed(data):
            now = self.clock()
            if frame.kind == SPEEDS:
                self.speeds, self.speed_at = frame.wheel_speeds(), now
            elif frame.kind == STATE:
                state = frame.state()
                if state[0] not in range(4) or state[1] not in range(7) or state[2] not in range(4):
                    raise RuntimeError('非法底盘状态')
                self.state, self.state_at = state, now
            elif frame.kind in (PID_ACK, PID_VALUE, PID_ERROR):
                self.replies.append(frame)
            # Strict group order discards partial/noisy snapshots rather than mixing times.
            order = (SPEEDS, STATE, SAMPLE_TARGETS, SAMPLE_DUTY, SAMPLE_TIME)
            if frame.kind == SPEEDS:
                self.partial = [frame]
            elif self.partial and frame.kind == order[len(self.partial)]:
                self.partial.append(frame)
                if frame.kind == SAMPLE_TIME:
                    speed, state, target, duty, stamp = self.partial
                    self.samples.append(dict(
                        tick_ms=struct.unpack('<I', stamp.data)[0],
                        left_mm_s=speed.wheel_speeds()[0], right_mm_s=speed.wheel_speeds()[1],
                        state=state.state()[0], fault=state.state()[1],
                        left_target_mm_s=struct.unpack('<hh', target.data)[0],
                        right_target_mm_s=struct.unpack('<hh', target.data)[1],
                        left_pwm=struct.unpack('<HH', duty.data)[0],
                        right_pwm=struct.unpack('<HH', duty.data)[1]))
                    self.sample_at = now
                    self.partial = []
            else:
                self.partial = []

    def fresh(self):
        now = self.clock()
        return 0 <= now-self.state_at <= .3 and 0 <= now-self.speed_at <= .3

    def wait(self, predicate, timeout=.8):
        until = self.clock()+timeout
        while self.clock() < until:
            self.poll()
            if predicate():
                return
        raise RuntimeError('等待新版固件响应超时；检查固件版本/串口')

    def stop(self):
        sent = self.clock()
        self.write(encode_command(STOP))
        self.wait(lambda: self.state_at >= sent and self.fresh() and self.state[0] in (0, 3)
                  and self.state[2] == STOP and max(map(abs, self.speeds)) < 8)

    def pid(self, side, coefficient, value=None):
        self.replies.clear()
        self.write(encode_pid(side, coefficient, value))
        kind = PID_VALUE if value is None else PID_ACK
        def matched():
            for reply in self.replies:
                if reply.kind == PID_ERROR and reply.data[1:3] == bytes((side, coefficient)):
                    raise RuntimeError(f'固件拒绝调参：原因码{reply.data[3]}（1=参数非法，2=未停车）')
                if reply.kind == kind and reply.data[:2] == bytes((side, coefficient)):
                    if value is None or struct.unpack('<H', reply.data[2:])[0] == round(value*1000):
                        return True
            return False
        self.wait(matched)
        reply = next(r for r in reversed(self.replies) if r.kind == kind and r.data[:2] == bytes((side, coefficient)))
        return struct.unpack('<H', reply.data[2:])[0]/1000

    def run(self, left, right, duration):
        self.stop()
        self.gains = {f'{name}_k{key}': self.pid(side, coefficient)
                      for side, name in enumerate(('left', 'right'))
                      for coefficient, key in enumerate(('p', 'i', 'd'))}
        self.samples.clear()
        self.write(encode_sample())
        self.wait(lambda: bool(self.samples) and self.fresh())
        sent = self.clock()
        self.write(encode_command(START))
        self.wait(lambda: self.state_at >= sent and self.fresh() and self.state == (1, 0, START), .2)
        start = last_send = self.clock()
        next_send = 0.
        while self.clock()-start < duration:
            now = self.clock()
            if now-last_send > .1:
                raise RuntimeError('控制调度超过100ms，终止测试')
            if now >= next_send:
                self.write(encode_targets(left, right))
                self.write(encode_sample())
                last_send, next_send = now, now+.04
            self.poll()
            if now-self.sample_at > .3:
                raise RuntimeError('调参采样中断，终止测试')
            if not self.fresh() or self.state != (1, 0, START):
                raise RuntimeError(f'反馈中断或底盘退出运行：{self.state}')
        self.stop()
        if not any(row['state'] == 1 for row in self.samples):
            raise RuntimeError('未收到运行阶段的完整采样')

    def close(self):
        try:
            for _ in range(3):
                try:
                    self.write(encode_command(STOP))
                    time.sleep(.02)
                except OSError:
                    break
        finally:
            self.port.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', required=True)
    p.add_argument('--baud', type=int, default=115200)
    sub = p.add_subparsers(dest='mode', required=True)
    sub.add_parser('get', help='只读两轮全部PID，不发启停命令')
    setting = sub.add_parser('set', help='先停车，再设置一个系数并读回核对')
    setting.add_argument('--side', choices=('left', 'right'), required=True)
    setting.add_argument('--coefficient', choices=('p', 'i', 'd'), required=True)
    setting.add_argument('--value', type=float, required=True)
    run = sub.add_parser('run', help='会转动轮子：显式启停、25Hz采样、保存CSV')
    run.add_argument('--left', type=int, default=80)
    run.add_argument('--right', type=int, default=80)
    run.add_argument('--duration', type=float, default=3.)
    run.add_argument('--csv', type=Path, required=True)
    args = p.parse_args()
    if args.mode == 'run' and (not math.isfinite(args.duration) or not 0 < args.duration <= 30 or
                               not 0 <= args.left <= 500 or not 0 <= args.right <= 500):
        p.error('duration须0～30秒，轮速须0～500 mm/s')
    if args.mode == 'set':
        side = ('left', 'right').index(args.side)
        coefficient = ('p', 'i', 'd').index(args.coefficient)
        try:
            encode_pid(side, coefficient, args.value)
        except ValueError as error:
            p.error(str(error))
    import serial
    output = None
    link = None
    previous_term = signal.getsignal(signal.SIGTERM)
    def terminate(*_):
        raise KeyboardInterrupt('SIGTERM')
    signal.signal(signal.SIGTERM, terminate)
    try:
        # Reserve the CSV before starting motion. Never silently overwrite an earlier run.
        if args.mode == 'run':
            output = args.csv.open('x', newline='')
        port = serial.Serial(args.port, args.baud, timeout=.005, write_timeout=.02, exclusive=True)
        link = TuningLink(port)
        port.reset_input_buffer()
        if args.mode == 'get':
            print(json.dumps({name: {key: link.pid(s, c) for c, key in enumerate(('p', 'i', 'd'))}
                              for s, name in enumerate(('left', 'right'))}))
        elif args.mode == 'set':
            link.stop()
            applied = link.pid(side, coefficient, args.value)
            readback = link.pid(side, coefficient)
            if readback != applied:
                raise RuntimeError('参数读回与ACK不一致')
            print(json.dumps(dict(side=args.side, coefficient=args.coefficient, applied=applied, storage='RAM')))
        else:
            link.run(args.left, args.right, args.duration)
            if not link.samples:
                raise RuntimeError('未收到完整调参采样组')
    except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as error:
        p.exit(1, f'调参终止：{error}\n')
    finally:
        try:
            if link is not None:
                if args.mode == 'get':
                    link.port.close()  # read-only mode must not send STOP
                else:
                    link.close()
        finally:
            if output is not None:
                try:
                    if link is not None and link.samples:
                        rows = [dict(row, left_goal_mm_s=args.left, right_goal_mm_s=args.right, **link.gains) for row in link.samples]
                        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
                        writer.writeheader(); writer.writerows(rows)
                        print(f'保存{len(link.samples)}组采样：{args.csv}')
                finally:
                    output.close()
            signal.signal(signal.SIGTERM, previous_term)
    return 0


if __name__ == '__main__':
    main()
