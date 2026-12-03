#!/usr/bin/env python3
"""PC/X3底盘台架：monitor只读，run显式启动固定轮速，退出run发送STOP。"""
import argparse
import math
import time

from protocol_codec import (Decoder, SPEEDS, STATE, START, STOP, TAKEOVER,
                            STATE_NAMES, FAULT_NAMES, encode_command, encode_targets)


class BenchLink:
    def __init__(self, serial_port):
        self.port = serial_port
        self.decoder = Decoder()
        self.speeds = None
        self.status = None
        self.status_at = 0.0
        self.speed_at = 0.0

    def command(self, command):
        self.port.write(encode_command(command))

    def targets(self, left, right):
        self.port.write(encode_targets(left, right))

    def poll(self):
        data = self.port.read(max(1, min(4096, self.port.in_waiting)))
        for frame in self.decoder.feed(data):
            if frame.kind == SPEEDS:
                self.speeds = frame.wheel_speeds()
                self.speed_at = time.monotonic()
            elif frame.kind == STATE:
                self.status = frame.state()
                self.status_at = time.monotonic()
                state, fault, command = self.status
                print(f"{STATE_NAMES.get(state, state):8} fault={FAULT_NAMES.get(fault, fault)} "
                      f"speed={self.speeds} mm/s last_cmd={command} bad_rx={self.decoder.bad_frames}", flush=True)

    def wait_for(self, predicate, timeout):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            self.poll()
            if self.status is not None and predicate(self.status):
                return
        raise RuntimeError("未收到预期状态确认；检查固件、接线和协议")


def positive(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("必须为正的有限数值")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="COM5或/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    modes = parser.add_subparsers(dest="mode", required=True)
    monitor = modes.add_parser("monitor", help="只读反馈，不发任何命令")
    monitor.add_argument("--duration", type=positive, default=10)
    run = modes.add_parser("run", help="先STOP确认，再START并发送固定轮速，结束STOP")
    run.add_argument("--left", type=int, default=80)
    run.add_argument("--right", type=int, default=80)
    run.add_argument("--duration", type=positive, default=3)
    run.add_argument("--period", type=positive, default=0.04)
    modes.add_parser("stop", help="立即停车并保持锁存")
    modes.add_parser("takeover", help="对正在运行的底盘请求本地减速停车")
    args = parser.parse_args()
    if args.mode == "run":
        if not 0 <= args.left <= 500 or not 0 <= args.right <= 500 or not 0.01 <= args.period <= 0.1:
            parser.error("轮速须0～500 mm/s，period须0.01～0.1秒")
    try:
        import serial
    except ImportError:
        parser.exit(1, "需要pyserial：python3 -m pip install pyserial==3.5\n")
    link = None
    try:
        with serial.Serial(args.port, args.baud, timeout=0.01, write_timeout=0.1) as port:
            link = BenchLink(port)
            port.reset_input_buffer()
            try:
                if args.mode == "monitor":
                    deadline = time.monotonic()+args.duration
                    while time.monotonic() < deadline:
                        link.poll()
                    if link.status is None:
                        raise RuntimeError("未收到状态；monitor未发送任何运动命令")
                elif args.mode == "run":
                    link.command(STOP)
                    link.wait_for(lambda s: s[2] == STOP and s[0] in (0, 3), 0.7)
                    # 清除旧反馈的匹配资格；只有新的RUN确认后才开始发目标。
                    link.status = None
                    link.command(START)
                    link.wait_for(lambda s: s[0] == 1 and s[1] == 0 and s[2] == START, 0.7)
                    deadline, next_send = time.monotonic()+args.duration, 0.0
                    while time.monotonic() < deadline:
                        now = time.monotonic()
                        if now >= next_send:
                            link.targets(args.left, args.right)
                            next_send = now+args.period
                        link.poll()
                        if link.status and link.status[0] != 1:
                            raise RuntimeError("底盘退出RUN，已停止测试")
                        if time.monotonic()-link.status_at > 0.3:
                            raise RuntimeError("底盘反馈中断，已停止发送运动目标")
                elif args.mode == "stop":
                    link.command(STOP)
                    link.status = None
                    link.wait_for(lambda s: s[2] == STOP and s[0] in (0, 3), 0.7)
                else:
                    takeover_at = time.monotonic()
                    link.command(TAKEOVER)
                    link.status = None
                    link.wait_for(lambda s: s[2] == TAKEOVER and s[0] in (0, 2), 0.7)
                    deadline = takeover_at+3.0
                    while time.monotonic() < deadline:
                        link.poll()
                        if (link.status and link.status[0] == 0 and link.speeds is not None
                                and time.monotonic()-link.speed_at < 0.3
                                and max(abs(v) for v in link.speeds) < 8):
                            print(f"接管耗时{time.monotonic()-takeover_at:.2f}s，状态停止且轮速低于8 mm/s；机械停稳仍需观察。")
                            break
                    else:
                        raise RuntimeError("接管后未确认低轮速，需检查实车")
            finally:
                if args.mode != "monitor":
                    # 不论正常结束、异常还是Ctrl+C，都尽力发送停车；失败由本地超时兜底。
                    for _ in range(3):
                        try:
                            link.command(STOP)
                            time.sleep(0.02)
                        except (serial.SerialException, OSError):
                            break
    except KeyboardInterrupt:
        print("测试已中断；运动模式已尝试发送STOP。")
        return 130
    except (serial.SerialException, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"底盘测试失败：{exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
