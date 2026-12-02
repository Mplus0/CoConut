#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
视觉端模拟器 —— 让成员A 在没有成员B 的情况下也能测完整条链路。

用法（PC 或 Jetson 都行，需要 pyserial）：
    pip install pyserial
    python vision_sim.py --port COM5            # Windows
    python vision_sim.py --port /dev/ttyUSB0    # Linux / Jetson

它会做三件事：
 1. 50Hz 持续发送 0xAA 偏差帧（正弦摆动，模拟车在赛道上来回偏）；
 2. 第 3 秒起每隔 5 秒打印一次收到的上行状态帧；
 3. 按 Ctrl+C 前一直跑。想测停车指令就加 --stop-after 10（10 秒后发停车帧）。

协议（与 README 第 5 节一致，v2 = 6 字节帧）：
    下行 传感器帧：AA + err高8位 + err低8位 + head高8位 + head低8位 + 55
                    （err 为 int16 有符号，head = 角度×100）
    下行 丢线哨兵：AA 7F FF 7F FF 55                  （err = 0x7FFF = 32767）
    下行 指令帧：  AB + cmd + (~cmd & 0xFF) + 55      （01=起步 02=停车）
    上行 状态帧：  BB + state + vl高 + vl低 + vr高 + vr低 + 55
"""

import argparse
import math
import struct
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("缺少 pyserial：pip install pyserial")

TAIL = 0x55


def _i16(v: int) -> int:
    return max(-32768, min(32767, int(v)))


def frame_sensor(err: int, heading_deg: float = 0.0) -> bytes:
    """6 字节传感器帧：AA err(2) head(2) 55。heading_deg 单位是度，发出去时 ×100。"""
    e = _i16(err)
    h = _i16(int(round(heading_deg * 100.0)))
    return bytes([0xAA,
                  (e >> 8) & 0xFF, e & 0xFF,
                  (h >> 8) & 0xFF, h & 0xFF,
                  TAIL])


def frame_lost() -> bytes:
    """丢线哨兵：偏差和航向两个字段全填 0x7FFF。"""
    return bytes([0xAA, 0x7F, 0xFF, 0x7F, 0xFF, TAIL])


def frame_cmd(cmd: int) -> bytes:
    return bytes([0xAB, cmd & 0xFF, (~cmd) & 0xFF, TAIL])


def parse_telemetry(buf: bytearray):
    """从接收缓冲里找出所有 BB ... 55 的帧，返回 (state, vl, vr) 列表。"""
    out = []
    while True:
        try:
            i = buf.index(0xBB)
        except ValueError:
            buf.clear()
            return out
        if len(buf) < i + 7:
            del buf[:i]
            return out
        chunk = bytes(buf[i:i + 7])
        if chunk[6] != TAIL:
            del buf[:i + 1]
            continue
        state = chunk[1]
        vl = struct.unpack(">h", chunk[2:4])[0]
        vr = struct.unpack(">h", chunk[4:6])[0]
        out.append((state, vl, vr))
        del buf[:i + 7]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="串口号，如 COM5 或 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--amp", type=int, default=200, help="偏差摆幅（±）")
    ap.add_argument("--heading-amp", type=float, default=25.0,
                    help="航向角摆幅（度，±），模拟车头歪斜；0 = 一直发 0 度")
    ap.add_argument("--hz", type=float, default=0.3, help="摆动频率")
    ap.add_argument("--rate", type=float, default=50.0, help="发送频率")
    ap.add_argument("--stop-after", type=float, default=0.0,
                    help="多少秒后发一次停车帧（0 = 不停车）")
    ap.add_argument("--lost-every", type=float, default=0.0,
                    help="每 N 秒模拟一次丢线（后半周期发 0x7FFF 哨兵），0 = 不模拟")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0)
    print(f"已打开 {args.port} @ {args.baud}，开始发送偏差帧（Ctrl+C 停止）")

    rx = bytearray()
    t0 = time.time()
    next_tx = t0
    last_print = 0.0
    stopped = False

    try:
        while True:
            now = time.time()
            elapsed = now - t0

            if args.stop_after > 0 and elapsed > args.stop_after and not stopped:
                ser.write(frame_cmd(0x02))
                print(f"[{elapsed:6.2f}s] 已发送停车帧 AB 02 FD 55")
                stopped = True

            if now >= next_tx:
                if args.lost_every > 0 and (elapsed % (args.lost_every * 2)) > args.lost_every:
                    # 模拟"B 看不到线"：发哨兵，A 应该降速找线而不是当成偏差 0
                    ser.write(frame_lost())
                else:
                    err = int(args.amp * math.sin(2 * math.pi * args.hz * elapsed))
                    # 航向用另一个相位，模拟"车头已经歪了但画面里黑块还没跑到边上"
                    hdg = args.heading_amp * math.sin(2 * math.pi * args.hz * elapsed + math.pi / 3)
                    ser.write(frame_sensor(err, hdg))
                next_tx += 1.0 / args.rate

            data = ser.read(256)
            if data:
                rx.extend(data)
                for state, vl, vr in parse_telemetry(rx):
                    if now - last_print > 0.5:
                        names = {0: "IDLE", 1: "RUN", 2: "FAULT"}
                        print(f"[{elapsed:6.2f}s] rx: state={names.get(state, state)} "
                              f"vl={vl:5d} vr={vr:5d} mm/s")
                        last_print = now

            time.sleep(0.001)
    except KeyboardInterrupt:
        print("\n退出，发送一次停车帧")
        ser.write(frame_cmd(0x02))
        ser.close()


if __name__ == "__main__":
    main()
