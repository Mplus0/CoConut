"""X3正式视觉→左右轮速→STM32。默认不驱动，导入无硬件操作。"""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import signal
import threading
import time

import cv2
import yaml
from camera import Camera
from controller import ControllerConfig, compute_targets, WheelTargets
from mission import Mission
from runtime import ControlSession, VisionWorker
from serial_link import SerialLink
from vision_adapter import create_tracker


class StatusPrinter:
    """终端阻塞不能阻塞40ms控制调度。"""
    def __init__(self, getter):
        self.getter = getter
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name='status', daemon=True)

    def _run(self):
        while not self.stop.is_set():
            try:
                print(json.dumps(self.getter(), ensure_ascii=False, allow_nan=False), flush=True)
            except (BrokenPipeError, OSError):
                return
            self.stop.wait(.5)

    def start(self):
        self.thread.start()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=.2)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('config.yaml'))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='检查配置和模块，不打开设备')
    mode.add_argument('--dry-run', action='store_true', help='摄像头+视觉+模拟目标，不打开串口')
    mode.add_argument('--drive', action='store_true', help='连接底盘并先停车；需另加--start才起步')
    parser.add_argument('--start', action='store_true', help='本次显式请求起步，条件满足后只发送一次START')
    parser.add_argument('--camera', type=int)
    parser.add_argument('--port', help='覆盖底盘串口设备名')
    parser.add_argument('--duration', type=float, default=0, help='运行秒数；0为等待Ctrl+C')
    parser.add_argument('--quiet', action='store_true')
    args = parser.parse_args(argv)
    if args.start and not args.drive:
        parser.error('--start仅能与--drive一起使用')
    if not (args.check or args.dry_run or args.drive):
        parser.error('请选择--check、--dry-run或--drive；不默认启动设备')
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error('duration必须是非负有限数')
    cfg = yaml.safe_load(args.config.read_text())
    if args.camera is not None:
        cfg['camera']['source'] = args.camera
    if args.port:
        cfg['serial']['chassis_port'] = args.port
    camera = worker = link = printer = None
    stopping = threading.Event()
    handlers = {}
    try:
        control = ControllerConfig.from_mapping(cfg)
        mission = Mission(cfg)
        # 构造不打开设备；同时校验视觉和地面配置并建立一次投影缓存。
        tracker = create_tracker(cfg, args.config.resolve().parent)
        period = cfg['serial']['command_period_ms'] / 1000
        gap = cfg['runtime']['max_control_gap_ms'] / 1000
        if not .01 <= period <= .1 or not period < gap < .3:
            raise ValueError('发送周期/控制期限设置无效')
        if args.check:
            print(f'模块/配置有效；视觉={getattr(tracker, "backend", "legacy")}，差速控制、底盘协议已接入。未打开摄像头或串口。')
            return 0
        cv2.setNumThreads(1)
        for sig in (signal.SIGINT, signal.SIGTERM):
            handlers[sig] = signal.signal(sig, lambda *_: stopping.set())
        camera = Camera(cfg).start()
        worker = VisionWorker(camera, tracker).start()
        session = None
        if args.drive:
            link = SerialLink().open(cfg['serial']['chassis_port'], cfg['serial']['baudrate'])
            session = ControlSession(cfg, link, time.monotonic(), request_start=args.start)
        shared = {'status': dict(mode='drive_waiting_stop' if args.drive else 'dry_run', motor_enabled=False)}
        if not args.quiet:
            printer = StatusPrinter(lambda: shared['status'])
            printer.start()
        started, next_status = time.monotonic(), 0.
        while not stopping.is_set():
            now = time.monotonic()
            if args.duration and now-started >= args.duration:
                break
            observation = worker.latest()
            decision = session.tick(observation, now) if session else None
            if now >= next_status:
                r = observation.result
                age = now-observation.captured_at
                fresh = 0 <= age <= mission.max_age and not observation.error
                targets = (session.targets if session else
                           compute_targets(r, control, observation.frame_width) if fresh else WheelTargets())
                shared['status'] = dict(
                    mode='drive' if session else 'dry_run', frame=observation.sequence,
                    visual_backend=getattr(tracker, 'backend', 'legacy'),
                    reference_reason=getattr(r, 'reason', None),
                    start_gap_mm=getattr(r, 'start_gap_mm', None),
                    capture_age_ms=age*1000 if math.isfinite(age) else None,
                    algorithm_ms=observation.algorithm_ms,
                    vision_mode=getattr(r, 'mode', None),
                    reference_valid=getattr(r, 'reference_path_valid', False),
                    control_reference_valid=getattr(r, 'control_reference_valid', False),
                    effective_lookahead_mm=getattr(r, 'effective_lookahead_mm', 0),
                    geometry_approximate=getattr(r, 'ground_geometry_approximate', True),
                    targets=asdict(targets), state=decision.state.value if decision else 'idle',
                    reason=decision.reason if decision else 'preview_only',
                    error=observation.error or camera.error,
                    telemetry=(dict(state=link.telemetry.state, fault=link.telemetry.fault,
                                    left_mm_s=link.telemetry.left_mm_s, right_mm_s=link.telemetry.right_mm_s,
                                    feedback_fresh=link.telemetry.fresh(now, mission.timeout)) if link else None))
                next_status = now+.25
            stopping.wait(.005)
        return 0
    except (ValueError, RuntimeError, OSError) as error:
        print(f'运行终止：{error}', flush=True)
        return 1
    finally:
        # 串口停车优先，不等待视觉、摄像头或终端退出。
        if link is not None:
            link.close()
        if worker is not None:
            worker.close()
        if camera is not None:
            camera.close()
        if printer is not None:
            printer.close()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
