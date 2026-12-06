"""采集/视觉与40ms控制分离；串口仅在控制循环访问。"""
from dataclasses import dataclass
import threading
import time
from controller import compute_targets, WheelTargets
from mission import Mission, MissionState
from serial_link import START, STOP


@dataclass(frozen=True)
class Observation:
    result: object = None
    captured_at: float = -float('inf')
    finished_at: float = 0.
    sequence: int = -1
    frame_width: int = 640
    algorithm_ms: float = 0.
    error: str = ''


class VisionWorker:
    def __init__(self, camera, tracker):
        self.camera, self.tracker = camera, tracker
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.observation = Observation()
        self.thread = threading.Thread(target=self._run, name='vision', daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        sequence = -1
        while not self.stop.is_set():
            frame = self.camera.wait(sequence)
            if frame is None or frame.sequence == sequence:
                continue
            sequence = frame.sequence
            start = time.monotonic()
            try:
                result = self.tracker.analyze(frame.image, now=frame.captured_at)
                observation = Observation(result, frame.captured_at, time.monotonic(), sequence,
                                          frame.image.shape[1], (time.monotonic()-start)*1000)
            except Exception as error:
                observation = Observation(sequence=sequence, error=str(error))
            with self.lock:
                self.observation = observation

    def latest(self):
        with self.lock:
            return self.observation

    def close(self):
        self.stop.set()
        self.thread.join(timeout=.5)


class ControlSession:
    """先STOP确认，再允许一次显式START；恢复图像不重发START。"""
    def __init__(self, config, link, now, request_start=False):
        self.config, self.link = config, link
        self.mission = Mission(config)
        self.period = config.get('serial', {}).get('command_period_ms', 40) / 1000
        if not .01 <= self.period <= .1:
            raise ValueError('发送周期须为10～100ms')
        self.control_deadline = config.get('runtime', {}).get('max_control_gap_ms', 100) / 1000
        if not self.period < self.control_deadline < .3:
            raise ValueError('控制调度期限须大于发送周期并小于300ms')
        self.ready = False
        self.initial_at = now
        self.request_start = request_start
        self.next_control = now
        self.last_tick = now
        self.stop_generation = link.telemetry.generation
        self.stop_pending = now
        self.stop_sent_at = now
        self.targets = WheelTargets()
        self.decision = None
        link.send_command(STOP)

    def tick(self, observation, now):
        telemetry = self.link.read_status(now)
        if self.stop_pending is not None:
            if (telemetry.generation > self.stop_generation and telemetry.last_command == STOP and
                    telemetry.state in (0, 3) and telemetry.fresh(now, self.mission.timeout)):
                self.stop_pending = None
                self.ready = True
            else:
                if now-self.stop_pending > .7:
                    raise RuntimeError('未收到停车确认，禁止起步')
                if now-self.stop_sent_at >= .1:
                    self.link.send_command(STOP)
                    self.stop_sent_at = now
                return self.decision
        if now < self.next_control:
            return self.decision
        late = now-self.last_tick > self.control_deadline
        self.last_tick, self.next_control = now, now+self.period
        if (self.mission.state in (MissionState.IDLE, MissionState.STOPPED, MissionState.FAULT)
                and telemetry.state in (1, 2)):
            self.request_start = False
            self.decision = self.mission.stop('unexpected_chassis_motion', True)
            self.targets = WheelTargets()
            self.link.send_command(STOP)
            self.stop_pending = self.stop_sent_at = now
            self.stop_generation = telemetry.generation
            return self.decision
        event = None
        if self.request_start:
            # 仅等待本次命令的初始可用帧；失败后不会自动重试。
            if now-self.initial_at > 5.:
                raise RuntimeError('5秒内未获得起步参考，保持停车')
            from controller import usable_reference
            if (0 <= now-observation.captured_at <= self.mission.max_age and
                    usable_reference(observation.result, self.mission.control)):
                event = START
                self.request_start = False
        if observation.error or (late and self.mission.state in
                                 (MissionState.STARTING, MissionState.RUNNING)):
            self.decision = self.mission.stop('vision_error' if observation.error else 'control_schedule_late', True)
        else:
            self.decision = self.mission.update(observation.result, telemetry, event, now,
                                               captured_at=observation.captured_at,
                                               sequence=observation.sequence)
        self.targets = WheelTargets()
        if self.decision.command is not None:
            self.link.send_command(self.decision.command)
            if self.decision.command == STOP:
                self.request_start = False
                self.stop_pending = self.stop_sent_at = now
                self.stop_generation = telemetry.generation
        if self.decision.send_targets:
            self.targets = compute_targets(observation.result, self.mission.control, observation.frame_width)
            self.link.send_targets(self.targets)
        return self.decision
