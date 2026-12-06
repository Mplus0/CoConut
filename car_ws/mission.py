"""唯一运动许可入口；显式起步、反馈确认、过期停车和终点事件。"""
from dataclasses import dataclass
from enum import Enum
import math
from controller import ControllerConfig, usable_reference
from serial_link import START, STOP, TAKEOVER


class MissionState(Enum):
    IDLE = 'idle'
    STARTING = 'starting'
    RUNNING = 'running'
    STOPPING = 'stopping'
    STOPPED = 'stopped'
    FAULT = 'fault'


@dataclass(frozen=True)
class Decision:
    state: MissionState
    command: object = None
    send_targets: bool = False
    reason: str = ''


class Mission:
    def __init__(self, config=None):
        config = config or {}
        self.control = ControllerConfig.from_mapping(config)
        m, runtime, serial = (config.get(k, {}) for k in ('mission', 'runtime', 'serial'))
        self.max_age = runtime.get('max_frame_age_ms', 200) / 1000
        self.timeout = serial.get('timeout_ms', 300) / 1000
        self.start_timeout = runtime.get('start_ack_ms', 200) / 1000
        self.min_finish_run = m.get('finish_min_run_s', 3.)
        self.crossing_mm = m.get('finish_crossing_distance_mm') or 0.
        self.takeover_limit = m.get('takeover_limit_ms', 3000) / 1000
        values = (self.max_age, self.timeout, self.start_timeout, self.min_finish_run, self.crossing_mm, self.takeover_limit)
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            raise ValueError('任务参数必须为有限数值')
        if not 0 < self.max_age < .3 or not 0 < self.timeout <= .3 or not 0 < self.start_timeout < .3:
            raise ValueError('画面/反馈/启动期限必须小于底盘300ms超时')
        if self.takeover_limit < 2.6:
            raise ValueError('接管期限不能短于STM32的2600ms减速')
        if min(self.min_finish_run, self.crossing_mm) < 0:
            raise ValueError('终点时间和距离不能为负')
        self.state = MissionState.IDLE
        self.reason = 'waiting_explicit_start'
        self.started_at = None
        self.command_at = 0.
        self.command_generation = -1
        self.lost_since = None
        self.last_frame = -1
        self.clear_finish_frames = 0
        self.finish_armed = False
        self.odometer_mm = 0.
        self.finish_at_mm = None
        self.last_speed_at = None

    def stop(self, reason, fault=False):
        fault = fault or self.state == MissionState.FAULT
        changed = self.state not in (MissionState.STOPPED, MissionState.FAULT)
        self.state = MissionState.FAULT if fault else MissionState.STOPPED
        self.reason = reason
        return Decision(self.state, STOP if changed else None, False, reason)

    def update(self, vision_result, telemetry, voice_event, now, *, captured_at=None, sequence=None):
        event = getattr(voice_event, 'value', voice_event)
        if event == STOP:
            return self.stop('explicit_stop')
        active = self.state in (MissionState.STARTING, MissionState.RUNNING, MissionState.STOPPING)
        if active and not telemetry.fresh(now, self.timeout):
            return self.stop('telemetry_stale', True)
        if self.state == MissionState.STOPPING:
            if telemetry.state == 3 or telemetry.fault:
                return self.stop('chassis_fault', True)
            if telemetry.generation > self.command_generation and telemetry.state == 0:
                return self.stop('takeover_complete')
            if now-self.command_at > self.takeover_limit:
                return self.stop('takeover_timeout', True)
            return Decision(self.state, reason='stm32_local_deceleration')
        fresh = captured_at is not None and 0 <= now-captured_at <= self.max_age
        usable = fresh and usable_reference(vision_result, self.control)
        if self.state in (MissionState.IDLE, MissionState.STOPPED, MissionState.FAULT):
            if event != START:
                return Decision(self.state, reason=self.reason)
            # 再起步必须新的显式事件；旧FAULT允许由STM32的START明确清除。
            if not usable or not telemetry.fresh(now, self.timeout) or telemetry.state not in (0, 3):
                self.reason = 'start_rejected_not_ready'
                return Decision(self.state, reason=self.reason)
            self.state = MissionState.STARTING
            self.command_at, self.command_generation = now, telemetry.generation
            self.reason = 'waiting_start_ack'
            return Decision(self.state, START, reason=self.reason)
        if self.state == MissionState.STARTING:
            if not usable:
                return self.stop('reference_lost_during_start', True)
            if (telemetry.generation > self.command_generation and telemetry.state == 1 and
                    telemetry.fault == 0 and telemetry.last_command == START):
                self.state = MissionState.RUNNING
                self.started_at = now
                self.lost_since = None
                self.clear_finish_frames = 0
                self.finish_armed = False
                self.finish_at_mm = None
                self.odometer_mm = 0.
                self.last_speed_at = telemetry.speed_at
                self.last_frame = -1
            elif now-self.command_at >= self.start_timeout:
                return self.stop('start_ack_timeout', True)
            else:
                return Decision(self.state, reason='waiting_start_ack')
        if telemetry.state != 1 or telemetry.fault:
            return self.stop('chassis_not_running', True)
        if event == TAKEOVER:
            self.state = MissionState.STOPPING
            self.command_at, self.command_generation = now, telemetry.generation
            return Decision(self.state, TAKEOVER, reason='takeover')
        if not fresh:
            return self.stop('camera_or_vision_stale', True)
        if not usable:
            if self.lost_since is None:
                self.lost_since = now
            if now-self.lost_since >= self.control.lost_stop_ms / 1000:
                return self.stop('reference_lost', True)
            # 只允许零目标，暂时丢线也不能维持旧差速。
            return Decision(self.state, send_targets=True, reason='zero_targets_during_loss')
        self.lost_since = None
        if telemetry.speed_at != self.last_speed_at:
            dt = max(0., min(.3, telemetry.speed_at-self.last_speed_at))
            self.odometer_mm += max(0., (telemetry.left_mm_s+telemetry.right_mm_s) / 2) * dt
            self.last_speed_at = telemetry.speed_at
        if sequence != self.last_frame:
            self.last_frame = sequence
            if not vision_result.finish_candidate and not vision_result.finish_confirmed:
                self.clear_finish_frames += 1
            else:
                self.clear_finish_frames = 0
            if self.clear_finish_frames >= 3:
                self.finish_armed = True
            if (self.finish_armed and now-self.started_at >= self.min_finish_run and
                    vision_result.finish_confirmed and self.finish_at_mm is None):
                self.finish_at_mm = self.odometer_mm
        if self.finish_at_mm is not None and self.odometer_mm-self.finish_at_mm >= self.crossing_mm:
            return self.stop('finish_confirmed')
        return Decision(self.state, send_targets=True,
                        reason='finish_crossing' if self.finish_at_mm is not None else 'tracking')
