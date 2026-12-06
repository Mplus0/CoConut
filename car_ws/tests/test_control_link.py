"""控制闭环契约测试：真实协议字节+模拟STM32，不打开任何设备。"""
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import math

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from controller import ControllerConfig, WheelTargets, compute_targets
from mission import Mission, MissionState
from runtime import ControlSession, Observation, VisionWorker
from serial_link import SerialLink, Telemetry, START, STOP, TAKEOVER
from stm32.tools.protocol_codec import encode, encode_command, SPEEDS, STATE, Decoder, TARGETS, COMMAND
from vision import VisionResult


def reference(**changes):
    values = dict(reference_path_valid=True, near_valid=True, far_valid=True,
                  near_error_px=40., far_error_px=60., control_reference_valid=True,
                  effective_lookahead_mm=180., reference_reliability=.8, mode='tracking')
    values.update(changes)
    return VisionResult(**values)


def feedback(now, state=1, command=START, generation=2, fault=0):
    return Telemetry(state, fault, command, 100, 100, now, now, generation)


class Transport:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data = bytes(self.rx[:n]); del self.rx[:n]
        return data

    def write(self, frame):
        self.tx.append(bytes(frame))
        return len(frame)

    def close(self):
        self.closed = True

    def feedback(self, state, command, fault=0):
        self.rx += encode(SPEEDS, b'\x64\0\x64\0') + encode(STATE, bytes((state, fault, command, 0)))


class ControllerTests(unittest.TestCase):
    def test_physical_sign_and_resolution(self):
        c = ControllerConfig()
        right = compute_targets(reference(), c)
        left = compute_targets(reference(near_error_px=-40, far_error_px=-60), c)
        self.assertGreater(right.left_mm_s, right.right_mm_s)
        self.assertEqual(right.left_mm_s, left.right_mm_s)
        self.assertEqual(right, compute_targets(reference(near_error_px=20, far_error_px=30), c, 320))

    def test_invalid_far_is_not_used_and_short_path_is_slow(self):
        c = ControllerConfig()
        r = reference(far_valid=False, far_error_px=float('nan'), control_reference_valid=False)
        targets = compute_targets(r, c)
        self.assertEqual(targets.left_mm_s + targets.right_mm_s, 80)
        for changes in (dict(reference_path_valid=False), dict(near_valid=False),
                        dict(effective_lookahead_mm=20), dict(reference_reliability=.1),
                        dict(near_error_px=float('nan'))):
            self.assertEqual(compute_targets(reference(**changes), c), WheelTargets())

    def test_saturation_preserves_forward_only_and_ratio(self):
        c = ControllerConfig(wheel_limit_mm_s=150)
        t = compute_targets(reference(near_error_px=10000), c)
        self.assertEqual(t.left_mm_s, 150)
        self.assertGreaterEqual(t.right_mm_s, 0)
        self.assertLess(t.right_mm_s, t.left_mm_s)
        with self.assertRaises(ValueError):
            ControllerConfig(kp_near=None)
        with self.assertRaises(ValueError):
            ControllerConfig(lost_stop_ms=math.inf)


class MissionTests(unittest.TestCase):
    def started(self, config=None):
        m = Mission(config)
        d = m.update(reference(), feedback(0, 0, STOP, 1), START, 0, captured_at=0, sequence=0)
        self.assertEqual(d.command, START)
        d = m.update(reference(), feedback(.05), None, .05, captured_at=.05, sequence=1)
        self.assertTrue(d.send_targets)
        self.assertEqual(m.state, MissionState.RUNNING)
        return m

    def test_no_implicit_start_and_requires_new_ack(self):
        m = Mission()
        self.assertIsNone(m.update(reference(), feedback(0, 0), None, 0, captured_at=0).command)
        m.update(reference(), feedback(0, 0, STOP, 2), START, 0, captured_at=0)
        d = m.update(reference(), feedback(.04, generation=2), None, .04, captured_at=.04)
        self.assertFalse(d.send_targets)
        d = m.update(reference(), feedback(.21, 0, STOP, 2), None, .21, captured_at=.21)
        self.assertEqual(d.command, STOP)
        self.assertEqual(m.state, MissionState.FAULT)

    def test_stale_visual_fault_latches_without_auto_restart(self):
        m = self.started()
        d = m.update(reference(), feedback(.3), None, .3, captured_at=.05, sequence=1)
        self.assertEqual(d.command, STOP)
        d = m.update(reference(), feedback(.35, 0, STOP), None, .35, captured_at=.35, sequence=2)
        self.assertIsNone(d.command)
        self.assertEqual(m.state, MissionState.FAULT)

    def test_new_invalid_paths_zero_then_stop(self):
        m = self.started()
        bad = reference(near_valid=False)
        d = m.update(bad, feedback(.1), None, .1, captured_at=.1)
        self.assertEqual(d.reason, 'zero_targets_during_loss')
        self.assertEqual(compute_targets(bad, m.control), WheelTargets())
        d = m.update(bad, feedback(.27), None, .27, captured_at=.27)
        self.assertEqual(d.command, STOP)

    def test_feedback_loss_and_stm_fault(self):
        for telemetry in (feedback(.05), feedback(.4, fault=5)):
            m = self.started()
            d = m.update(reference(), telemetry, None, .4, captured_at=.4)
            self.assertEqual(d.command, STOP)
            self.assertEqual(m.state, MissionState.FAULT)

    def test_takeover_uses_stm32_local_deceleration(self):
        m = self.started()
        d = m.update(reference(), feedback(.1), TAKEOVER, .1, captured_at=.1)
        self.assertEqual(d.command, TAKEOVER)
        d = m.update(None, feedback(.2, 2, TAKEOVER, 3), None, .2)
        self.assertFalse(d.send_targets)
        d = m.update(None, feedback(2.8, 0, TAKEOVER, 4), None, 2.8)
        self.assertEqual(d.command, STOP)

    def test_finish_must_leave_start_and_ignore_repeat_frame(self):
        m = self.started({'mission': {'finish_min_run_s': 0}})
        finish = reference(finish_candidate=True, finish_confirmed=True)
        d = m.update(finish, feedback(.1), None, .1, captured_at=.1, sequence=2)
        self.assertTrue(d.send_targets)
        for now in (.12, .14, .16):
            m.update(reference(), feedback(now), None, now, captured_at=now, sequence=3)
        self.assertFalse(m.finish_armed)
        for n in (4, 5):
            now = n*.04
            m.update(reference(), feedback(now), None, now, captured_at=now, sequence=n)
        self.assertTrue(m.finish_armed)
        d = m.update(finish, feedback(.24), None, .24, captured_at=.24, sequence=6)
        self.assertEqual(d.command, STOP)
        self.assertEqual(d.reason, 'finish_confirmed')

    def test_finish_distance_counts_new_speed_feedback_only(self):
        m = self.started({'mission': {'finish_min_run_s': 0, 'finish_crossing_distance_mm': 15}})
        for n in range(2, 5):
            m.update(reference(), feedback(n*.04), None, n*.04, captured_at=n*.04, sequence=n)
        finish = reference(finish_candidate=True, finish_confirmed=True)
        d = m.update(finish, feedback(.2), None, .2, captured_at=.2, sequence=5)
        self.assertTrue(d.send_targets)
        for now in (.22, .24, .26):
            d = m.update(reference(), feedback(.2), None, now, captured_at=now, sequence=6)
            self.assertTrue(d.send_targets)
        d = m.update(reference(), feedback(.4), None, .4, captured_at=.4, sequence=7)
        self.assertEqual(d.command, STOP)


class SerialTests(unittest.TestCase):
    def test_partial_noise_frames_and_fresh_feedback(self):
        port = Transport(); link = SerialLink(port)
        good = encode(STATE, bytes((0, 0, STOP, 0)))
        port.rx += b'noise'+good[:4]
        self.assertEqual(link.read_status(0).generation, 0)
        port.rx += good[4:]
        self.assertEqual(link.read_status(.04).last_command, STOP)
        self.assertFalse(link.telemetry.fresh(.04, .3))  # 尚无轮速反馈
        port.rx += encode(SPEEDS, b'\xff\xff\x64\0')
        t = link.read_status(.08)
        self.assertTrue(t.fresh(.08, .3)); self.assertEqual(t.left_mm_s, -1)
        port.rx += b'junk'
        self.assertFalse(link.read_status(.5).fresh(.5, .3))

    def test_partial_timeout_and_bad_state_do_not_refresh(self):
        port = Transport(); link = SerialLink(port)
        good = encode(STATE, bytes((0, 0, STOP, 0)))
        port.rx += good[:5]; link.read_status(0)
        port.rx += good[5:]; self.assertEqual(link.read_status(.2).generation, 0)
        port.rx += encode(STATE, bytes((99, 0, STOP, 0)))
        self.assertEqual(link.read_status(.25).generation, 0)

    def test_protocol_bytes_and_shutdown(self):
        port = Transport(); link = SerialLink(port)
        link.send_targets(WheelTargets(80, 100))
        self.assertEqual(port.tx[-1], bytes.fromhex('AA 55 01 50 00 64 00 35 0D'))
        link.close()
        self.assertTrue(port.closed)
        self.assertEqual(port.tx[-1], encode_command(STOP))

    def test_short_write_fails(self):
        port = Transport(); port.write = lambda frame: 2
        with self.assertRaises(OSError):
            SerialLink(port).send_command(START)


class SessionTests(unittest.TestCase):
    def test_full_handshake_targets_loss_and_stop(self):
        port = Transport(); link = SerialLink(port)
        session = ControlSession({}, link, 0, request_start=True)
        obs = Observation(reference(), .04, .04, 1)
        session.tick(obs, .04)
        self.assertEqual(len(port.tx), 1)  # 无STOP确认不得START
        port.feedback(0, STOP)
        session.tick(obs, .08)
        self.assertEqual(port.tx[-1], encode_command(START))
        port.feedback(1, START)
        session.tick(replace(obs, captured_at=.12), .12)
        decoded = Decoder().feed(port.tx[-1])[0]
        self.assertEqual(decoded.kind, TARGETS)
        self.assertNotEqual(session.targets, WheelTargets())
        port.feedback(1, START)
        session.tick(replace(obs, captured_at=.16, result=reference(near_valid=False)), .16)
        self.assertEqual(session.targets, WheelTargets())
        port.feedback(1, START)
        session.tick(replace(obs, captured_at=.34), .40)  # 主调度停顿
        self.assertEqual(port.tx[-1], encode_command(STOP))
        port.feedback(0, STOP)
        session.tick(replace(obs, captured_at=.44), .44)
        self.assertEqual(session.mission.state, MissionState.FAULT)
        self.assertEqual(sum(frame == encode_command(START) for frame in port.tx), 1)

    def test_repeated_old_frame_cannot_keep_motion_alive(self):
        port = Transport(); link = SerialLink(port)
        session = ControlSession({}, link, 0, True)
        obs = Observation(reference(), .04, .04, 1)
        port.feedback(0, STOP); session.tick(obs, .04)
        port.feedback(1, START); session.tick(obs, .08)
        for now in (.12, .16, .20, .24, .28):
            port.feedback(1, START)
            session.tick(replace(obs, finished_at=now), now)
        self.assertEqual(session.mission.state, MissionState.FAULT)
        self.assertEqual(port.tx[-1], encode_command(STOP))
        self.assertEqual(session.decision.reason, 'camera_or_vision_stale')

    def test_prestart_failure_cancels_pending_launch(self):
        port = Transport(); session = ControlSession({}, SerialLink(port), 0, True)
        port.feedback(0, STOP)
        session.tick(Observation(error='vision failed'), .04)
        self.assertFalse(session.request_start)
        port.feedback(0, STOP)
        session.tick(Observation(reference(), .08, .08, 1), .08)
        self.assertFalse(any(frame == encode_command(START) for frame in port.tx))

    def test_external_start_is_stopped_in_wait_mode(self):
        port = Transport(); session = ControlSession({}, SerialLink(port), 0)
        port.feedback(0, STOP); session.tick(Observation(), .04)
        port.feedback(1, START); session.tick(Observation(), .08)
        self.assertEqual(port.tx[-1], encode_command(STOP))
        self.assertEqual(session.mission.state, MissionState.FAULT)

    def test_stop_ack_timeout_never_starts(self):
        port = Transport(); session = ControlSession({}, SerialLink(port), 0, True)
        with self.assertRaises(RuntimeError):
            session.tick(Observation(reference(), .8), .8)
        self.assertTrue(all(frame == encode_command(STOP) for frame in port.tx))

    def test_no_hardware_in_check_and_dry_run_never_opens_serial(self):
        from main import main
        with patch('main.Camera') as camera, patch('main.SerialLink') as serial:
            self.assertEqual(main(['--check']), 0)
            camera.assert_not_called(); serial.assert_not_called()
            camera.return_value.start.side_effect = RuntimeError('test camera unavailable')
            self.assertEqual(main(['--dry-run', '--quiet', '--duration', '.1']), 1)
            serial.assert_not_called()
