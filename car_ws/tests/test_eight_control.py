"""Eight-neighbour output -> wheel protocol, with no hardware access."""
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'car_ws'))
sys.path.insert(0, str(ROOT))
from vision_adapter import EightNeighborAdapter, create_tracker
from controller import ControllerConfig, compute_targets, WheelTargets
from runtime import ControlSession, Observation
from serial_link import SerialLink, STOP, START
from test_control_link import Transport


class EightControlTests(unittest.TestCase):
    def setUp(self):
        self.adapter = EightNeighborAdapter({})

    def row(self, offset=0):
        uv = np.c_[np.full(100, 159.5+offset), np.linspace(210, 65, 100)]
        path = self.adapter.engine.projection.to_ground(uv)
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        preview = lambda d: [float(np.interp(d, arc, path[:, k])) for k in (0, 1)]
        return dict(reference_path_valid=True, near_valid=True, far_valid=True,
                    ground_path_mm=path.tolist(), reference_path=uv.tolist(),
                    start_gap_mm=20., confidence=.85, near_preview_mm=preview(60),
                    far_preview_mm=preview(180), mode='tracking',
                    finish_candidate=False, finish_confirmed=False)

    def test_resolution_sign_and_center(self):
        cfg = ControllerConfig()
        for offset in (-20, 0, 20):
            row = self.row(offset)
            a = self.adapter.adapt(row, 640)
            b = self.adapter.adapt(row, 320)
            self.assertTrue(a.control_reference_valid)
            t = compute_targets(a, cfg, 640)
            self.assertEqual(t, compute_targets(b, cfg, 320))
            if offset == 0:
                self.assertEqual(t.left_mm_s, t.right_mm_s)
            else:
                self.assertEqual(t.left_mm_s > t.right_mm_s, offset > 0)

    def test_invalid_and_disconnected_reference_never_drives(self):
        for changes in ({'start_gap_mm': 121}, {'start_gap_mm': None},
                        {'start_gap_mm': float('nan')}, {'reference_path_valid': False},
                        {'near_valid': False}, {'near_preview_mm': None},
                        {'confidence': float('nan')}, {'ground_path_mm': [[0, float('nan')]]}):
            row = dict(self.row(), **changes)
            r = self.adapter.adapt(row, 640)
            self.assertEqual(compute_targets(r, ControllerConfig()), WheelTargets())

    def test_far_missing_slows_and_finish_is_forwarded(self):
        row = dict(self.row(), far_preview_mm=None, finish_candidate=True, finish_confirmed=True, finish_event=True)
        r = self.adapter.adapt(row, 640)
        self.assertFalse(r.control_reference_valid)
        self.assertFalse(r.far_valid)
        self.assertEqual(compute_targets(r, ControllerConfig()), WheelTargets(40, 40))
        self.assertTrue(r.finish_confirmed and r.finish_event)
        row['reference_path_valid'] = False
        self.assertTrue(self.adapter.adapt(row, 640).finish_confirmed)

    def test_actual_engine_blank_frame_and_backend_validation(self):
        r = self.adapter.analyze(np.full((480, 640, 3), 255, np.uint8), now=0.)
        self.assertEqual(compute_targets(r, ControllerConfig()), WheelTargets())
        with self.assertRaises(ValueError):
            create_tracker({'visual_backend': {'name': 'typo'}})

    def test_adapted_reference_reaches_serial_then_stale_frame_stops(self):
        port = Transport()
        session = ControlSession({}, SerialLink(port), 0., True)
        obs = Observation(self.adapter.adapt(self.row(20), 640), .04, .04, 1)
        port.feedback(0, STOP); session.tick(obs, .04)
        port.feedback(1, START); session.tick(obs, .08)
        self.assertGreater(session.targets.left_mm_s, session.targets.right_mm_s)
        for now in (.12, .16, .20, .24, .28):
            port.feedback(1, START); session.tick(obs, now)
        self.assertEqual(session.decision.reason, 'camera_or_vision_stale')
        self.assertEqual(session.targets, WheelTargets())


if __name__ == '__main__':
    unittest.main()
