"""二轮路径几何约束；实景验证由tools/replay.py产出视频与逐帧数据。"""
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from corner_path import image_prefix, clear_image_path, finish_evidence
from ground_path import GroundConfig, GroundPlanner, GroundProjector, fit_lane_reference
from vision import VisionConfig, LaneSample, LaneTracker


class PrefixTests(unittest.TestCase):
    def test_does_not_restart_after_obstacle(self):
        mask = np.zeros((40, 80), np.uint8)
        mask[:, 35:39] = 255
        p = np.c_[np.arange(10., 70., 2), np.full(30, 20.)]
        n = image_prefix(mask, p)
        self.assertGreater(n, 2)
        self.assertLess(n, len(p))
        self.assertTrue(clear_image_path(mask, p[:n]))
        self.assertLess(p[n-1, 0], 35)

    def test_checks_segment_between_sparse_samples(self):
        mask = np.zeros((40, 80), np.uint8)
        mask[:, 35] = 255
        self.assertFalse(clear_image_path(mask, np.array([[10., 20.], [65., 20.]])))

    def test_stops_at_bad_vertex_and_unknown_image_edge(self):
        mask = np.zeros((40, 80), np.uint8)
        mask[20, 30] = 255
        self.assertEqual(image_prefix(mask, [[10, 20], [30, 20], [50, 20]]), 1)
        self.assertEqual(image_prefix(mask, [[10, 10], [20, 10], [90, 10], [20, 10]]), 2)

    def test_unknown_tail_is_retained_only_as_observed_prefix(self):
        mask = np.zeros((240, 320), np.uint8)
        mask[:, 25:35] = 255
        mask[:, 285:295] = 255
        cfg = GroundConfig(max_path_mm=1200, forward_mm=800)
        planner = GroundPlanner(cfg)
        r = planner.plan(mask, VisionConfig(), anchor=(160, 200))
        self.assertTrue(r.valid, r.reason)
        self.assertTrue(r.truncated)
        self.assertEqual(r.direction, 'straight')
        self.assertTrue(clear_image_path(mask, r.image_path))
        path = np.asarray(r.path_mm)
        uv = planner.projector.ground_to_image(path)
        self.assertTrue(((uv[:, 0] >= 0) & (uv[:, 0] < 320) & (uv[:, 1] >= 0) & (uv[:, 1] < 240)).all())

    def test_short_safe_prefix_does_not_confirm_exit(self):
        mask = np.zeros((240, 320), np.uint8)
        mask[:, 20:30] = 255
        r = GroundPlanner(GroundConfig()).plan(mask, VisionConfig(), anchor=(160, 205), blocked=True)
        self.assertTrue(r.valid, r.reason)
        self.assertNotIn(r.direction, ('left', 'right'))
        self.assertEqual(r.evidence_direction, '')

    def test_continuous_boundary_is_not_finish_dash(self):
        mask = np.zeros((240, 320), np.uint8)
        cv2.line(mask, (10, 170), (310, 140), 255, 9)
        self.assertFalse(finish_evidence(mask))
        mask[:] = 0
        for x in (65, 130, 195):
            cv2.rectangle(mask, (x, 160), (x+22, 163), 255, -1)
        self.assertTrue(finish_evidence(mask))


class TurnMemoryTests(unittest.TestCase):
    def test_missing_path_does_not_erase_confirmed_turn(self):
        tracker = LaneTracker()
        dark = np.zeros((240, 320, 3), np.uint8)
        tracker.analyze(dark, now=0.)
        tracker._locked, tracker._turn_seen_at = 'right', 0.
        for n in range(1, 11):
            result = tracker.analyze(dark, now=n/30)
            self.assertFalse(result.reference_path_valid)
            self.assertEqual(result.turn_memory, 'right')
        self.assertEqual(result.mode, 'lost')


class NormalOffsetTests(unittest.TestCase):
    def test_single_boundary_uses_perpendicular_offset(self):
        cfg = GroundConfig()
        projector = GroundProjector(cfg, 320, 240)
        slope, intercept = .5, -100.
        points = []
        for y in np.linspace(100, 450, 12):
            left = slope*y+intercept-175*np.sqrt(1+slope*slope)
            uv = projector.ground_to_image([[left, y]])[0]
            points.append(LaneSample(float(uv[1]), float(uv[0]), 0., 0., 'inferred', True, False))
        r = fit_lane_reference(points, projector, 175., cfg)
        path = r['path']
        self.assertGreater(len(path), 2)
        np.testing.assert_allclose(path[:, 0], slope*path[:, 1]+intercept, atol=1e-6)


if __name__ == '__main__':
    unittest.main()
