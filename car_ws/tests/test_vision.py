"""算法边界测试；合成图不代表真实赛道性能。"""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from vision import LaneTracker, VisionConfig, analyze, draw_result


def lane(offset=0, slope=0, left=True, right=True, scale=1):
    h, w = 480*scale, 640*scale
    frame = np.full((h, w, 3), 237, np.uint8)
    ys = np.arange(h)
    centers = w/2+offset*scale+slope*(h-1-ys)
    half = (75*scale+ys*0.32)
    for side, enabled in [(-1, left), (1, right)]:
        if enabled:
            pts = np.c_[centers+side*half, ys].astype(np.int32)
            cv2.polylines(frame, [pts], False, (16, 16, 16), 12*scale)
    return frame


class VisionTests(unittest.TestCase):
    def test_straight_and_lateral_sign(self):
        for offset in (0, 65, -65):
            result = analyze(lane(offset))
            self.assertTrue(result.valid)
            self.assertTrue(result.far_valid)
            self.assertEqual(result.mode, "both")
            self.assertAlmostEqual(result.near_error_px, offset, delta=2)

    def test_turn_direction(self):
        result = analyze(lane(slope=0.65))
        self.assertTrue(result.valid)
        self.assertGreater(result.far_error_px, result.near_error_px)
        self.assertTrue(result.corner)

    def test_single_side_needs_recent_pair(self):
        tracker = LaneTracker()
        self.assertFalse(tracker.analyze(lane(right=False), now=0).valid)
        self.assertTrue(tracker.analyze(lane(), now=0.01).valid)
        for t in (0.05, 0.10, 0.20):
            result = tracker.analyze(lane(right=False), now=t)
            self.assertTrue(result.valid)
            self.assertEqual(result.mode, "degraded")
            self.assertLess(result.confidence, 0.5)
        self.assertTrue(tracker.analyze(lane(right=False), now=0.30).valid)
        self.assertTrue(tracker.analyze(lane(right=False), now=1.60).valid)

    def test_single_width_has_no_default_time_limit_but_still_needs_visible_edge(self):
        config = VisionConfig.from_mapping({"vision": {"single_side_memory_ms": None}})
        tracker = LaneTracker(config)
        tracker.analyze(lane(), now=0)
        for t in (2.0, 60.0, 3600.0):
            result = tracker.analyze(lane(right=False), now=t)
            self.assertTrue(result.valid)
            self.assertEqual(result.mode, "degraded")
            self.assertAlmostEqual(result.width_age_ms, t*1000)
        result = tracker.analyze(np.full((480, 640, 3), 237, np.uint8), now=3600.1)
        self.assertFalse(result.valid)
        self.assertEqual(result.mode, "lost")

    def test_expanded_scan_area(self):
        result = analyze(lane())
        self.assertGreater(max(p.y for p in result.samples), 0.94*479)
        self.assertLess(min(p.y for p in result.samples), 0.35*479)

    def test_cold_single_boundary_is_observed_without_inventing_center(self):
        for missing, side in (("right", "left"), ("left", "right")):
            result = analyze(lane(**{missing: False}))
            self.assertEqual(result.mode, "single_side")
            self.assertEqual(result.single_side, side)
            self.assertTrue(result.boundary_valid)
            self.assertFalse(result.valid)
            self.assertFalse(result.near_valid)
            self.assertEqual(result.samples, ())
            self.assertGreater(len(result.boundary_samples), 20)

    def test_single_width_memory_expires_without_self_refresh(self):
        tracker = LaneTracker(VisionConfig(single_side_memory_ms=1000))
        tracker.analyze(lane(), now=0)
        for t in (0.3, 0.5, 0.9):
            result = tracker.analyze(lane(right=False, offset=30), now=t)
            self.assertTrue(result.valid)
            self.assertEqual(result.reason, "single_side_width_memory")
            self.assertAlmostEqual(result.near_error_px, 30, delta=2)
            self.assertLess(result.confidence, 0.5)
            self.assertAlmostEqual(result.width_age_ms, t*1000)
            self.assertTrue(all(p.left_observed and not p.right_observed for p in result.samples))
        result = tracker.analyze(lane(right=False), now=1.01)
        self.assertTrue(result.boundary_valid)
        self.assertFalse(result.valid)
        self.assertEqual(result.mode, "single_side")
        self.assertEqual(result.reason, "single_side_width_unavailable")

    def test_single_right_boundary_uses_learned_width_and_negative_offset(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=0)
        result = tracker.analyze(lane(left=False, offset=-30), now=0.4)
        self.assertTrue(result.valid)
        self.assertEqual(result.single_side, "right")
        self.assertAlmostEqual(result.near_error_px, -30, delta=2)
        self.assertTrue(all(p.right_observed and not p.left_observed for p in result.samples))

    def test_single_boundary_tracks_bend_but_does_not_cross_long_gap(self):
        frame = np.full((480, 640, 3), 237, np.uint8)
        cv2.polylines(frame, [np.array([[0, 479], [120, 210], [170, 170], [639, 200]])],
                      False, (16, 16, 16), 22)
        result = analyze(frame)
        self.assertTrue(result.boundary_valid)
        self.assertEqual(result.single_side, "left")
        self.assertGreater(result.boundary_direction_px, 30)
        frame[315:345] = 237
        result = analyze(frame)
        self.assertTrue(result.boundary_valid)
        self.assertTrue(all(p.y > 310 for p in result.boundary_samples))

    def test_single_boundary_rejects_ambiguous_middle_and_wide_obstacle(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=0)
        for x0, x1 in ((310, 330), (0, 180)):
            frame = np.full((480, 640, 3), 237, np.uint8)
            cv2.rectangle(frame, (x0, 0), (x1, 479), (16, 16, 16), -1)
            result = tracker.analyze(frame, now=0.4)
            self.assertFalse(result.boundary_valid)
            self.assertFalse(result.valid)

    def test_single_width_memory_is_cleared_on_reset(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=0)
        tracker.reset()
        self.assertFalse(tracker.analyze(lane(right=False), now=0.4).valid)

    def test_full_loss_is_not_zero_error_success(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=0)
        for value in (237, 16):
            result = tracker.analyze(np.full((480, 640, 3), value, np.uint8), now=0.1)
            self.assertFalse(result.valid)
            self.assertEqual(result.mode, "lost")

    def test_external_black_strip(self):
        frame = lane()
        cv2.rectangle(frame, (0, 0), (24, 479), (0, 0, 0), -1)
        result = analyze(frame)
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.near_error_px, 0, delta=2)

    def test_far_loss_remains_explicit(self):
        frame = lane()
        frame[200:330] = 237
        result = analyze(frame)
        self.assertTrue(result.valid)
        self.assertFalse(result.far_valid)
        self.assertEqual(result.mode, "degraded")

    def test_sudden_jump_is_rejected(self):
        tracker = LaneTracker()
        tracker.analyze(lane(-100), now=0)
        result = tracker.analyze(lane(100), now=0.04)
        self.assertFalse(result.valid)

    def test_resolution_and_rewind_reset_history(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=1)
        self.assertFalse(tracker.analyze(lane(right=False, scale=2), now=1.04).valid)
        tracker.analyze(lane(), now=2)
        self.assertFalse(tracker.analyze(lane(right=False), now=0).valid)

    def test_overlay_does_not_modify_input(self):
        frame = lane()
        before = frame.copy()
        overlay = draw_result(frame, analyze(frame))
        np.testing.assert_array_equal(frame, before)
        self.assertFalse(np.array_equal(overlay, before))

    def test_bad_config_and_frame(self):
        with self.assertRaises(ValueError):
            VisionConfig(min_band_samples=3.5)
        with self.assertRaises(ValueError):
            VisionConfig.from_mapping({"vision": {"near_band": None}})
        with self.assertRaises(ValueError):
            VisionConfig.from_mapping({"vision": {"thresholdd": 60}})
        with self.assertRaises(ValueError):
            analyze(None)
        with self.assertRaises(ValueError):
            analyze(np.zeros((480, 640, 4), np.uint8))

    def test_left_side_can_also_be_inferred(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=0)
        result = tracker.analyze(lane(left=False), now=0.04)
        self.assertTrue(result.valid)
        self.assertEqual(result.mode, "degraded")
        self.assertAlmostEqual(result.near_error_px, 0, delta=2)

    def test_otsu_and_full_resolution(self):
        result = LaneTracker(VisionConfig(threshold_mode="otsu")).analyze(lane(offset=40, scale=2))
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.near_error_px, 80, delta=3)

    def test_continuous_centerline_is_ordered_and_dense(self):
        result = analyze(lane(slope=0.5))
        self.assertGreater(len(result.samples), 30)
        self.assertTrue(all(a.y > b.y for a, b in zip(result.samples, result.samples[1:])))
        self.assertEqual(result.both_count, len(result.samples))
        self.assertEqual(result.inferred_count, 0)
        self.assertAlmostEqual(result.direction_error_px,
                               result.far_error_px-result.near_error_px)

    def test_short_gap_can_be_crossed_but_not_fabricated(self):
        frame = lane()
        frame[330:336] = 237
        result = analyze(frame)
        self.assertTrue(result.near_valid)
        self.assertTrue(result.far_valid)
        self.assertFalse(any(331 <= p.y <= 334 for p in result.samples))

    def test_long_gap_does_not_reseed_from_distant_road(self):
        frame = lane()
        frame[315:345] = 237
        result = analyze(frame)
        self.assertTrue(result.near_valid)
        self.assertFalse(result.far_valid)
        self.assertTrue(all(p.y > 310 for p in result.samples))

    def test_inferred_edge_is_identified(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=0)
        result = tracker.analyze(lane(right=False), now=0.04)
        self.assertGreater(result.inferred_count, 0)
        self.assertTrue(all(p.left_observed and not p.right_observed for p in result.samples))

    def test_cold_start_with_near_area_missing_stays_lost(self):
        frame = lane()
        frame[340:] = 237
        result = analyze(frame)
        self.assertFalse(result.valid)
        self.assertFalse(result.far_valid)
        self.assertEqual(result.confidence, 0)

    def test_curved_boundaries_are_not_fitted_as_one_straight_line(self):
        frame = lane(left=False, right=False)
        ys = np.arange(480)
        centers = 320+110*(1-ys/480)**2
        half = 75+ys*0.32
        for side in (-1, 1):
            points = np.c_[centers+side*half, ys].astype(np.int32)
            cv2.polylines(frame, [points], False, (16, 16, 16), 12)
        result = analyze(frame)
        self.assertTrue(result.valid)
        self.assertTrue(result.far_valid)
        self.assertGreater(result.far_error_px, result.near_error_px)

    def test_gray_input_and_invalid_ranges(self):
        self.assertTrue(analyze(cv2.cvtColor(lane(), cv2.COLOR_BGR2GRAY)).valid)
        for config in ({"near_band": [0.2, 0.4]}, {"row_step_ratio": 0.5},
                       {"threshold": float("nan")}, {"memory_ms": -1},
                       {"max_gap_steps": 0}, {"min_lane_ratio": 0.98}):
            with self.assertRaises(ValueError):
                VisionConfig.from_mapping(config)

    def test_large_dark_region_is_not_skipped_as_white_corridor(self):
        tracker = LaneTracker()
        tracker.analyze(lane(), now=0)
        frame = lane()
        cv2.rectangle(frame, (240, 0), (400, 479), (16, 16, 16), -1)
        self.assertFalse(tracker.analyze(frame, now=0.04).valid)


if __name__ == "__main__":
    unittest.main()
