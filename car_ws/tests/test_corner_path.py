"""真实证据的几何复现场景；像素参考线不等于实车轨迹。"""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from vision import LaneTracker, VisionConfig, analyze, draw_result, preprocess
from corner_path import find_corner_reference


def corner_scene(mirror=False, acute=False, scale=1):
    image = np.full((480*scale, 640*scale, 3), 237, np.uint8)
    points = ([(70, 479), (130, 180), (639, 330)] if acute else
              [(0, 430), (100, 210), (639, 245)])
    cv2.polylines(image, [np.array(points, np.int32)*scale], False, (16, 16, 16), 22*scale)
    return cv2.flip(image, 1) if mirror else image


class CornerPathTests(unittest.TestCase):
    def test_connected_horizontal_boundary_creates_right_reference(self):
        frame = corner_scene()
        result = analyze(frame)
        self.assertTrue(result.corner)
        self.assertEqual(result.turn_direction, "right")
        self.assertTrue(result.reference_path_valid)
        self.assertEqual(result.mode, "corner_reference")
        self.assertGreater(result.reference_path[-1][0], result.reference_path[0][0]+150)
        self.assertGreater(result.reference_path[-1][1], result.turn_boundary[-1][1])
        self.assertGreater(max(p[0] for p in result.turn_boundary), 630)
        self.assertFalse(result.valid)  # 旧控制器不可把候选参考线当作直行中线
        self.assertFalse(result.far_valid)
        self.assertEqual(result.samples, ())
        mask = preprocess(frame, VisionConfig())
        points = np.rint(result.reference_path).astype(int)
        self.assertTrue(np.all(mask[points[:, 1], points[:, 0]] == 0))

    def test_mirrored_evidence_turns_left(self):
        result = analyze(corner_scene(mirror=True))
        self.assertTrue(result.reference_path_valid)
        self.assertEqual(result.turn_direction, "left")
        self.assertLess(result.reference_path[-1][0], result.reference_path[0][0]-150)

    def test_acute_boundary_and_scaled_image(self):
        for scale in (1, 2):
            result = analyze(corner_scene(acute=True, scale=scale))
            self.assertTrue(result.reference_path_valid)
            self.assertEqual(result.turn_direction, "right")

    def test_blocked_reference_is_not_drawn(self):
        frame = corner_scene()
        cv2.rectangle(frame, (375, 290), (460, 380), (16, 16, 16), -1)
        result = analyze(frame)
        self.assertTrue(result.corner)
        self.assertEqual(result.mode, "corner_unknown")
        self.assertEqual(result.path_reason, "reference_path_blocked")
        self.assertFalse(result.reference_path_valid)
        self.assertEqual(result.reference_path, ())
        self.assertFalse(result.valid)

    def test_disconnected_horizontal_mark_is_not_joined_to_boundary(self):
        frame = corner_scene()
        frame[240:270] = 237
        result = analyze(frame)
        self.assertFalse(result.reference_path_valid)
        self.assertEqual(result.turn_direction, "")

    def test_pixel_crack_at_tape_joint_can_be_closed(self):
        frame = corner_scene()
        result = analyze(frame)
        mask = preprocess(frame, VisionConfig())
        mask[222:223] = 0
        seed = [(p.x, p.y) for p in result.boundary_samples]
        reference = find_corner_reference(mask, [(result.single_side, seed)], VisionConfig())
        self.assertIsNotNone(reference)
        self.assertTrue(reference.valid)
        self.assertEqual(reference.direction, "right")

    def test_straight_single_edge_does_not_invent_turn(self):
        frame = np.full((480, 640, 3), 237, np.uint8)
        cv2.line(frame, (80, 479), (180, 144), (16, 16, 16), 20)
        result = analyze(frame)
        self.assertEqual(result.mode, "single_side")
        self.assertFalse(result.reference_path_valid)

    def test_horizontal_crossing_between_two_edges_is_not_forced_right_turn(self):
        frame = np.full((480, 640, 3), 237, np.uint8)
        for x in (100, 540):
            cv2.line(frame, (x, 479), (x, 0), (16, 16, 16), 20)
        cv2.line(frame, (0, 220), (639, 220), (16, 16, 16), 20)
        result = analyze(frame)
        self.assertFalse(result.reference_path_valid)
        self.assertNotIn(result.turn_direction, ("left", "right"))

    def test_old_width_is_not_reused_as_straight_path_at_corner(self):
        tracker = LaneTracker()
        frame = np.full((480, 640, 3), 237, np.uint8)
        for x in (100, 540):
            cv2.line(frame, (x, 479), (x, 0), (16, 16, 16), 20)
        self.assertTrue(tracker.analyze(frame, now=0).valid)
        result = tracker.analyze(corner_scene(), now=60)
        self.assertTrue(result.reference_path_valid)
        self.assertFalse(result.valid)
        self.assertEqual(result.samples, ())

    def test_reference_overlay_keeps_original_unchanged(self):
        frame = corner_scene()
        original = frame.copy()
        overlay = draw_result(frame, analyze(frame))
        np.testing.assert_array_equal(frame, original)
        self.assertFalse(np.array_equal(overlay, original))


if __name__ == "__main__":
    unittest.main()
