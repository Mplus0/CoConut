from pathlib import Path
import unittest
import cv2
import numpy as np
from vision_8neighbor.boundary import seeds, trace, first_self_crossing, corners
from vision_8neighbor.geometry import Projection, resample, arc_length
from vision_8neighbor.path import offset_polyline, pair_boundaries, prefix
from vision_8neighbor.vision import EightNeighborVision, load_config, marker_parts


def reachable(mask):
    free = (mask == 0).astype(np.uint8)
    free[[0, -1]] = 0
    free[:, [0, -1]] = 0
    _, labels = cv2.connectedComponents(free, connectivity=4)
    return (labels == labels[220, 160]).astype(np.uint8)


class NativeSearchTests(unittest.TestCase):
    def test_left_and_right_hands_follow_inner_edges(self):
        mask = np.zeros((240, 320), np.uint8)
        mask[:, 55:66] = mask[:, 254:265] = 255
        road = reachable(mask)
        for side, seed, x in (("left", (66, 220, 6), 66), ("right", (253, 220, 2), 253)):
            r = trace(mask, road, seed, side, 768)
            p = r["points"]
            self.assertGreater(len(p), 100)
            self.assertTrue((p[:100, 0] == x).all())
            self.assertTrue((np.diff(p[:100, 1]) == -1).all())
            self.assertFalse(mask[p[:, 1], p[:, 0]].any())

    def test_transverse_leg_is_traced_without_other_side(self):
        mask = np.zeros((240, 320), np.uint8)
        cv2.line(mask, (60, 239), (60, 80), 255, 9)
        cv2.line(mask, (60, 80), (319, 80), 255, 9)
        road = reachable(mask)
        found = seeds(mask, road, load_config()["track"]["seed_rows"])
        self.assertIn("left", found)
        r = trace(mask, road, found["left"], "left", 768)
        p = r["points"]
        self.assertGreater(p[:, 0].max(), 270)
        self.assertTrue((np.max(np.abs(np.diff(p, axis=0)), axis=1) <= 1).all())
        ground = Projection(load_config()).to_ground(p)
        self.assertTrue(
            any(q["direction"] == "right" for q in corners(resample(ground, 10), "left"))
        )

    def test_horizontal_wall_without_turn_memory_cannot_decide(self):
        mask = np.zeros((240, 320), np.uint8)
        mask[85:95] = 255
        road = reachable(mask)
        rows = load_config()["track"]["seed_rows"]
        self.assertEqual(seeds(mask, road, rows), {})
        self.assertIn("left", seeds(mask, road, rows, "right"))

    def test_capacity_is_enforced(self):
        mask = np.zeros((240, 320), np.uint8)
        mask[:, 55:66] = 255
        r = trace(mask, reachable(mask), (66, 220, 6), "left", 32)
        self.assertEqual(len(r["points"]), 32)
        self.assertEqual(r["stop"], "point_limit")

    def test_tape_tip_does_not_complete_outer_loop(self):
        mask = np.zeros((240, 320), np.uint8)
        mask[60:239, 55:66] = 255
        r = trace(mask, reachable(mask), (66, 220, 6), "left", 768)
        self.assertEqual(r["stop"], "tape_tip")
        self.assertLess(len(r["points"]), 300)

    def test_tip_after_a_diagonal_leg_is_also_detected(self):
        mask = np.zeros((240, 320), np.uint8)
        cv2.line(mask, (60, 239), (60, 130), 255, 13)
        cv2.line(mask, (60, 130), (200, 30), 255, 13)
        r = trace(mask, reachable(mask), (68, 220, 6), "left", 768)
        self.assertEqual(r["stop"], "tape_tip")
        accepted = r["points"][:-20]
        self.assertLessEqual(accepted[-1, 1], accepted[-10, 1])


class GeometryTests(unittest.TestCase):
    def test_acute_turn_is_detected_from_ordered_ground_points(self):
        points = resample([[-175, 100], [-175, 400], [100, 125]], 10)
        features = corners(points, "left")
        self.assertTrue(any(q["kind"] == "acute" and q["direction"] == "right" for q in features))

    def test_projection_roundtrip_and_estimate_flag(self):
        geometry = Projection(load_config())
        p = np.array([[-100, 100], [0, 200], [100, 500.0]])
        np.testing.assert_allclose(geometry.to_ground(geometry.to_image(p)), p, atol=1e-8)
        self.assertTrue(geometry.approximate)

    def test_resampling_is_equal_distance(self):
        p = resample([[0, 0], [0, 100], [100, 100]], 10)
        np.testing.assert_allclose(np.diff(arc_length(p)), 10)

    def test_dual_pairing_is_normal_to_boundary(self):
        y = np.linspace(100, 600, 60)
        left = np.c_[y * 0 - 175, y]
        right = np.c_[y * 0 + 175, y]
        pair, width = pair_boundaries(left, right, 350)
        self.assertAlmostEqual(width, 350)
        np.testing.assert_allclose(pair[:, 0], 0, atol=1e-6)

    def test_inward_corner_never_reverses_to_form_a_loop(self):
        p = offset_polyline(np.array([[-175, 100], [-175, 180], [300, 180.0]]), 175, "left")
        self.assertEqual(first_self_crossing(p), len(p))
        self.assertTrue((np.diff(p[:, 0]) >= -1e-6).all())

    def test_crossing_guard_stops_before_first_loop(self):
        p = np.array([[0.0, 0.0], [100, 100], [0, 100], [100, 0]])
        self.assertEqual(first_self_crossing(p), 1)

    def test_collision_prefix_never_skips_blocked_middle(self):
        geometry = Projection(load_config())
        mask = np.zeros((240, 320), np.uint8)
        mask[130:136] = 255
        road = np.ones_like(mask)
        p = np.c_[np.zeros(150), np.linspace(90, 800, 150)]
        kept, uv, _ = prefix(p, geometry, mask, road)
        self.assertGreater(len(kept), 2)
        self.assertTrue((uv[:, 1] > 135).all())


class SemanticTests(unittest.TestCase):
    def test_marker_separation_preserves_longitudinal_boundaries(self):
        mask = np.zeros((240, 320), np.uint8)
        mask[:, 40:50] = mask[:, 270:280] = 255
        for a, b in ((50, 72), (100, 130), (190, 220), (248, 270)):
            mask[150:155, a:b] = 255
        found, paint = marker_parts(mask)
        self.assertTrue(found)
        self.assertFalse(paint[:, 40:50].any())
        self.assertFalse(paint[:, 270:280].any())
        self.assertTrue(paint[152, 110])

    def test_black_or_empty_scene_does_not_invent_a_path(self):
        for value in (0, 255):
            tracker = EightNeighborVision()
            frame = np.full((480, 640, 3), value, np.uint8)
            r = tracker.analyze(frame, 0.0)
            self.assertFalse(r["reference_path_valid"])


if __name__ == "__main__":
    unittest.main()
