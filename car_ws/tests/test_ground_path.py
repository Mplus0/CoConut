"""投影几何与统一地面候选路径；不连接设备。"""
from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from ground_path import GroundConfig, GroundPlanner, GroundProjector, offset_boundary, boundary_midpoints
from vision import LaneTracker, VisionConfig


def plane_scene(kind, mirror=False):
    projection = GroundProjector(GroundConfig(enabled=True), 640, 480)
    u, v = np.meshgrid(np.arange(640), np.arange(480))
    ground = projection.image_to_ground(np.stack((u, v), axis=-1))
    x, y = ground[..., 0], ground[..., 1]
    left = (np.abs(x+100) < 7) & (y >= 0)
    right = (np.abs(x-100) < 7) & (y >= 0)
    wall = (np.abs(y-145) < 7)
    black = {"both": left | right, "single": left,
             "right_corner": (left & (y <= 145)) | (wall & (x >= -100)),
             "ambiguous": wall, "empty": np.zeros_like(left),
             "blocked": np.ones_like(left)}[kind]
    mask = np.where(black, 255, 0).astype(np.uint8)
    return cv2.flip(mask, 1) if mirror else mask


class ProjectionTests(unittest.TestCase):
    def test_optical_axis_intersects_ground_at_height_over_tangent(self):
        p = GroundProjector(GroundConfig(), 640, 480)
        point = p.image_to_ground([[p.cx, p.cy]])[0]
        self.assertAlmostEqual(point[0], 0)
        self.assertAlmostEqual(point[1], 200/math.tan(math.radians(60)))

    def test_projection_round_trip_and_resolution_scaling(self):
        points = np.array([[-80, 80], [0, 120], [100, 180]], float)
        p = GroundProjector(GroundConfig(), 640, 480)
        np.testing.assert_allclose(p.image_to_ground(p.ground_to_image(points)), points, atol=1e-8)
        big = GroundProjector(GroundConfig(), 1280, 960)
        np.testing.assert_allclose(big.ground_to_image(points), 2*p.ground_to_image(points))

    def test_supplied_intrinsics_and_estimated_status(self):
        self.assertTrue(GroundConfig().approximate)
        cfg = GroundConfig(fx=450, fy=455, cx=319, cy=239)
        self.assertFalse(cfg.approximate)
        p = GroundProjector(cfg, 640, 480)
        self.assertEqual((p.fx, p.fy, p.cx, p.cy), (450, 455, 319, 239))

    def test_above_horizon_has_no_ground_point(self):
        p = GroundProjector(GroundConfig(pitch_down_deg=10), 640, 480)
        self.assertTrue(np.isnan(p.image_to_ground([[319, 0]])).all())

    def test_invalid_geometry_is_rejected(self):
        for values in ({"camera_height_mm": -1}, {"pitch_down_deg": 0},
                       {"horizontal_fov_deg": 180}, {"fx": 400}, {"fy": float("nan")},
                       {"enabled": 1}, {"grid_mm": .01}, {"boundary_clearance_mm": 300}):
            with self.assertRaises(ValueError):
                GroundConfig(**values)


class GroundPlanningTests(unittest.TestCase):
    def plan(self, kind, **kwargs):
        return GroundPlanner(GroundConfig(enabled=True, **kwargs)).plan(plane_scene(kind), VisionConfig())

    def test_single_and_double_edges_use_same_planner_without_width_history(self):
        for kind in ("single", "both"):
            result = self.plan(kind, lane_width_mm=200)
            self.assertTrue(result.valid, result.reason)
            self.assertEqual(result.direction, "straight")
            self.assertTrue(all(abs(p[0]) < 30 for p in result.path_mm))

    def test_right_and_left_turns_from_full_mask_without_near_seed(self):
        for mirror, direction in ((False, "right"), (True, "left")):
            mask = plane_scene("right_corner", mirror)
            result = GroundPlanner(GroundConfig(enabled=True, single_side_offset_mm=75)).plan(mask, VisionConfig())
            self.assertTrue(result.valid, result.reason)
            self.assertEqual(result.direction, direction)
            path = np.array(result.image_path)
            drawn = np.zeros_like(mask)
            cv2.polylines(drawn, [np.rint(path).astype(np.int32)], False, 255, 1)
            self.assertFalse(np.any((drawn > 0) & (mask > 0)))

    def test_no_boundary_or_blocked_start_does_not_invent_path(self):
        for kind in ("empty", "blocked"):
            result = self.plan(kind)
            self.assertFalse(result.valid)
            self.assertEqual(result.path_mm, ())

    def test_symmetric_wall_does_not_force_turn_direction(self):
        result = self.plan("ambiguous")
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "no_continuous_side_boundary")

    def test_large_offset_is_not_silently_reduced_to_make_a_turn(self):
        result = self.plan("right_corner", single_side_offset_mm=175)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "offset_outside_visible_road")
        self.assertEqual(result.offset_mm, 175)

    def test_integrated_result_keeps_unconnected_controller_disabled(self):
        mask = plane_scene("right_corner")
        image = cv2.cvtColor(255-mask, cv2.COLOR_GRAY2BGR)
        result = LaneTracker({"vision": {}, "ground": {"enabled": True, "single_side_offset_mm": 75}}).analyze(image)
        self.assertTrue(result.ground_enabled)
        self.assertTrue(result.reference_path_valid)
        self.assertTrue(result.ground_geometry_approximate)
        self.assertGreater(len(result.ground_path_mm), 10)
        self.assertFalse(result.valid)
        self.assertEqual(result.samples, ())

    def test_single_offset_changes_path_by_requested_distance(self):
        a = self.plan('single', single_side_offset_mm=50)
        b = self.plan('single', single_side_offset_mm=75)
        self.assertTrue(a.valid and b.valid)
        self.assertAlmostEqual(np.mean(np.array(b.path_mm)[:, 0])-np.mean(np.array(a.path_mm)[:, 0]), 25)
        self.assertEqual(b.boundary_mode, 'single_left_offset')

    def test_dual_path_is_center_even_when_single_offset_is_different(self):
        result = self.plan('both', single_side_offset_mm=50)
        self.assertTrue(result.valid)
        self.assertEqual(result.boundary_mode, 'dual_midpoint')
        self.assertLess(np.abs(np.array(result.path_mm)[:, 0]).max(), 5)

    def test_single_can_use_width_learned_from_real_double_boundary(self):
        planner = GroundPlanner(GroundConfig(enabled=True))
        both = planner.plan(plane_scene('both'), VisionConfig())
        single = planner.plan(plane_scene('single'), VisionConfig())
        self.assertTrue(both.valid and single.valid)
        self.assertAlmostEqual(single.offset_mm, both.offset_mm)
        self.assertLess(np.abs(np.array(single.path_mm)[:, 0]).max(), 5)

    def test_single_default_uses_real_half_clear_lane_width(self):
        cfg = GroundConfig()
        self.assertEqual(cfg.lane_width_mm+2*cfg.black_line_width_mm, 450)
        result = self.plan('single')
        self.assertTrue(result.valid)
        self.assertEqual(result.offset_mm, 175)


class BoundaryGeometryTests(unittest.TestCase):
    def test_normal_offset_rotates_at_right_angle(self):
        result = offset_boundary([[-200, 0], [-200, 300], [200, 300]], 175, -1)
        np.testing.assert_allclose(result, [[-25, 0], [-25, 125], [200, 125]])

    def test_pair_midpoints_are_direct_geometry(self):
        left = np.c_[np.full(10, -175), np.linspace(0, 200, 10)]
        right = np.array([[175, -10], [175, 210]])
        midpoint, width = boundary_midpoints(left, right)
        np.testing.assert_allclose(midpoint[:, 0], 0)
        np.testing.assert_allclose(width, 350)

    def test_curved_boundary_offsets_follow_each_segment(self):
        points = np.array([[-150, 0], [-150, 70], [-130, 140], [-80, 190]], float)
        result = offset_boundary(points, 50, -1)
        for i in range(len(points)-1):
            direction = points[i+1]-points[i]
            for offset_point in result[i:i+2]:
                delta = offset_point-points[i]
                distance = abs(direction[0]*delta[1]-direction[1]*delta[0])/np.linalg.norm(direction)
                self.assertAlmostEqual(distance, 50)


if __name__ == "__main__":
    unittest.main()
