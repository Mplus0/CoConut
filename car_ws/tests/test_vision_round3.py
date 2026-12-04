"""终点语义、控制参考契约和轻量模式交接约束。"""
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from corner_path import finish_markings, handoff_path
from vision import LaneTracker, VisionConfig, reference_quality


def finish_scene(wall=False):
    mask = np.zeros((240, 320), np.uint8)
    mask[:, 40:50] = mask[:, 270:280] = 255
    for a, b in ((50, 72), (100, 130), (190, 220), (248, 270)):
        mask[150:155, a:b] = 255
    if wall:
        mask[78:84, 40:280] = 255
    return mask


class FinishTests(unittest.TestCase):
    def test_two_internal_bars_with_attached_end_bars(self):
        mask = finish_scene()
        marking = finish_markings(mask)
        self.assertTrue(marking['candidate'])
        cleaned = mask.copy(); cleaned[marking['paint'] > 0] = 0
        self.assertTrue((cleaned[:, 40:50] == 255).all())
        self.assertTrue((cleaned[:, 270:280] == 255).all())
        self.assertEqual(cleaned[152, 115], 0)
        self.assertEqual(cleaned[152, 65], 0)

    def test_true_continuous_wall_is_preserved(self):
        mask = finish_scene(wall=True)
        marking = finish_markings(mask)
        self.assertTrue(marking['candidate'])
        self.assertFalse(marking['paint'][78:84, 40:280].any())
        mask = np.zeros((240, 320), np.uint8); mask[148:156] = 255
        self.assertFalse(finish_markings(mask)['candidate'])

    def test_confirmed_finish_emits_once_and_tracks(self):
        frame = cv2.cvtColor(255-finish_scene(), cv2.COLOR_GRAY2BGR)
        tracker = LaneTracker()
        results = [tracker.analyze(frame, now=n/30) for n in range(8)]
        self.assertFalse(results[0].finish_confirmed)
        self.assertEqual(sum(r.finish_event for r in results), 1)
        for r in results[2:]:
            self.assertTrue(r.finish_confirmed)
            self.assertTrue(r.finish_tracking)
            self.assertEqual(r.mode, 'tracking')
            self.assertEqual(r.turn_direction, '')


class ReferenceContractTests(unittest.TestCase):
    def check(self, length, ys, confidence=.8):
        p = np.c_[np.zeros(len(ys)), np.linspace(0, length, len(ys))]
        uv = np.c_[np.full(len(ys), 160), ys]
        return reference_quality(p, uv, VisionConfig(), confidence)

    def test_near_far_and_lookahead_required_for_full_reference(self):
        q = self.check(240, np.linspace(220, 50, 40))
        self.assertTrue(q['near_valid'] and q['far_valid'] and q['control_reference_valid'])
        self.assertGreater(q['effective_lookahead_mm'], 120)
        self.assertEqual(q['reference_status'], 'control_ready')

    def test_short_near_reference_is_not_control_ready(self):
        q = self.check(80, np.linspace(195, 133, 15))
        self.assertTrue(q['near_valid'])
        self.assertFalse(q['far_valid'] or q['control_reference_valid'])
        self.assertLess(q['effective_lookahead_mm'], 120)
        self.assertLess(q['reference_reliability'], .5)

    def test_far_only_has_no_effective_control_lookahead(self):
        q = self.check(200, np.linspace(115, 80, 15))
        self.assertFalse(q['near_valid'] or q['control_reference_valid'])
        self.assertTrue(q['far_valid'])
        self.assertEqual(q['effective_lookahead_mm'], 0)

    def test_invalid_has_no_coverage_or_confidence(self):
        q = reference_quality([], [], VisionConfig(), .9)
        self.assertFalse(q['near_valid'] or q['far_valid'] or q['control_reference_valid'])
        self.assertEqual(q['reference_reliability'], 0)

    def test_low_reliability_cannot_be_control_ready(self):
        q = self.check(240, np.linspace(220, 50, 40), .3)
        self.assertFalse(q['control_reference_valid'])
        self.assertEqual(q['reference_status'], 'low_reliability')


class HandoffTests(unittest.TestCase):
    def test_handoff_only_adjusts_near_segment(self):
        y = np.linspace(0, 240, 81)
        current = np.c_[y*0, y]
        previous = np.c_[y*.3, y]
        adjusted, changed = handoff_path(current, previous, 0.)
        self.assertTrue(changed)
        np.testing.assert_array_equal(adjusted[0], current[0])
        np.testing.assert_allclose(adjusted[y >= 100], current[y >= 100])
        self.assertLess(np.abs(adjusted-current).max(), 10.)


if __name__ == '__main__':
    unittest.main()
