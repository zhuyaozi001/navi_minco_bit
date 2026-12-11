#!/usr/bin/env python3

import unittest

from hole_crossing import evaluate_hole_crossings


class HoleCrossingTest(unittest.TestCase):
    def setUp(self):
        self.gates = {
            "T": {
                "center": [0.0, 0.0],
                "normal_xy": [1.0, 0.0],
                "half_length": 0.5,
                "confirm_distance": 0.4,
            }
        }

    def evaluate(self, points):
        trajectory = [
            {"stamp": float(index), "x": x, "y": y, "z": z}
            for index, (x, y, z) in enumerate(points)
        ]
        return evaluate_hole_crossings(trajectory, self.gates)

    def test_forward_sparse_segment(self):
        crossings, _ = self.evaluate([(-1, 0, 0), (1, 0, 0)])
        self.assertEqual(len(crossings), 1)
        self.assertEqual(crossings[0]["direction"], "forward")

    def test_reverse_sparse_segment(self):
        crossings, _ = self.evaluate([(1, 0, 0), (-1, 0, 0)])
        self.assertEqual(len(crossings), 1)
        self.assertEqual(crossings[0]["direction"], "reverse")

    def test_both_directions(self):
        crossings, _ = self.evaluate([(-1, 0, 0), (1, 0, 0), (-1, 0, 0)])
        self.assertEqual(len(crossings), 2)

    def test_near_gate_is_not_crossing(self):
        crossings, _ = self.evaluate([(-1, 0, 0), (0.2, 0, 0)])
        self.assertEqual(crossings, [])

    def test_outside_gate_is_not_crossing(self):
        crossings, _ = self.evaluate([(-1, 0.8, 0), (1, 0.8, 0)])
        self.assertEqual(crossings, [])

    def test_entry_then_retreat_is_not_crossing(self):
        crossings, summary = self.evaluate([(-1, 0, 0), (-0.2, 0, 0), (-1, 0, 0)])
        self.assertEqual(crossings, [])
        self.assertEqual(summary["T"]["forward"]["aborted_entries"], 1)

    def test_unhealthy_gt_does_not_bridge_crossing(self):
        crossings, _ = self.evaluate([(-1, 0, 0), (0, 0, -999), (1, 0, 0)])
        self.assertEqual(crossings, [])

    def test_start_after_entry_is_not_crossing(self):
        crossings, _ = self.evaluate([(0, 0, 0), (1, 0, 0)])
        self.assertEqual(crossings, [])


if __name__ == "__main__":
    unittest.main()
