#!/usr/bin/env python3
"""Checks the integration contract independently of ROS scheduling."""

import math
import unittest

from sentry_simulation.imu_integrated_filter import ImuIntegrator


class IntegratedImuTest(unittest.TestCase):
    def test_steady_input_is_published_at_200_hz(self):
        integrator = ImuIntegrator()
        output = []
        for i in range(11):
            result = integrator.add(i * 1_000_000, (0, 0, 0, 1), (2, 0, 9.81), (0, 0, 1))
            if result is not None:
                output.append((i, result))
        self.assertEqual([item[0] for item in output], [5, 10])
        for _, (acceleration, angular_velocity) in output:
            for actual, expected in zip(acceleration, (2, 0, 9.81)):
                self.assertAlmostEqual(actual, expected)
            self.assertAlmostEqual(angular_velocity[2], 1)

    def test_short_impulse_contributes_to_average(self):
        integrator = ImuIntegrator()
        result = None
        for i in range(6):
            result = integrator.add(i * 1_000_000, (0, 0, 0, 1),
                                    (10 if i == 2 else 0, 0, 9.81), (0, 0, 0))
        self.assertAlmostEqual(result[0][0], 2.0)

    def test_rotating_frame_preserves_constant_world_acceleration(self):
        integrator = ImuIntegrator()
        result = None
        for i in range(6):
            angle = i * math.pi / 10
            q = (0, 0, math.sin(angle / 2), math.cos(angle / 2))
            body = (math.cos(angle), -math.sin(angle), 9.81)
            result = integrator.add(i * 1_000_000, q, body, (0, 0, 0))
        self.assertAlmostEqual(result[0][0], 0.0, places=7)
        self.assertAlmostEqual(result[0][1], -1.0, places=7)

    def test_gap_discards_partial_window(self):
        integrator = ImuIntegrator()
        for stamp in (0, 1, 2, 4, 5, 6, 7, 8):
            self.assertIsNone(integrator.add(stamp * 1_000_000, (0, 0, 0, 1),
                                             (0, 0, 9.81), (0, 0, 0)))
        result = integrator.add(9_000_000, (0, 0, 0, 1), (0, 0, 9.81), (0, 0, 0))
        self.assertIsNotNone(result)
        self.assertEqual(integrator.gaps, 1)

    def test_nonfinite_measurement_clears_partial_window(self):
        integrator = ImuIntegrator()
        integrator.add(0, (0, 0, 0, 1), (0, 0, 9.81), (0, 0, 0))
        self.assertIsNone(integrator.add(1_000_000, (0, 0, 0, 1),
                                         (float('nan'), 0, 9.81), (0, 0, 0)))
        self.assertEqual(integrator.gaps, 1)
        self.assertIsNone(integrator.last)


if __name__ == '__main__':
    unittest.main()
