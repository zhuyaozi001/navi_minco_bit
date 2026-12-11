#!/usr/bin/env python3
"""Checks for reproducible waypoint scenarios."""
import csv
import math
import json
import tempfile
import unittest
from pathlib import Path
from waypoint_benchmark import obstacle_request, sample_routes, sample_seven_regions, SEVEN_REGION_POINTS, tilt_degrees
from static_contact_audit import suspicious_contacts


class SamplingChecks(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        for name, base in [('center', 0), ('spawn', 10)]:
            with (self.root / name).open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=['x_m', 'y_m', 'component'])
                writer.writeheader()
                for i in range(8):
                    writer.writerow({'x_m': base + i, 'y_m': i, 'component': 2})

    def tearDown(self):
        self.temp.cleanup()

    def test_reproducible_order_and_two_regions(self):
        a = sample_routes(self.root / 'center', self.root / 'spawn', 30, 6, 42)
        self.assertEqual(a, sample_routes(self.root / 'center', self.root / 'spawn', 30, 6, 42))
        self.assertNotEqual(a, sample_routes(self.root / 'center', self.root / 'spawn', 30, 6, 43))
        self.assertEqual({'center', 'spawn_right'}, {r['points'][0]['region'] for r in a})
        for route in a:
            points = route['points']
            self.assertEqual(6, len(points))
            self.assertEqual({'center', 'spawn_right'}, {p['region'] for p in points})
            self.assertEqual(6, len({(p['x'], p['y']) for p in points}))
            self.assertEqual(1, len({p['component'] for p in points}))

    def test_limits(self):
        for n in (1, 7):
            with self.assertRaises(ValueError):
                sample_routes(self.root / 'center', self.root / 'spawn', 1, n, 1)
        self.assertEqual(2, len(sample_routes(self.root / 'center', self.root / 'spawn', 1, 2, 1)[0]['points']))

    def test_seven_regions_sampling_and_seed(self):
        catalog = json.loads(SEVEN_REGION_POINTS.read_text(encoding='utf-8'))
        first = sample_seven_regions(catalog, 100, 42)
        self.assertEqual(first, sample_seven_regions(catalog, 100, 42))
        self.assertNotEqual(first, sample_seven_regions(catalog, 100, 43))
        for route in first:
            self.assertEqual(7, len(route['points']))
            for idx, point in enumerate(route['points']):
                self.assertIn(point['point_number'], catalog['regions'][idx])
                self.assertEqual(f'region_{idx + 1}', point['region'])

    def test_seven_regions_rejects_bad_catalog(self):
        catalog = json.loads(SEVEN_REGION_POINTS.read_text(encoding='utf-8'))
        catalog['regions'][1].append(catalog['regions'][0][0])
        with self.assertRaises(ValueError):
            sample_seven_regions(catalog, 1, 42)

    def test_tilt_detects_roll_and_pitch(self):
        s, c = math.sin(math.pi / 4), math.cos(math.pi / 4)
        self.assertAlmostEqual(tilt_degrees(s, 0, 0, c)[0], 90)
        self.assertAlmostEqual(tilt_degrees(0, s, 0, c)[1], 90)
        self.assertIsNone(tilt_degrees(0, 0, 0, 0))

    def test_support_and_obstacle_contacts_are_distinguished(self):
        parts = [{"kind": "sphere", "link": "wheel", "contacts": [{"depth": 0.01, "normal": [0, 0, 1]}]},
                 {"kind": "sphere", "link": "wheel", "contacts": [{"depth": 0.01, "normal": [1, 0, 0]}]},
                 {"kind": "box", "link": "lidar", "contacts": [{"depth": 0.00001, "normal": [0, 0, 1]}]}]
        self.assertEqual(["wheel"], [p["link"] for p in suspicious_contacts(parts, 0.00017)])

    def test_obstacle_requests_and_invalid_input(self):
        box = {'name': 'eval_dynamic_box', 'xyz': [20.25, 6.5, 0.5],
               'size': [0.6, 0.6, 1.0], 'move_to': [20.25, 5.0, 0.5]}
        world, service, _, request = obstacle_request(box, 'spawn')
        self.assertEqual(('default', 'create'), (world, service))
        self.assertIn('<size>0.6 0.6 1.0</size>', request)
        self.assertIn('y: 5.0', obstacle_request(box, 'move')[3])
        for changed in ({'size': [0, 1, 1]}, {'xyz': [float('nan'), 0, 0]}, {'name': 'bad name'}):
            with self.assertRaises(ValueError):
                obstacle_request({**box, **changed}, 'spawn')


if __name__ == '__main__':
    unittest.main()
