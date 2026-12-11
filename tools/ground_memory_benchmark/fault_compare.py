#!/usr/bin/env python3
"""Counterfactual memory-only replay of recorded ROG projection evidence.

Faults are applied to extracted ground candidates, not sensors, localization,
ROG voxel integration or the navigation stack. Reproducible fixed-frame replay.
"""
import argparse
import json
from pathlib import Path

import numpy as np


def load_frames(folder):
    frames = []
    for path in sorted(folder.glob('frame_*.npz')):
        with np.load(path) as d:
            stamp = float(d['stamp'])
            res = float(d['resolution'])
            origin = d['origin']
            h, w = d['shape']
            grid, reasons = d['grid'].reshape(h, w), d['reason'].reshape(h, w)
            measurements = {}
            for p in d['height']:
                x, y = float(p['x']), float(p['y'])
                if not (-2.25 <= x < -1.95 and -.1 <= y < .4):
                    continue
                ix = int(np.floor((x - origin[0]) / res))
                iy = int(np.floor((y - origin[1]) / res))
                if not (0 <= ix < w and 0 <= iy < h):
                    continue
                if (grid[iy, ix] == 66 and reasons[iy, ix] == 4 and
                    np.isfinite(p['ground_z']) and np.isfinite(p['vertical_clearance']) and
                    p['vertical_clearance'] >= .24 and p['body_occupied'] == 0 and
                    p['body_free'] >= 2 and p['body_unknown'] == 0):
                    key = (round(x, 3), round(y, 3))
                    measurements[key] = float(p['ground_z'])
            frames.append((stamp, measurements))
    return frames


class Memory:
    def __init__(self, hold, confirm):
        self.hold, self.confirm = hold, confirm
        self.cache, self.pending = {}, {}

    def update(self, stamp, measurements):
        for key, z in measurements.items():
            if self.confirm == 1:
                self.cache[key] = (z, stamp)
                continue
            old = self.cache.get(key)
            if old and abs(old[0] - z) > 0.05 + 1e-6:
                self.cache.pop(key, None)
            pending = self.pending.get(key)
            if pending and stamp - pending[1] <= self.hold and abs(pending[0] - z) <= .05 + 1e-6:
                self.cache[key] = ((pending[0] + z) / 2, stamp)
                self.pending.pop(key, None)
            else:
                self.pending[key] = (z, stamp)
        self.cache = {k: v for k, v in self.cache.items() if stamp - v[1] <= self.hold + 1e-9}
        return self.cache


def evaluate(frames, hold, confirm, scenario):
    reference, changed = Memory(hold, confirm), Memory(hold, confirm)
    rows, injected = [], False
    target = (-2.025, 0.075)
    for stamp, observations in frames:
        modified = dict(observations)
        if scenario == 'outlier' and not injected and stamp >= 9.477 - 1e-6 and target in modified:
            modified[target] += .10
            injected = True
        if scenario == 'pose_shift' and 11.0 <= stamp < 12.0:
            modified = {(round(x + .10, 3), y): z for (x, y), z in observations.items()}
        good = reference.update(stamp, observations)
        faulty = changed.update(stamp, modified)
        if scenario == 'outlier':
            ref_value, value = good.get(target), faulty.get(target)
            rows.append({'t': stamp, 'baseline_height': ref_value[0] if ref_value else None,
                         'fault_height': value[0] if value else None,
                         'wrong_height': bool(ref_value and value and abs(value[0] - ref_value[0]) > .05 + 1e-6),
                         'lost_memory': bool(ref_value and not value)})
        elif scenario == 'pose_shift':
            diff = set(good) ^ set(faulty)
            rows.append({'t': stamp, 'baseline_cells': len(good), 'fault_cells': len(faulty),
                         'changed_availability': len(diff),
                         'different_height': sum(abs(good[k][0] - faulty[k][0]) > .05 + 1e-6
                                                 for k in set(good) & set(faulty))})
    if scenario == 'outlier' and not injected:
        raise ValueError('target injection observation missing')
    return rows


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--capture', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    frames = load_frames(a.capture)
    if not frames:
        raise SystemExit('no input frames')
    result = {'source': str(a.capture), 'frames': len(frames),
              'faults': {'outlier': {'cell': [-2.025, .075], 'first_at_or_after_s': 9.477,
                                      'height_error_m': .10},
                         'pose_shift': {'start_s': 11.0, 'end_s': 12.0,
                                        'candidate_xy_shift_m': [.10, 0.0]}},
              'limitations': ['faults injected after ROG classification, not into sensor or localization',
                              'no ground-truth collision labels or downstream navigation',
                              'two confirmations and immediate conflict invalidation are offline prototypes',
                              'sampling is irregular; counts are sampled frames, not continuous duration'],
              'runs': {}}
    for hold in (.5, 1.0):
        for confirm in (1, 2):
            for scenario in ('outlier', 'pose_shift'):
                result['runs'][f'{hold}s_confirm{confirm}_{scenario}'] = evaluate(frames, hold, confirm, scenario)
    a.output.write_text(json.dumps(result, indent=2) + '\n')
    print('wrote', a.output, 'frames', len(frames))


if __name__ == '__main__':
    main()
