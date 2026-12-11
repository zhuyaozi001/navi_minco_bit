#!/usr/bin/env python3
"""Offline, conservative ground-memory probe on recorded ROG frames.

Not a navigation implementation or an estimate of a trained safety threshold.
Runs only against a specified ROI and records how often cached ground could
change a projected obstacle when every body voxel is observed free.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np


def index(value, resolution):
    return int(np.floor(float(value) / resolution + 1e-5))


def run(files, timeout, roi, from_stamp):
    cache = {}
    counts = Counter()
    examples = []
    for path in files:
        with np.load(path) as d:
            stamp = float(d['stamp'])
            skew = abs(float(d['skew_s']))
            if skew > 0.05:
                continue
            resolution = float(d['resolution'])
            ox, oy = d['origin']
            height, width = d['shape']
            grid = d['grid'].reshape(height, width)
            reasons = d['reason'].reshape(height, width)
            occ = {(index(p['x'], resolution), index(p['y'], resolution), index(p['z'], resolution)) for p in d['occupied']}
            unknown = {(index(p['x'], resolution), index(p['y'], resolution), index(p['z'], resolution)) for p in d['unknown']}
            for p in d['height']:
                x, y = float(p['x']), float(p['y'])
                if not (roi[0] <= x < roi[1] and roi[2] <= y < roi[3]):
                    continue
                ix, iy = int(np.floor((x-ox)/resolution)), int(np.floor((y-oy)/resolution))
                if not (0 <= ix < width and 0 <= iy < height):
                    continue
                cell = (index(x, resolution), index(y, resolution))
                state, reason = int(grid[iy, ix]), int(reasons[iy, ix])
                evaluate = stamp >= from_stamp
                if evaluate:
                    counts[f'baseline_type_{state}'] += 1
                if (state == 66 and reason == 4 and np.isfinite(p['ground_z']) and
                    np.isfinite(p['vertical_clearance']) and p['vertical_clearance'] >= 0.24 and
                    p['body_occupied'] == 0 and p['body_free'] >= 2 and p['body_unknown'] == 0):
                    cache[cell] = (float(p['ground_z']), stamp)
                    if evaluate:
                        counts['memory_observations'] += 1
                if state != 100 or not evaluate:
                    continue
                counts['occupied_cell_frames'] += 1
                saved = cache.get(cell)
                if not saved or stamp - saved[1] > timeout:
                    counts['no_fresh_memory'] += 1
                    continue
                counts['occupied_with_memory'] += 1
                ground = saved[0]
                layers = [index(ground + resolution * n, resolution) for n in range(1, 5)]
                voxels = [(cell[0], cell[1], z) for z in layers]
                if any(v in occ for v in voxels):
                    counts['body_occupied'] += 1
                elif any(v in unknown for v in voxels):
                    counts['body_unknown'] += 1
                else:
                    counts['body_observed_free_candidate'] += 1
                    if len(examples) < 20:
                        examples.append({'stamp': stamp, 'x': x, 'y': y,
                                         'ground': ground, 'memory_age_s': stamp - saved[1],
                                         'voxel_projection_skew_s': skew})
    return {**dict(counts), 'candidate_examples': examples}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--capture', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--roi', type=float, nargs=4, required=True)
    p.add_argument('--from-stamp', type=float, default=0.0)
    p.add_argument('--timeouts', type=float, nargs='+', default=[0.5, 1.0, 2.0, 5.0])
    a = p.parse_args()
    files = sorted(a.capture.glob('frame_*.npz'))
    if not files:
        raise SystemExit('no frames')
    result = {'scope': 'exploratory offline probe only, not deployment or final training',
              'frame_count': len(files), 'roi_camera_init': a.roi,
              'from_stamp': a.from_stamp,
              'results': {str(t): run(files, t, a.roi, a.from_stamp) for t in a.timeouts},
              'limitations': ['two independent visualization callbacks, up to 0.05 s skew',
                              'body bands use voxel centres; unmodelled spatial/pose uncertainty',
                              'ROI is not a complete labelled obstacle benchmark',
                              'recorded 3D visualization is bounded by sensor-centred window']}
    a.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
