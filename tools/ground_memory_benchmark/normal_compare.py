#!/usr/bin/env python3
"""Compare offline ground-memory policies on the same recorded ROG snapshots."""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from fault_compare import Memory, load_frames
from probe_memory import index


def run(folder, hold, confirmations, from_stamp, until_stamp):
    files = sorted(folder.glob('frame_*.npz'))
    observations = load_frames(folder)
    memory, counts = Memory(hold, confirmations), Counter()
    for path, (stamp, seeds) in zip(files, observations):
        cache = memory.update(stamp, seeds)
        if not from_stamp <= stamp <= until_stamp:
            continue
        with np.load(path) as data:
            res = float(data['resolution'])
            ox, oy = data['origin']
            h, w = data['shape']
            grid = data['grid'].reshape(h, w)
            occ = {(index(p['x'], res), index(p['y'], res), index(p['z'], res)) for p in data['occupied']}
            unknown = {(index(p['x'], res), index(p['y'], res), index(p['z'], res)) for p in data['unknown']}
            for p in data['height']:
                x, y = float(p['x']), float(p['y'])
                if not (-2.25 <= x < -1.95 and -.1 <= y < .4):
                    continue
                ix, iy = int(np.floor((x-ox)/res)), int(np.floor((y-oy)/res))
                if not (0 <= ix < w and 0 <= iy < h) or grid[iy, ix] != 100:
                    continue
                counts['occupied_cell_frames'] += 1
                saved = cache.get((round(x, 3), round(y, 3)))
                if saved is None:
                    counts['no_memory'] += 1
                    continue
                gx, gy = index(x, res), index(y, res)
                voxels = [(gx, gy, index(saved[0] + res*n, res)) for n in range(1, 5)]
                if any(v in occ for v in voxels):
                    counts['body_occupied'] += 1
                elif any(v in unknown for v in voxels):
                    counts['body_unknown'] += 1
                else:
                    counts['candidate_free'] += 1
    return dict(counts)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--from-stamp', type=float, default=0.)
    parser.add_argument('--until-stamp', type=float, default=float('inf'))
    args = parser.parse_args()
    results = {f'{hold}s_confirm{n}': run(args.capture, hold, n, args.from_stamp, args.until_stamp)
               for hold in (.5, 1.) for n in (1, 2)}
    result = {'source': str(args.capture), 'roi_camera_init': [-2.25, -1.95, -.1, .4],
              'limitations': ['offline candidate, no change to live navigation',
                              'voxel and projection messages not atomic, <= 50ms apart',
                              'no ground truth collision labels; counts are cell-frames'],
              'results': results}
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
