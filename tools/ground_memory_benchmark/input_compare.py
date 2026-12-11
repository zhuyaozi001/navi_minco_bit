#!/usr/bin/env python3
"""Compare input-fault replays; report state changes, not ground-truth errors."""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from fault_compare import Memory, load_frames
from probe_memory import index

POLICIES = ((.5, 1), (.5, 2), (1., 1), (1., 2))


def read_replay(folder):
    meta = json.loads((folder / 'replay.json').read_text())
    files = sorted((folder / 'frames').glob('frame_*.npz'))
    observations = load_frames(folder / 'frames')
    memories = {p: Memory(*p) for p in POLICIES}
    output = []
    for file, (stamp, seeds) in zip(files, observations):
        caches = {p: memory.update(stamp, seeds) for p, memory in memories.items()}
        with np.load(file) as d:
            res = float(d['resolution'])
            ox, oy = d['origin']
            height, width = d['shape']
            grid = d['grid'].reshape(height, width)
            def voxel_set(name):
                points = d[name]
                points = points[(points['x'] >= -2.3) & (points['x'] < -1.9) &
                                (points['y'] >= -.15) & (points['y'] < .45)]
                return {(index(q['x'], res), index(q['y'], res), index(q['z'], res)) for q in points}
            occ, unknown = voxel_set('occupied'), voxel_set('unknown')
            cells = {}
            for q in d['height']:
                x, y = float(q['x']), float(q['y'])
                if not (-2.25 <= x < -1.95 and -.1 <= y < .4):
                    continue
                ix, iy = int(np.floor((x-ox)/res)), int(np.floor((y-oy)/res))
                if not (0 <= ix < width and 0 <= iy < height):
                    continue
                key = (round(x, 3), round(y, 3))
                state = int(grid[iy, ix])
                result = {'base': state, 'ground_height': float(q['ground_z']) if np.isfinite(q['ground_z']) else None}
                for policy, cache in caches.items():
                    output_state = state
                    saved = cache.get(key)
                    result[f'{policy[0]}s_confirm{policy[1]}_height'] = float(saved[0]) if saved else None
                    if state == 100 and saved:
                        gx, gy = index(x, res), index(y, res)
                        voxels = [(gx, gy, index(saved[0] + res * n, res)) for n in range(1, 5)]
                        if not any(v in occ or v in unknown for v in voxels):
                            output_state = 66
                    result[f'{policy[0]}s_confirm{policy[1]}'] = output_state
                cells[key] = result
            original_time = stamp - meta['replay_start_sim'] + meta['input_first_stamp']
            output.append((original_time, cells))
    return meta, sorted(output)


def compare(base, perturbed, start, end):
    counts = Counter()
    for t, reference in base:
        if not start <= t < end:
            continue
        if not perturbed:
            break
        t2, sample = min(perturbed, key=lambda row: abs(row[0] - t))
        if abs(t2 - t) > .075:
            continue
        counts['matched_frames'] += 1
        counts['max_skew_ms'] = max(counts['max_skew_ms'], round(abs(t2-t)*1000, 3))
        for cell in set(reference) & set(sample):
            counts['matched_cell_frames'] += 1
            for name in reference[cell]:
                a, b = reference[cell][name], sample[cell][name]
                if name.endswith('_height'):
                    if (a is None) != (b is None):
                        counts[f'{name}:availability_changed'] += 1
                    elif a is not None and abs(a-b) > .025:
                        counts[f'{name}:height_changed_over_2_5cm'] += 1
                    continue
                if a != b:
                    counts[f'{name}:{a}->{b}'] += 1
    return dict(counts)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--replays', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--repeat', type=Path)
    args = p.parse_args()
    datasets = {name: read_replay(args.replays / name) for name in ('none', 'ground_point', 'pose_shift')}
    base = datasets['none'][1]
    result = {'limits': ['ROG input perturbations, not the localization frontend',
                         'offline memory prototype; no changes to navigation',
                         'comparison is temporal nearest-neighbor, not identical snapshots',
                         'state changes are not labeled false positives or false negatives'],
              'frames': {k: len(v[1]) for k, v in datasets.items()},
              'injections': {k: v[0]['injections'] for k, v in datasets.items()},
              'ground_point_10_2_to_11_5': compare(base, datasets['ground_point'][1], 10.2, 11.5),
              'pose_shift_11_to_13': compare(base, datasets['pose_shift'][1], 11., 13.)}
    if args.repeat:
        _, repeat = read_replay(args.repeat)
        result['frames']['repeat'] = len(repeat)
        result['baseline_repeat_10_2_to_11_5'] = compare(base, repeat, 10.2, 11.5)
        result['baseline_repeat_11_to_13'] = compare(base, repeat, 11., 13.)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
