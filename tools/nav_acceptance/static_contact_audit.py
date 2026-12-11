#!/usr/bin/env python3
"""Audit sampled simulated poses against the static scene mesh, not Gazebo contact forces."""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

GEOMETRY = Path('/home/gwood/codex_artifacts/module_repair/full_chain_oracle/ideal_reference')


def suspicious_contacts(parts, tolerance):
    """Retain non-support contacts; penetration magnitude is a screening signal."""
    found = []
    for part in parts:
        for contact in part['contacts']:
            if part['kind'] == 'box' or contact['normal'][2] < 0.7:
                if abs(contact['depth']) > tolerance:
                    found.append({'link': part['link'], **contact})
    return found


def audit(trajectory, model, output, interval=0.1, tolerance=0.00017):
    if interval <= 0 or tolerance < 0:
        raise ValueError('invalid sampling interval or tolerance')
    sys.path.insert(0, str(GEOMETRY))
    import geometry
    import numpy as np
    from scipy.spatial.transform import Rotation
    geometry.VEHICLE = Path(model)
    scene = geometry.Scene()
    parts, _ = geometry.vehicle_geometry()
    events, count, previous, max_gap = [], 0, None, 0.0
    first, last = None, None
    with Path(trajectory).open(newline='') as stream:
        for row in csv.DictReader(stream):
            t = float(row['sim_time_s'])
            values = [float(row[k]) for k in ('x_m','y_m','z_m','qx','qy','qz','qw')]
            if not math.isfinite(t) or not all(math.isfinite(v) for v in values):
                raise ValueError('nonfinite ground truth')
            if previous is not None and t < previous:
                raise ValueError('nonmonotonic sampled time')
            if previous is not None and t - previous < interval:
                continue
            if previous is not None:
                max_gap = max(max_gap, t - previous)
            previous = last = t
            first = t if first is None else first
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_quat(values[3:]).as_matrix()
            transform[:3, 3] = values[:3]
            contacts = suspicious_contacts(scene.pose_geometry(transform, parts), tolerance)
            count += 1
            if contacts:
                events.append({'sim_time_s': t, 'position_m': values[:3], 'contacts': contacts})
    if not count:
        raise ValueError('empty trajectory')
    result = {'status': 'suspected_contact' if events else 'no_sampled_contact',
              'sample_count': count, 'first_sim_s': first, 'last_sim_s': last,
              'max_sample_gap_s': max_gap, 'sample_interval_s': interval,
              'depth_tolerance_m': tolerance, 'vehicle_model': str(model),
              'event_count': len(events), 'events': events,
              'limitations': ['Static mesh and recorded SDF collision shapes only; the SDF has no chassis body collision.',
                  'Discrete pose screening, not continuous collision detection or measured Gazebo contact force.',
                  'Wheel support filtered by normal; numerical depth magnitude is a screening signal.',
                  'Dynamic obstacles are not evaluated. No detected sample does not prove no collision.']}
    Path(output).write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('trajectory'); p.add_argument('model'); p.add_argument('output')
    p.add_argument('--interval', type=float, default=0.1)
    args = p.parse_args()
    result = audit(args.trajectory, args.model, args.output, args.interval)
    print(json.dumps({k: v for k, v in result.items() if k not in ('events', 'limitations')}))

if __name__ == '__main__':
    main()
