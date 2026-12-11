#!/usr/bin/env python3
"""Reproducible ordered waypoint sampling and evaluation against a running simulation."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import random
import re
import subprocess
import time

CANDIDATES = Path('/home/gwood/codex_artifacts/module_repair/random_route_candidates/annotated_regions_v5')
ARTIFACTS = CANDIDATES.parent
SEVEN_REGION_POINTS = Path(__file__).with_name('seven_region_points.json')
SIM_RUNNER = ARTIFACTS / 'run_seed10_route_voxel040_goal006_20261206.py'


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def obstacle_request(config, operation):
    """Create a deterministic Gazebo request; set_pose is a teleport, not continuous motion."""
    name, world = config['name'], config.get('world', 'default')
    if not all(re.fullmatch(r'[A-Za-z0-9_-]+', s) for s in (name, world)):
        raise ValueError('invalid obstacle name or world')
    def vector(key, positive=False):
        values = config[key]
        if len(values) != 3 or any(not isinstance(v, (int, float)) or not math.isfinite(v) or (positive and v <= 0) for v in values):
            raise ValueError(f'invalid obstacle {key}')
        return [float(v) for v in values]
    if operation == 'spawn':
        x, y, z = vector('xyz')
        sx, sy, sz = vector('size', True)
        sdf = (f'<sdf version="1.6"><model name="{name}"><static>true</static>'
               f'<pose>{x} {y} {z} 0 0 0</pose><link name="link">'
               f'<collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
               f'<visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual>'
               '</link></model></sdf>')
        return world, 'create', 'ignition.msgs.EntityFactory', f"sdf: '{sdf}'"
    if operation == 'move':
        x, y, z = vector('move_to')
        return world, 'set_pose', 'ignition.msgs.Pose', f'name: "{name}" position: {{x: {x}, y: {y}, z: {z}}}'
    raise ValueError('unknown obstacle operation')


def call_obstacle(config, operation):
    world, service, reqtype, request = obstacle_request(config, operation)
    completed = subprocess.run(['ign', 'service', '-s', f'/world/{world}/{service}',
                                '--reqtype', reqtype, '--reptype', 'ignition.msgs.Boolean',
                                '--timeout', '3000', '--req', request],
                               capture_output=True, text=True, timeout=5, check=False)
    return {'operation': operation, 'returncode': completed.returncode,
            'output': completed.stdout.strip(), 'stderr': completed.stderr.strip(),
            'accepted': completed.returncode == 0 and re.search(r'\btrue\b', completed.stdout, re.I) is not None}


def atomic_json(path, value):
    path = Path(path)
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')
    os.replace(tmp, path)


def tilt_degrees(x, y, z, w):
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm <= 1e-9:
        return None
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    roll = math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)))
    pitch = math.degrees(math.asin(max(-1., min(1., 2*(w*y-z*x)))))
    return abs(roll), abs(pitch)


def sample_routes(center, spawn, count, points, seed):
    if not 2 <= points <= 6 or count < 1:
        raise ValueError('points must be 2–6 and count must be positive')
    pools = {}
    for name, path in [('center', center), ('spawn_right', spawn)]:
        with Path(path).open(newline='') as f:
            pools[name] = [(float(r['x_m']), float(r['y_m']), int(r['component'])) for r in csv.DictReader(f)]
        if not pools[name]:
            raise ValueError(f'empty region: {name}')
    rng = random.Random(seed)
    routes = []
    for index in range(count):
        # Both regions appear; their order, including the spawn region, is random.
        regions = ['center', 'spawn_right'] + [rng.choice(('center', 'spawn_right')) for _ in range(points - 2)]
        rng.shuffle(regions)
        selected = []
        used = set()
        for region in regions:
            candidates = [p for p in pools[region] if (p[0], p[1]) not in used and
                          (not selected or p[2] == selected[0]['component'])]
            if not candidates:
                raise ValueError('not enough distinct points in the same reachable component')
            x, y, component = rng.choice(candidates)
            used.add((x, y))
            selected.append({'region': region, 'x': x, 'y': y, 'component': component})
        routes.append({'id': f'route_{index + 1:04d}', 'points': selected})
    return routes


def sample_seven_regions(catalog, count, seed):
    """Select one numbered point per region in order; the first is the spawn."""
    if count < 1:
        raise ValueError('run count must be positive')
    regions = catalog['regions']
    entries = catalog['points']
    numbers = [p['number'] for p in entries]
    if len(regions) != 7 or any(not region for region in regions):
        raise ValueError('exactly seven nonempty regions are required')
    if len(numbers) != len(set(numbers)):
        raise ValueError('duplicate point numbers in catalog')
    points = {p['number']: p for p in entries}
    flattened = [number for region in regions for number in region]
    if len(flattened) != len(set(flattened)) or set(flattened) != set(points):
        raise ValueError('regions must partition the point catalog')
    if any(not all(isinstance(p[k], (int, float)) and math.isfinite(p[k]) for k in ('x', 'y')) for p in entries):
        raise ValueError('point coordinates must be finite numbers')
    rng = random.Random(seed)
    routes = []
    for index in range(count):
        selected = []
        for region_index, region in enumerate(regions, 1):
            point = points[rng.choice(region)]
            selected.append({'point_number': point['number'], 'region': f'region_{region_index}',
                             'x': point['x'], 'y': point['y']})
        routes.append({'id': f'route_{index + 1:04d}', 'points': selected})
    return routes


def generate_seven(args):
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    manifest = output / 'routes.json'
    if manifest.exists():
        raise FileExistsError(f'{manifest} already exists')
    source = Path(args.catalog).resolve()
    catalog = json.loads(source.read_text(encoding='utf-8'))
    routes = sample_seven_regions(catalog, args.runs, args.seed)
    data = {'seed': args.seed, 'points_per_route': 7,
            'source_files': [{'path': str(source), 'sha256': digest(source)}],
            'regions': catalog['regions'],
            'sampling': 'one uniformly random point from each region in region order; first point is spawn',
            'limitations': 'Original screenshot-derived coordinates, including points 13 and 17. '
                           'Candidates are not newly screened for inflation, 3D spawn, collision, or route feasibility.',
            'routes': routes}
    atomic_json(manifest, data)
    print(f'{len(routes)} routes written to {manifest}')


def generate(args):
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    manifest = output / 'routes.json'
    if manifest.exists():
        raise FileExistsError(f'{manifest} already exists')
    center, spawn = args.center, args.spawn
    routes = sample_routes(center, spawn, args.runs, args.points, args.seed)
    data = {'seed': args.seed, 'points_per_route': args.points, 'source_files': [
        {'path': str(Path(p).resolve()), 'sha256': digest(p)} for p in (center, spawn)],
        'sampling': 'distinct points, both regions represented, random order, same static-map component',
        'limitations': 'Candidates were screened on a static 2D map; they do not guarantee safe 3D spawn, motion or contact.',
        'routes': routes}
    atomic_json(manifest, data)
    print(f'{len(routes)} routes written to {manifest}')


def batch(args):
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,40}', args.batch_id):
        raise ValueError('invalid batch id')
    manifest_path = Path(args.manifest).resolve()
    runner = Path(args.runner).resolve()
    manifest = json.loads(manifest_path.read_text())
    target = ARTIFACTS / 'waypoint_batches' / args.batch_id
    target.mkdir(parents=True, exist_ok=True)
    state_file = target / 'batch.json'
    signature = {'manifest_sha256': digest(manifest_path), 'runner_path': str(runner), 'runner_sha256': digest(runner),
                 'driver_sha256': digest(__file__), 'prior': str(Path(args.prior).resolve()),
                 'prior_sha256': {name: digest(Path(args.prior) / name) for name in ('map.pcd', 'keyframes.txt', 'sc_descriptors.bin')},
                 'waypoint_timeout_s': args.timeout, 'sim_limit_s': args.sim_seconds,
                 'static_contact_audit': args.static_contact_audit,
                 'audit_sha256': digest(Path(__file__).with_name('static_contact_audit.py')) if args.static_contact_audit else None,
                 'gazebo_contact_audit': args.gazebo_contact_audit,
                 'gazebo_audit_sha256': digest(Path(__file__).with_name('audit_gazebo_contacts.py')) if args.gazebo_contact_audit else None}
    if state_file.exists():
        state = json.loads(state_file.read_text())
        if state['signature'] != signature:
            raise ValueError('batch inputs changed; use a new batch id')
    else:
        state = {'signature': signature, 'manifest': str(manifest_path), 'results': {}}
        atomic_json(state_file, state)
    for route in manifest['routes']:
        route_id = route['id']
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,50}', route_id):
            raise ValueError('invalid route id')
        if route_id in state['results']:
            continue
        output = ARTIFACTS / 'runs' / args.batch_id / route_id
        if output.exists():
            raise RuntimeError(f'incomplete run exists at {output}; inspect before resuming')
        cmd = ['/usr/bin/python3', str(runner), route_id, '--run-id', args.batch_id,
               '--sim-seconds', str(args.sim_seconds), '--delay-manager', '--lean-record',
               '--prior', signature['prior'], '--waypoints', str(manifest_path),
               '--waypoint-timeout', str(args.timeout)]
        print(f'{route_id}: running', flush=True)
        with (target / f'{route_id}.log').open('w') as log:
            proc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT)
        result_file = output / 'waypoints/result.json'
        if result_file.exists():
            result = json.loads(result_file.read_text())
            verdict = result['status'] if result['status'] in ('passed', 'failed', 'invalid') else 'invalid'
        else:
            verdict = 'invalid'
        audit_result = None
        if args.static_contact_audit and result_file.exists() and (output / 'waypoints/ground_truth.csv').exists():
            audit_path = output / 'waypoints/static_contact_audit.json'
            model = ARTIFACTS / 'ideal_drive_upright/model.sdf'
            audit_proc = subprocess.run(['/usr/bin/python3', str(Path(__file__).with_name('static_contact_audit.py')),
                                         str(output / 'waypoints/ground_truth.csv'), str(model), str(audit_path)],
                                        capture_output=True, text=True)
            audit_result = {'path': str(audit_path) if audit_path.exists() else None,
                            'status': json.loads(audit_path.read_text())['status'] if audit_path.exists() else 'not_evaluated',
                            'exit_code': audit_proc.returncode, 'stderr': audit_proc.stderr[-2000:]}
        gazebo_audit = None
        if args.gazebo_contact_audit:
            audit_path = output / 'waypoints/gazebo_contact_audit.json'
            audit_proc = subprocess.run(['/usr/bin/python3', str(Path(__file__).with_name('audit_gazebo_contacts.py')),
                                         str(output / 'bag'), '--output', str(audit_path)],
                                        capture_output=True, text=True)
            data = json.loads(audit_path.read_text()) if audit_path.exists() else None
            counts = data['contact_counts'] if data else {}
            gazebo_audit = {'path': str(audit_path) if data else None,
                            'status': ('contact_observed' if counts.get('lidar_contact') or
                                       counts.get('wheel_non_support_candidate') else 'undetermined'),
                            'exit_code': audit_proc.returncode, 'stderr': audit_proc.stderr[-2000:]}
        state['results'][route_id] = {'static_contact_audit': audit_result, 'gazebo_contact_audit': gazebo_audit, 'status': verdict, 'runner_exit': proc.returncode,
                                      'output': str(output), 'result': str(result_file) if result_file.exists() else None}
        state['summary'] = {'planned': len(manifest['routes']), 'completed': len(state['results']),
                            **{status: sum(r['status'] == status for r in state['results'].values())
                               for status in ('passed', 'failed', 'invalid')}}
        atomic_json(state_file, state)
        print(f'{route_id}: {verdict}', flush=True)
        # Environment failures are not navigation failures and must not be silently retried.
        if verdict == 'invalid':
            print('batch paused: inspect invalid run', flush=True)
            return 2
    print(f'batch complete: {state_file}', flush=True)
    return 0 if all(r['status'] == 'passed' for r in state['results'].values()) else 1


def execute(args):
    # ROS is only required for execution; generation also runs on ordinary Python.
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from action_msgs.msg import GoalStatus
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    data = json.loads(Path(args.manifest).read_text())
    route = next((r for r in data['routes'] if r['id'] == args.route), None)
    if route is None:
        raise ValueError('unknown route id')
    points = route['points']
    if not 2 <= len(points) <= 7:
        raise ValueError('route must contain 2–7 points')
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    result_path = out / 'result.json'
    if result_path.exists():
        raise FileExistsError(f'{result_path} already exists')
    result = {'route': route, 'manifest_sha256': digest(args.manifest), 'tolerance_m': args.tolerance,
              'per_stage_timeout_wall_s': args.timeout, 'stages': [], 'status': 'starting',
              'limitations': ['Ground truth is evaluation-only.', 'No continuous collision check.']}
    obstacle = route.get('gazebo_obstacle')
    if obstacle:
        obstacle_request(obstacle, 'spawn')
        if 'move_to' in obstacle:
            obstacle_request(obstacle, 'move')
            delay = obstacle.get('move_delay_sim_s', 1.0)
            if not isinstance(delay, (int, float)) or not math.isfinite(delay) or delay < 0:
                raise ValueError('invalid obstacle move delay')
        result['obstacle_events'] = []
        result['limitations'].append('Box movement is an instantaneous set_pose; service acceptance does not prove sensing or actual pose.')
    atomic_json(result_path, result)

    class Driver(Node):
        def __init__(self):
            super().__init__('waypoint_benchmark')
            self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.gt = None
            self.clock_stamp = None
            self.trusted = False
            self.max_roll = 0.0
            self.max_pitch = 0.0
            self.flipped = False
            self.gt_file = (out / 'ground_truth.csv').open('w', newline='')
            self.gt_writer = csv.writer(self.gt_file)
            self.gt_writer.writerow(('sim_time_s', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw'))
            self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_gt, 20)
            self.create_subscription(Clock, '/clock', self.on_clock, 10)
            self.create_subscription(String, '/backend_node/localization_state', self.on_state, 10)

        def on_gt(self, msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self.gt = (p.x, p.y, p.z, time.monotonic())
            self.gt_writer.writerow((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                                     p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            tilt = tilt_degrees(q.x, q.y, q.z, q.w)
            if tilt is not None:
                self.max_roll = max(self.max_roll, tilt[0])
                self.max_pitch = max(self.max_pitch, tilt[1])
                self.flipped = self.flipped or max(tilt) >= 45.0

        def on_clock(self, msg):
            self.clock_stamp = msg.clock

        def on_state(self, msg):
            fields = dict(s.split('=', 1) for s in msg.data.split(';') if '=' in s)
            self.trusted = fields.get('pose_trusted') == 'true'

    def wait_future(node, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        return future.done()

    def fresh_gt(node):
        gt = node.gt
        return gt is not None and time.monotonic() - gt[3] < 2.0 and all(math.isfinite(v) for v in gt[:3]) and abs(gt[2]) <= 5.0

    rclpy.init()
    node = Driver()
    try:
        deadline = time.monotonic() + args.startup_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.trusted and node.clock_stamp is not None and fresh_gt(node) and node.client.server_is_ready():
                break
        else:
            result.update(status='invalid', reason='startup_not_ready')
            return 2
        start = points[0]
        start_error = math.hypot(node.gt[0] - start['x'], node.gt[1] - start['y'])
        result['spawn_error_m'] = start_error
        if start_error > args.spawn_tolerance:
            result.update(status='invalid', reason='spawn_mismatch')
            return 2
        result['status'] = 'running'
        atomic_json(result_path, result)
        if obstacle:
            spawned = call_obstacle(obstacle, 'spawn')
            spawned.update(sim_time_s=node.clock_stamp.sec + node.clock_stamp.nanosec * 1e-9,
                           requested_xyz=obstacle['xyz'])
            result['obstacle_events'].append(spawned)
            atomic_json(result_path, result)
            if not spawned['accepted']:
                result.update(status='invalid', reason='obstacle_spawn_failed')
                return 2
        move_state = {'due': None, 'done': False, 'error': None}

        def move_obstacle_if_due():
            if move_state['due'] is None or move_state['done'] or node.clock_stamp is None:
                return
            now = node.clock_stamp.sec + node.clock_stamp.nanosec * 1e-9
            if now < move_state['due']:
                return
            move_state['done'] = True
            try:
                event = call_obstacle(obstacle, 'move')
                event.update(sim_time_s=now, scheduled_sim_time_s=move_state['due'], requested_xyz=obstacle['move_to'])
                result['obstacle_events'].append(event)
                if not event['accepted']:
                    move_state['error'] = 'obstacle_move_failed'
            except Exception as exc:
                move_state['error'] = f'obstacle_move_failed: {type(exc).__name__}: {exc}'
                result['obstacle_events'].append({'operation': 'move', 'sim_time_s': now, 'error': str(exc)})
            atomic_json(result_path, result)

        if obstacle and 'move_to' in obstacle:
            node.create_timer(0.1, move_obstacle_if_due)
        for index, point in enumerate(points[1:], 1):
            stage = {'index': index, 'target': point, 'status': 'sending'}
            result['stages'].append(stage)
            atomic_json(result_path, result)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.clock_stamp
            goal.pose.pose.position.x = point['x']
            goal.pose.pose.position.y = point['y']
            goal.pose.pose.orientation.w = 1.0
            sent = time.monotonic()
            handle = None
            while rclpy.ok() and time.monotonic() - sent < min(args.timeout, args.startup_timeout):
                if not node.trusted or not node.client.server_is_ready():
                    rclpy.spin_once(node, timeout_sec=0.1)
                    continue
                goal.pose.header.stamp = node.clock_stamp
                response = node.client.send_goal_async(goal)
                if not wait_future(node, response, min(5.0, max(0.0, args.timeout - (time.monotonic() - sent)))):
                    stage.update(status='invalid', reason='goal_response_timeout')
                    break
                handle = response.result()
                if handle is not None and handle.accepted:
                    break
                retry_at = time.monotonic() + 1.0
                while rclpy.ok() and time.monotonic() < retry_at:
                    rclpy.spin_once(node, timeout_sec=0.1)
            if stage.get('reason') == 'goal_response_timeout':
                break
            if handle is None or not handle.accepted:
                stage.update(status='failed', reason='goal_rejected')
                break
            stage['status'] = 'running'
            atomic_json(result_path, result)
            if index == 1 and obstacle and 'move_to' in obstacle:
                now = node.clock_stamp.sec + node.clock_stamp.nanosec * 1e-9
                move_state['due'] = now + obstacle.get('move_delay_sim_s', 1.0)
            future = handle.get_result_async()
            if not wait_future(node, future, max(0.0, args.timeout - (time.monotonic() - sent))):
                cancel = handle.cancel_goal_async()
                wait_future(node, cancel, 5.0)
                if obstacle and 'move_to' in obstacle and (move_state['error'] or not move_state['done']):
                    stage.update(status='invalid', reason=move_state['error'] or 'obstacle_move_not_triggered')
                else:
                    stage.update(status='failed', reason='action_timeout')
                break
            action_status = future.result().status
            # Keep sampling after action completion so final distance is physical, not estimated.
            settle_end = time.monotonic() + args.settle
            while rclpy.ok() and time.monotonic() < settle_end:
                rclpy.spin_once(node, timeout_sec=0.1)
            stage['action_status'] = int(action_status)
            stage['elapsed_wall_s'] = time.monotonic() - sent
            if obstacle and 'move_to' in obstacle and (move_state['error'] or not move_state['done']):
                stage.update(status='invalid', reason=move_state['error'] or 'obstacle_move_not_triggered')
                break
            if not fresh_gt(node):
                stage.update(status='invalid', reason='ground_truth_unavailable')
                break
            stage['actual_xy'] = list(node.gt[:2])
            stage['actual_distance_m'] = math.hypot(node.gt[0] - point['x'], node.gt[1] - point['y'])
            if node.flipped:
                stage.update(status='failed', reason='vehicle_tilt_45deg')
                break
            if action_status != GoalStatus.STATUS_SUCCEEDED:
                stage.update(status='failed', reason='action_not_succeeded')
                break
            if stage['actual_distance_m'] > args.tolerance:
                stage.update(status='failed', reason='outside_tolerance')
                break
            stage['status'] = 'passed'
            atomic_json(result_path, result)
        result['status'] = ('invalid' if any(s['status'] == 'invalid' for s in result['stages']) else
                            'passed' if len(result['stages']) == len(points) - 1 and all(s['status'] == 'passed' for s in result['stages']) else 'failed')
        return 0 if result['status'] == 'passed' else 1
    except BaseException as exc:
        result.update(status='invalid', reason=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        result['max_abs_roll_deg'] = node.max_roll
        result['max_abs_pitch_deg'] = node.max_pitch
        atomic_json(result_path, result)
        node.gt_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='command', required=True)
    g = sub.add_parser('generate', help='sample reproducible ordered routes')
    g.add_argument('--center', type=Path, default=CANDIDATES / 'center.csv')
    g.add_argument('--spawn', type=Path, default=CANDIDATES / 'spawn_right.csv')
    g.add_argument('--runs', type=int, default=10)
    g.add_argument('--points', type=int, default=6)
    g.add_argument('--seed', type=int, required=True)
    g.add_argument('--output', required=True)
    g.set_defaults(func=generate)
    sg = sub.add_parser('generate-seven', help='sample one fixed point from each of seven ordered regions')
    sg.add_argument('--catalog', type=Path, default=SEVEN_REGION_POINTS)
    sg.add_argument('--runs', type=int, default=10)
    sg.add_argument('--seed', type=int, required=True)
    sg.add_argument('--output', required=True)
    sg.set_defaults(func=generate_seven)
    e = sub.add_parser('execute', help='execute a route on an already started simulation')
    e.add_argument('--manifest', required=True)
    e.add_argument('--route', required=True)
    e.add_argument('--out', required=True)
    e.add_argument('--tolerance', type=float, default=0.06)
    e.add_argument('--spawn-tolerance', type=float, default=0.35)
    e.add_argument('--timeout', type=float, default=120.0)
    e.add_argument('--startup-timeout', type=float, default=90.0)
    e.add_argument('--settle', type=float, default=1.0)
    e.set_defaults(func=execute)
    b = sub.add_parser('batch', help='launch and evaluate routes sequentially in simulation')
    b.add_argument('--manifest', required=True)
    b.add_argument('--batch-id', required=True)
    b.add_argument('--prior', type=Path, default=ARTIFACTS / 'fullfield_prior/bundle')
    b.add_argument('--timeout', type=float, default=120.0)
    b.add_argument('--sim-seconds', type=int, default=660)
    b.add_argument('--runner', type=Path, default=SIM_RUNNER, help='compatible simulation runner')
    b.add_argument('--static-contact-audit', action='store_true', help='screen sampled ground-truth poses against static mesh')
    b.add_argument('--gazebo-contact-audit', action='store_true', help='summarize contact messages from an instrumented runner')
    b.set_defaults(func=batch)
    return p


def main():
    args = parser().parse_args()
    if args.command == 'execute' and (args.tolerance <= 0 or args.spawn_tolerance <= 0 or args.timeout <= 0 or args.startup_timeout <= 0 or args.settle < 0):
        raise ValueError('invalid timeout or tolerance')
    if args.command == 'batch' and (args.timeout <= 0 or args.sim_seconds <= 0):
        raise ValueError('invalid timeout')
    return args.func(args) or 0


if __name__ == '__main__':
    raise SystemExit(main())
