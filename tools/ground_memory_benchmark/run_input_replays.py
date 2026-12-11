#!/usr/bin/env python3
"""Sequential isolated ROG replays; retains logs and never clears shared DDS state."""
import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path


def stop(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=8)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(p.pid, signal.SIGTERM)
            p.wait(timeout=5)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--input', type=Path, required=True)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--faults', nargs='+', choices=['none', 'ground_point', 'pose_shift'],
                   default=['none', 'ground_point', 'pose_shift'])
    p.add_argument('--domain-base', type=int, default=157)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    root = Path(__file__).resolve().parents[2]
    share = '/home/gwood/bit_ws_mnt/src/simulation/sentry_simulation'
    summary = []
    for domain, fault in enumerate(args.faults, args.domain_base):
        folder = args.output / fault
        folder.mkdir(exist_ok=False)
        env = os.environ.copy()
        env.update({'ROS_DOMAIN_ID': str(domain), 'IGN_PARTITION': f'ground_replay_{domain}',
                    'GZ_PARTITION': f'ground_replay_{domain}', 'SENTRY_SIMULATION_SHARE': share,
                    'GROUND_BENCH_NAV2_PARAMS': str(args.config.resolve())})
        for key in ('IGN_GAZEBO_RESOURCE_PATH', 'GZ_SIM_RESOURCE_PATH', 'SDF_PATH', 'IGN_FILE_PATH'):
            env[key] = share + '/resource/models'
        for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
            env.pop(key, None)
        launch = capture = None
        try:
            with (folder / 'simulation.log').open('w') as simlog, (folder / 'capture.log').open('w') as caplog, (folder / 'replay.log').open('w') as replaylog:
                launch = subprocess.Popen(['ros2', 'launch', str(root/'tools/ground_memory_benchmark/simulation_benchmark.launch.py'),
                    'chassis_type:=omni', 'world:=rmuc_2027', 'headless:=true', 'rviz:=false', 'use_icp:=false',
                    'spawn_x:=17.15', 'spawn_y:=2.1', 'spawn_z:=0.15', 'spawn_yaw:=0.0'],
                    env=env, stdout=simlog, stderr=subprocess.STDOUT, start_new_session=True)
                deadline = time.monotonic() + 55
                while time.monotonic() < deadline:
                    if launch.poll() is not None:
                        raise RuntimeError(f'simulation exited {launch.returncode}')
                    log = (folder/'simulation.log').read_text(errors='replace')
                    if any('[ROGMap Config]' in line and '/fireline/replay_cloud' in line
                           for line in log.splitlines()):
                        break
                    time.sleep(.25)
                else:
                    raise TimeoutError('ROG replay configuration did not initialize')
                capture = subprocess.Popen(['/usr/bin/python3', str(root/'tools/ground_memory_benchmark/capture.py'),
                    '--output', str(folder/'frames'), '--bounds', '-3.5', '.5', '-1', '1', '-.5', '.5', '--duration', '70'],
                    env=env, stdout=caplog, stderr=subprocess.STDOUT, start_new_session=True)
                time.sleep(2)
                result = subprocess.run(['/usr/bin/python3', str(root/'tools/ground_memory_benchmark/replay_faults.py'),
                    '--input', str(args.input), '--output', str(folder/'replay.json'), '--fault', fault],
                    env=env, stdout=replaylog, stderr=subprocess.STDOUT, timeout=95)
                if result.returncode:
                    raise RuntimeError(f'replay returned {result.returncode}')
                time.sleep(2)
                stop(capture)
                capture = None
                meta = json.loads((folder/'frames/metadata.json').read_text())
                if meta['frames'] == 0:
                    raise RuntimeError('no recorded ROG frames')
                summary.append({'fault': fault, 'status': 'captured', 'frames': meta['frames']})
                print(f'{fault}: captured {meta["frames"]} frames', flush=True)
        except Exception as e:
            summary.append({'fault': fault, 'status': 'failed', 'error': str(e)})
            print(f'{fault}: {e}', flush=True)
        finally:
            stop(capture)
            stop(launch)
            (args.output/'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    if any(row['status'] != 'captured' for row in summary):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
