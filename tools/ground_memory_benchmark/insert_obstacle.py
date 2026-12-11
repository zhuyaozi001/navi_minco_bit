#!/usr/bin/env python3
"""Insert a test box at a specified simulation clock time in the isolated world."""
import argparse
import json
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--at', type=float, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    rclpy.init()
    node = Node('ground_benchmark_obstacle')
    state = {'clock': None}
    def on_clock(msg):
        state['clock'] = msg.clock.sec + msg.clock.nanosec * 1e-9
    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
    end = time.monotonic() + 60
    while time.monotonic() < end and (state['clock'] is None or state['clock'] < a.at):
        rclpy.spin_once(node, timeout_sec=.1)
    if state['clock'] is None or state['clock'] < a.at:
        raise RuntimeError('simulation clock did not reach insertion time')
    sdf = ('<sdf version="1.6"><model name="ground_memory_test_box"><static>true</static>'
           '<pose>15.075 2.10 0.06 0 0 0</pose><link name="body">'
           '<collision name="collision"><geometry><box><size>0.2 0.3 0.2</size></box></geometry></collision>'
           '<visual name="visual"><geometry><box><size>0.2 0.3 0.2</size></box></geometry></visual>'
           '</link></model></sdf>')
    result = subprocess.run(['ign', 'service', '-s', '/world/default/create',
        '--reqtype', 'ignition.msgs.EntityFactory', '--reptype', 'ignition.msgs.Boolean',
        '--timeout', '5000', '--req', "sdf: '" + sdf + "'"], capture_output=True, text=True, timeout=8)
    a.output.write_text(json.dumps({'requested_sim_time': a.at, 'clock_before_request': state['clock'],
                                   'returncode': result.returncode, 'stdout': result.stdout,
                                   'stderr': result.stderr, 'xyz': [15.075, 2.10, 0.06],
                                   'size': [0.2, 0.3, 0.2]}, indent=2) + '\n')
    node.destroy_node()
    rclpy.shutdown()
    if result.returncode != 0 or 'true' not in result.stdout.lower():
        raise RuntimeError('Gazebo did not confirm obstacle insertion')


if __name__ == '__main__':
    main()
