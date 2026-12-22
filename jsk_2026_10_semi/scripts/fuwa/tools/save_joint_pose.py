#!/usr/bin/env python3
"""Save one fresh joint-state observation; never sends motion commands."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'motion'))
from joint_pose import POSE_GROUPS, validate_pose
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--group', choices=POSE_GROUPS, default='right_arm')
    parser.add_argument('--joint-states-topic', default='/joint_states')
    parser.add_argument('--timeout', type=float, default=10.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')
    from robot_clock import observe, robot_now_ns
    rclpy.init()
    node = Node('save_joint_pose')
    result = []
    diagnostic = {'received': 0, 'time': 0, 'missing': 0, 'malformed': 0, 'age': None, 'missing_names': []}
    def receive(msg):
        diagnostic['received'] += 1
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            diagnostic['malformed'] += 1
            return
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        observe(node, stamp)
        age = (robot_now_ns(node) - stamp) / 1e9
        diagnostic['age'] = age
        if stamp <= 0 or not -0.1 <= age <= 1.0:
            diagnostic['time'] += 1
            return
        joints = dict(zip(msg.name, msg.position))
        missing = sorted(set(POSE_GROUPS[args.group]) - joints.keys())
        if missing:
            diagnostic['missing'] += 1
            diagnostic['missing_names'] = missing
            return
        data = {'version': 1, 'group': args.group,
                'stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec},
                'positions': {name: joints[name] for name in POSE_GROUPS[args.group]}}
        try:
            result.append(validate_pose(data))
        except ValueError:
            diagnostic['malformed'] += 1
    node.create_subscription(JointState, args.joint_states_topic, receive, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + args.timeout
        while not result and rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not result:
            age = diagnostic['age']
            age_text = 'unavailable' if age is None else f'{age:+.3f}s (negative means message is ahead)'
            raise RuntimeError(
                f"Timed out: received={diagnostic['received']}, time rejected={diagnostic['time']}, "
                f"missing joints={diagnostic['missing']} {diagnostic['missing_names']}, "
                f"malformed={diagnostic['malformed']}; latest ROS clock minus stamp={age_text}")
        with open(args.output, 'x', encoding='utf-8') as out:
            json.dump(result[0], out, indent=2, allow_nan=False)
            out.write('\n')
        print(f'Saved {args.group} to {args.output}; inspect it before use.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
