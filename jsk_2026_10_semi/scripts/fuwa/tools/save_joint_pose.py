#!/usr/bin/env python3
"""Save one fresh joint-state observation; never sends motion commands."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'motion'))
from joint_pose import GROUPS, validate_pose
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--group', choices=GROUPS, default='right_arm')
    parser.add_argument('--joint-states-topic', default='/joint_states')
    parser.add_argument('--timeout', type=float, default=10.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')
    rclpy.init()
    node = Node('save_joint_pose')
    result = []
    def receive(msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            return
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= 0 or not -0.1 <= age <= 1.0:
            return
        joints = dict(zip(msg.name, msg.position))
        if not set(GROUPS[args.group]) <= joints.keys():
            return
        data = {'version': 1, 'group': args.group,
                'stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec},
                'positions': {name: joints[name] for name in GROUPS[args.group]}}
        try:
            result.append(validate_pose(data))
        except ValueError:
            pass
    node.create_subscription(JointState, args.joint_states_topic, receive, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + args.timeout
        while not result and rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not result:
            raise RuntimeError('Timed out waiting for one fresh complete joint state')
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
