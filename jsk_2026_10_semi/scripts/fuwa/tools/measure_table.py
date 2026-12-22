#!/usr/bin/env python3
"""READ-ONLY: measure the distance to the spread table with the head camera.

Collects depth images for a few seconds, estimates the table edges in each
(perception/table_edge.py) and prints the median and spread. Subscribes only;
sends no command of any kind. The robot and the table must stand still.

  python3 tools/measure_table.py                       # print the distance
  python3 tools/measure_table.py --save --tape-m 0.96  # keep the data next to a tape measurement

Compare with a tape measure before using the value: the estimator has only been
checked in simulation. Exits with 1 if no distance could be measured.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'perception'))
from table_edge_reader import (DEPTH_TOPIC, INFO_TOPIC, MIN_VALID, DepthSource, estimate_frames,  # noqa: E402
                               summarize)

MAX_STAMP_AGE_S = 2.0


def report(summary):
    """Lines to print."""
    def edge(name, part, tail=''):
        if part['median_m'] is None:
            return f'{name} not measured (0/{part["frames"]} frames)'
        text = (f'{name} {part["median_m"]:.3f} m (valid {part["valid"]}/{part["frames"]} frames, '
                f'spread {part["spread_m"] * 100:.1f} cm){tail}')
        return text if part['usable'] else text + '  NOT USABLE: too few valid frames'
    far = summary['near_from_far']['median_m']
    lines = [edge('near edge', summary['near']),
             edge('far edge ', summary['far'], '' if far is None else f' -> near {far:.3f} m')]
    if summary['yaw_deg'] is not None:
        lines.append(f'table yaw {summary["yaw_deg"]:+.1f} deg, top {summary["table_top_m"]:+.3f} m from the pelvis')
    if summary.get('centre_y_m') is not None:
        lines.append(f'middle of the near edge {summary["centre_y_m"]:+.3f} m sideways (positive = left)')
    lines += [f'  {n} frames: {why}' for why, n in summary['reasons'].items()]
    lines += [f'WARN  {w}' for w in summary['warnings']]
    if summary['near_m'] is None:
        lines.append('No distance measured; use a tape measure.')
    else:
        lines.append(f'Use: --near-m {summary["near_m"]:.3f}   (from the {summary["source"]})')
    return lines


def make_reader(depth_topic, info_topic):
    from rclpy.node import Node

    class Reader(Node):
        def __init__(self):
            super().__init__('measure_table', enable_rosout=False, start_parameter_services=False)
            self.source = DepthSource(self, depth_topic, info_topic)
    return Reader()


def collect(node, duration, timeout):
    """Spin until `duration` seconds of depth images have arrived."""
    import rclpy
    source = node.source
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not (source.messages and source.info is not None):
        rclpy.spin_once(node, timeout_sec=.1)
    if not source.messages or source.info is None:
        missing = [n for n, ok in (('depth image', source.messages), ('camera_info', source.info)) if not ok]
        raise RuntimeError(f'No {" or ".join(missing)} within {timeout:.0f} s; check the camera and ROS_DOMAIN_ID '
                           f'({os.environ.get("ROS_DOMAIN_ID", "0")})')
    source.messages.clear()                     # TF may have started after the first images
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    messages = [m for _, m in source.messages]
    end = time.monotonic() + .5               # TF for the last images
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    return messages


def save(directory, frame, results, summary, table, args):
    """One depth image in the format of simulation/validate_table_edge.py, and every number."""
    directory.mkdir(parents=True, exist_ok=False)
    depth, K, T = frame
    np.savez_compressed(directory / 'frame.npz', depth_m=np.nan_to_num(depth, posinf=0.).astype(np.float32),
                        K=K, T_pelvis_optical=T, **table)
    (directory / 'result.json').write_text(json.dumps(
        {'tape_m': args.tape_m, 'summary': summary, 'table': table, 'depth_topic': args.depth_topic,
         'depth_scale': args.depth_scale, 'frames': results}, indent=1))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', type=Path, default=ROOT / 'config/spread_measured.yaml')
    p.add_argument('--duration', type=float, default=2., help='seconds of depth images to use')
    p.add_argument('--max-frames', type=int, default=20)
    p.add_argument('--timeout', type=float, default=10., help='seconds to wait for the first image')
    p.add_argument('--depth-topic', default=DEPTH_TOPIC)
    p.add_argument('--info-topic', default=INFO_TOPIC)
    p.add_argument('--depth-scale', type=float, default=.001, help='metres per unit of 16UC1 depth')
    p.add_argument('--save', action='store_true', help='write results/table_edge/<time>/')
    p.add_argument('--tape-m', type=float, help='tape-measured distance, shown and saved for comparison')
    args = p.parse_args()
    if args.duration <= 0 or args.max_frames < MIN_VALID or args.depth_scale <= 0:
        p.error(f'--duration and --depth-scale must be positive, --max-frames at least {MIN_VALID}')
    measured = yaml.safe_load(args.config.read_text())['measured']
    table = {k: float(measured[k]) for k in ('table_depth_m', 'table_height_m', 'pelvis_height_m', 'table_front_width_m',
                                         'table_rear_width_m')}

    import rclpy
    rclpy.init()
    node = make_reader(args.depth_topic, args.info_topic)
    try:
        messages = collect(node, args.duration, args.timeout)
        now = node.get_clock().now().nanoseconds / 1e9
        frames, errors = node.source.frames(messages, args.max_frames, args.depth_scale)
    except RuntimeError as exc:
        print(f'FAIL  {exc}')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    for why, n in errors.most_common(2):
        print(f'WARN  {n} images skipped: {why}')
    if not frames:
        print('FAIL  no usable depth image')
        return 1
    stamp = messages[-1].header.stamp
    age = now - stamp.sec - stamp.nanosec / 1e9
    if abs(age) > MAX_STAMP_AGE_S:
        print(f'WARN  images are stamped {age:+.1f} s from now: a rosbag, or the robot\'s clock is off (then harmless)')
    print(f'{len(messages)} depth images in {args.duration:.1f} s, using {len(frames)}')
    results = estimate_frames(frames, table)
    summary = summarize(results, table)
    print('\n'.join(report(summary)))
    if args.tape_m is not None and summary['near_m'] is not None:
        print(f'camera - tape: {(summary["near_m"] - args.tape_m) * 100:+.1f} cm')
    if args.save:
        directory = ROOT / 'results/table_edge' / time.strftime('%Y%m%d-%H%M%S')
        save(directory, frames[-1], results, summary, table, args)
        print(f'saved {directory}')
    return 0 if summary['near_m'] is not None else 1


if __name__ == '__main__':
    sys.exit(main())
