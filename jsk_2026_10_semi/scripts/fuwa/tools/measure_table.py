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
from collections import Counter
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'perception'))
from table_edge import estimate_table_edges  # noqa: E402

DEPTH_TOPIC = '/head_camera/d435/depth/image_rect_raw/compressedDepth'
INFO_TOPIC = '/head_camera/d435/depth/camera_info'
PELVIS = 'pelvis'
MIN_VALID = 3
MIN_VALID_RATIO = 0.5
MAX_SPREAD_M = 0.01
MAX_EDGE_DISAGREEMENT_M = 0.015
MAX_HEIGHT_OFFSET_M = 0.05
MAX_STAMP_AGE_S = 2.0


# ------------------------------------------------------------ pure decisions
def summarize_edge(results, key):
    """Median, max - min and count of the frames where `key` was measured."""
    values = [r[key] for r in results if r[key] is not None]
    enough = len(values) >= max(MIN_VALID, MIN_VALID_RATIO * len(results))
    return {'median_m': float(np.median(values)) if values else None,
            'spread_m': float(max(values) - min(values)) if values else None,
            'valid': len(values), 'frames': len(results), 'usable': enough}


def summarize(results, table):
    """Per-frame estimates -> distance to use (near edge first, else far edge), its source and warnings."""
    near, far = summarize_edge(results, 'near_m'), summarize_edge(results, 'far_m')
    from_far = summarize_edge(results, 'near_from_far_m')
    out = {'near': near, 'far': far, 'near_from_far': from_far, 'near_m': None, 'source': None, 'warnings': []}
    for name, part in (('near edge', near), ('far edge', from_far)):
        if part['usable']:
            if out['source'] is None:
                out['near_m'], out['source'] = part['median_m'], name
            if part['spread_m'] > MAX_SPREAD_M:
                out['warnings'].append(f'{name} varies by {part["spread_m"] * 100:.1f} cm between frames; '
                                       'is the robot or the table moving?')
    if near['usable'] and from_far['usable']:
        gap = from_far['median_m'] - near['median_m']
        if abs(gap) > MAX_EDGE_DISAGREEMENT_M:
            out['warnings'].append(f'the two edges disagree by {gap * 100:+.1f} cm; check table_depth_m '
                                   f'({table["table_depth_m"]:.3f}) and that this is the spread table')
    # Yaw and height only from frames that measured an edge.
    seen = [r for r in results if r['near_valid'] or r['far_valid']]
    out['yaw_deg'] = float(np.degrees(np.median([r['yaw_rad'] for r in seen]))) if seen else None
    out['table_top_m'] = float(np.median([r['plane_height_m'] for r in seen])) if seen else None
    if seen:
        offset = out['table_top_m'] - (table['table_height_m'] - table['pelvis_height_m'])
        if abs(offset) > MAX_HEIGHT_OFFSET_M:
            out['warnings'].append(f'table top is {offset * 100:+.1f} cm from the configured height; '
                                   'check table_height_m and pelvis_height_m')
    out['reasons'] = dict(Counter(r['reason'].split(' (')[0] for r in results if r['reason']).most_common(3))
    return out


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
    lines += [f'  {n} frames: {why}' for why, n in summary['reasons'].items()]
    lines += [f'WARN  {w}' for w in summary['warnings']]
    if summary['near_m'] is None:
        lines.append('No distance measured; use a tape measure.')
    else:
        lines.append(f'Use: --near-m {summary["near_m"]:.3f}   (from the {summary["source"]})')
    return lines


def pick_frames(frames, limit):
    """At most `limit` frames, evenly spaced in time."""
    if len(frames) <= limit:
        return list(frames)
    return [frames[i] for i in np.linspace(0, len(frames) - 1, limit).round().astype(int)]


def to_metres(encoding, depth, scale):
    return depth * scale if encoding == '16UC1' else np.asarray(depth, dtype=float)


# ------------------------------------------------------------ ROS (subscriptions only)
def make_reader(depth_topic, info_topic):
    from cv_bridge import CvBridge
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo
    from tf2_ros import Buffer, TransformException, TransformListener
    from camera_images import decode_depth, image_type
    from cloth_corners_3d_node import matrix_of

    class Reader(Node):
        def __init__(self):
            super().__init__('measure_table', enable_rosout=False, start_parameter_services=False)
            self.messages, self.info = [], None
            self.bridge = CvBridge()
            self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_subscription(image_type(depth_topic), depth_topic, self.messages.append,
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, info_topic, lambda m: setattr(self, 'info', m),
                                     qos_profile_sensor_data)

        def frame(self, msg, scale):
            """(depth in metres, K, 4x4 pelvis <- optical at the image time). Raises ValueError."""
            encoding, depth = decode_depth(msg, self.bridge)
            if depth.shape != (self.info.height, self.info.width):
                raise ValueError(f'depth {depth.shape} does not match camera_info '
                                 f'({self.info.height}, {self.info.width})')
            try:
                tf = self.tf_buffer.lookup_transform(PELVIS, msg.header.frame_id, Time.from_msg(msg.header.stamp))
            except TransformException as exc:
                raise ValueError(f'no TF {PELVIS} <- {msg.header.frame_id}: {exc}') from None
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = matrix_of(tf)
            return to_metres(encoding, depth, scale), np.array(self.info.k).reshape(3, 3), T
    return Reader()


def collect(node, duration, timeout):
    """Spin until `duration` seconds of depth images have arrived."""
    import rclpy
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not (node.messages and node.info is not None):
        rclpy.spin_once(node, timeout_sec=.1)
    if not node.messages or node.info is None:
        missing = [n for n, ok in (('depth image', node.messages), ('camera_info', node.info)) if not ok]
        raise RuntimeError(f'No {" or ".join(missing)} within {timeout:.0f} s; check the camera and ROS_DOMAIN_ID '
                           f'({os.environ.get("ROS_DOMAIN_ID", "0")})')
    node.messages.clear()                     # TF may have started after the first images
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    messages = list(node.messages)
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
    table = {k: float(measured[k]) for k in ('table_depth_m', 'table_height_m', 'pelvis_height_m')}

    import rclpy
    rclpy.init()
    node = make_reader(args.depth_topic, args.info_topic)
    try:
        messages = collect(node, args.duration, args.timeout)
        now = node.get_clock().now().nanoseconds / 1e9
        frames, errors = [], Counter()
        for msg in pick_frames(messages, args.max_frames):
            try:
                frames.append(node.frame(msg, args.depth_scale))
            except ValueError as exc:
                errors[str(exc)] += 1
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
        print(f'WARN  images are stamped {age:+.1f} s from now: a rosbag, or clocks out of sync?')
    print(f'{len(messages)} depth images in {args.duration:.1f} s, using {len(frames)}')
    results = [estimate_table_edges(*f, table) for f in frames]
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
