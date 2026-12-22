#!/usr/bin/env python3
"""One picture for rqt_image_view: what the robot is doing and whether recognition works.

READ ONLY; for the robot and the simulation alike. Subscribes to the images and results of
launch/perception.launch.py and to the sequence status, and publishes /fuwa/monitor:
  mask (SAM2) | corners | depth, then a line each for STEP, CLOTH and TABLE.
Green: fresh and plausible. Red: missing, older than 2 s, or implausible.

  python3 tools/perception_monitor.py      and      ros2 run rqt_image_view rqt_image_view /fuwa/monitor
"""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'motion'), str(ROOT / 'perception')]
STALE_S = 2.
PANEL = (440, 330)
GREEN, RED, GREY = (90, 220, 90), (80, 80, 255), (170, 170, 170)


def cloth_line(corners, age, limits):
    """(text, good) for the four 3-D cloth corners."""
    from cloth_pick_targets import check_pair, near_pair
    if corners is None:
        return 'CLOTH  no 3-D corners yet', False
    if age > STALE_S:
        return f'CLOTH  not seen for {age:.0f} s', False
    try:
        pair = near_pair(corners)
        mid = (pair['left'] + pair['right']) / 2
        text = f'CLOTH  {mid[0]:.2f} m ahead, {mid[1]:+.2f} m to the left, height {mid[2]:+.2f} m'
        return text + f', edge {check_pair(pair, limits):.2f} m', True
    except ValueError as exc:
        return f'CLOTH  implausible: {exc}', False


def table_line(summary):
    if summary is None:
        return 'TABLE  no depth image', False
    if summary['near_m'] is None:
        return 'TABLE  not measured: ' + (', '.join(summary['reasons']) or 'too few frames'), False
    text = f'TABLE  {summary["near_m"]:.3f} m ({summary["source"]}), {summary["yaw_deg"]:+.1f} deg'
    if summary.get('centre_y_m') is not None:
        text += f', middle {abs(summary["centre_y_m"]) * 100:.0f} cm {"left" if summary["centre_y_m"] >= 0 else "right"}'
    return (text + '  ' + '; '.join(summary['warnings']), not summary['warnings'])


def panel(image, title, age):
    good = image is not None and age <= STALE_S
    out = np.zeros((PANEL[1], PANEL[0], 3), np.uint8) if image is None else cv2.resize(image, PANEL)
    label = title if good else f'{title}: ' + ('NO IMAGE' if image is None else f'{age:.0f} s OLD')
    cv2.rectangle(out, (0, 0), (PANEL[0], 20), (0, 0, 0), -1)
    cv2.putText(out, label, (6, 15), cv2.FONT_HERSHEY_SIMPLEX, .45, GREEN if good else RED, 1, cv2.LINE_AA)
    return out


def compose(panels, lines):
    """panels: (image or None, title, age); lines: (text, colour)."""
    top = np.hstack([panel(*p) for p in panels])
    text = np.zeros((28 * len(lines) + 12, top.shape[1], 3), np.uint8)
    for i, (line, colour) in enumerate(lines):
        line = line.encode('ascii', 'replace').decode()
        cv2.putText(text, line[:125], (10, 26 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, .6, colour, 1, cv2.LINE_AA)
    return np.vstack([top, text])


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=str(ROOT / 'config/spread_measured.yaml'))
    p.add_argument('--mask-topic', default='/grounded_sam2/debug_image')
    p.add_argument('--corners-topic', default='/cloth/corners_debug')
    args = p.parse_args()
    import rclpy
    import yaml
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PolygonStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from cloth_pick_targets import limits_from_config
    from table_edge_reader import DepthSource, estimate_frames, summarize
    cfg = yaml.safe_load(open(args.config))
    limits = limits_from_config(cfg)
    table = {k: cfg['measured'][k] for k in ('table_depth_m', 'table_height_m', 'pelvis_height_m', 'table_front_width_m',
                                         'table_rear_width_m')}
    rclpy.init()
    node, bridge, seen = rclpy.create_node('perception_monitor'), CvBridge(), {}

    def keep(name, convert):
        def callback(msg):
            seen[name] = time.monotonic(), convert(msg)
        return callback
    to_bgr = lambda msg: bridge.imgmsg_to_cv2(msg, 'bgr8')
    node.create_subscription(Image, args.mask_topic, keep('mask', to_bgr), qos_profile_sensor_data)
    node.create_subscription(Image, args.corners_topic, keep('corners', to_bgr), qos_profile_sensor_data)
    node.create_subscription(PolygonStamped, '/cloth/corners_3d', keep('cloth', lambda m: (
        [(q.x, q.y, q.z) for q in m.polygon.points] if m.header.frame_id == 'pelvis' else None)), 10)
    node.create_subscription(String, '/fuwa/intent/status', keep('step', lambda m: json.loads(m.data)),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    depth = DepthSource(node, maxlen=4)
    publisher = node.create_publisher(Image, '/fuwa/monitor', 2)

    def get(name):
        at, value = seen.get(name, (None, None))
        return value, time.monotonic() - at if at else float('inf')

    def tick():
        summary, picture, age = None, None, float('inf')
        messages = [(at, m) for at, m in depth.messages if time.monotonic() - at < STALE_S]
        if messages and depth.info is not None:
            frames, _ = depth.frames([m for _, m in messages], 4, .001)
            if frames:
                summary, age = summarize(estimate_frames(frames, table), table), time.monotonic() - messages[-1][0]
                metres = np.nan_to_num(frames[-1][0])
                picture = cv2.applyColorMap((np.clip(metres / 2., 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
                picture[metres <= 0] = 0
        step, _ = get('step')
        status = 'STEP   sequence not running' if step is None else \
            f'STEP   {step["stage"]}  {step["state"]}  {step["detail"]}'
        waiting = step is not None and step['state'] == 'WAITING'
        lines = [(status, (60, 220, 255) if waiting else GREY)]
        for text, good in (cloth_line(*get('cloth'), limits), table_line(summary)):
            lines.append((text, GREEN if good else RED))
        mask, corners = get('mask'), get('corners')
        image = compose([(mask[0], 'MASK', mask[1]), (corners[0], 'CORNERS', corners[1]), (picture, 'DEPTH', age)], lines)
        msg = bridge.cv2_to_imgmsg(image, 'bgr8')
        msg.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(msg)
    node.create_timer(.5, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # publishing during shutdown is no error
            raise


if __name__ == '__main__':
    main()
