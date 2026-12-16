#!/usr/bin/env python3
"""Perceived cloth corners on a table -> left/right grasp points. READ ONLY.

Collects /cloth/corners_3d (pelvis, four points), takes the two corners nearest
the robot (smallest pelvis X; left = larger Y), checks spacing, level and
frame-to-frame stability, and saves the median grasp points as JSON. Never
commands the robot. The JSON (or collect_pick_targets() from a running node)
is meant to replace the fixed PREPARE grasp of g1_spread_sequence.py once the
pick stages (pregrasp -> descend -> close hands -> LIFT) are added there.

Corner labels from the image (TL/BL/BR/TR) are not trusted for left/right: the
choice uses pelvis geometry only.
"""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
import yaml


def near_pair(points):
    """points: (4, 3) pelvis xyz -> {'left': xyz, 'right': xyz} of the two nearest corners."""
    p = np.asarray(points, dtype=float)
    if p.shape != (4, 3) or not np.all(np.isfinite(p)):
        raise ValueError('Expected four finite xyz corners')
    near = p[np.argsort(p[:, 0])[:2]]
    left, right = (near[0], near[1]) if near[0, 1] > near[1, 1] else (near[1], near[0])
    return {'left': left, 'right': right}


def check_pair(pair, limits):
    """Raise ValueError when a corner pair is implausible for the configured cloth."""
    left, right = pair['left'], pair['right']
    spacing = float(np.linalg.norm((left - right)[:2]))
    lo, hi = limits['spacing_m']
    if not lo <= spacing <= hi:
        raise ValueError(f'Near-corner spacing {spacing:.3f} m outside [{lo:.3f}, {hi:.3f}]')
    dz = abs(float(left[2] - right[2]))
    if dz > limits['max_height_difference_m']:
        raise ValueError(f'Near corners differ in height by {dz:.3f} m')
    for side, xyz in pair.items():
        if not np.all((xyz >= limits['workspace_min']) & (xyz <= limits['workspace_max'])):
            raise ValueError(f'{side} corner {np.round(xyz, 3).tolist()} outside workspace')
    return spacing


def stable_pair(samples, max_spread_m):
    """Median of per-frame pairs; reject if any corner moved more than max_spread_m."""
    if not samples:
        raise ValueError('No corner samples')
    out = {}
    for side in ('left', 'right'):
        xyz = np.array([s[side] for s in samples])
        median = np.median(xyz, axis=0)
        spread = float(np.max(np.linalg.norm(xyz - median, axis=1)))
        if spread > max_spread_m:
            raise ValueError(f'{side} corner unstable: {spread:.3f} m over {len(samples)} frames')
        out[side] = median
    return out


def limits_from_config(cfg, spacing_tolerance_m=0.08, max_height_difference_m=0.03):
    width = float(cfg['measured']['cloth_width_m'])
    return {
        'spacing_m': (width - spacing_tolerance_m, width + spacing_tolerance_m),
        'max_height_difference_m': max_height_difference_m,
        'workspace_min': np.array(cfg['workspace']['min'], dtype=float),
        'workspace_max': np.array(cfg['workspace']['max'], dtype=float),
    }


def collect_pick_targets(node, limits, frames=10, max_spread_m=0.01, timeout_s=15.0,
                         topic='/cloth/corners_3d'):
    """Spin `node` until `frames` valid corner sets arrive; return the stable pair."""
    import rclpy
    from geometry_msgs.msg import PolygonStamped

    samples, rejected = [], []

    def on_corners(msg):
        if msg.header.frame_id != 'pelvis':
            rejected.append(f'frame {msg.header.frame_id!r} is not pelvis')
            return
        try:
            pair = near_pair([(q.x, q.y, q.z) for q in msg.polygon.points])
            check_pair(pair, limits)
            samples.append(pair)
        except ValueError as exc:
            rejected.append(str(exc))

    sub = node.create_subscription(PolygonStamped, topic, on_corners, 10)
    try:
        end = time.monotonic() + timeout_s
        while len(samples) < frames and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(sub)
    if len(samples) < frames:
        last = f'; last rejection: {rejected[-1]}' if rejected else ''
        raise RuntimeError(f'Only {len(samples)}/{frames} valid corner sets on {topic} '
                           f'in {timeout_s:.0f} s ({len(rejected)} rejected){last}')
    return stable_pair(samples, max_spread_m), len(rejected)


def report(pair, cfg, walk):
    """JSON-ready summary, including heights above floor and the fixed PREPARE for comparison."""
    pelvis_h = float(cfg['measured']['pelvis_height_m'])
    spacing = float(np.linalg.norm((pair['left'] - pair['right'])[:2]))
    prepare = next(s['target'] for s in walk['sequence'] if s['name'] == 'PREPARE')
    return {
        'frame': 'pelvis',
        'grasp_points_m': {k: [round(float(v), 4) for v in pair[k]] for k in ('left', 'right')},
        'height_above_floor_m': {k: round(float(pair[k][2]) + pelvis_h, 4) for k in ('left', 'right')},
        'spacing_m': round(spacing, 4),
        'assumed_pelvis_height_m': pelvis_h,
        'fixed_prepare_target': {'pelvis_x_m': prepare[0], 'height_above_floor_m': prepare[1],
                                 'spacing_m': walk['spacing_m']},
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default='config/spread_measured.yaml')
    p.add_argument('--walk', default='config/spread_walk.yaml')
    p.add_argument('--frames', type=int, default=10)
    p.add_argument('--max-spread-m', type=float, default=0.01)
    p.add_argument('--spacing-tolerance-m', type=float, default=0.08,
                   help='Allowed |near-corner spacing - measured.cloth_width_m|')
    p.add_argument('--timeout-s', type=float, default=15.0)
    p.add_argument('--out', type=Path, help='Default results/pick_targets/<time>.json')
    args = p.parse_args()
    if args.frames < 1 or args.max_spread_m <= 0 or args.timeout_s <= 0:
        p.error('frames, max-spread-m and timeout-s must be positive')
    cfg = yaml.safe_load(Path(args.config).read_text())
    walk = yaml.safe_load(Path(args.walk).read_text())
    limits = limits_from_config(cfg, args.spacing_tolerance_m)

    import rclpy
    rclpy.init()
    node = rclpy.create_node('cloth_pick_targets')
    try:
        pair, rejected = collect_pick_targets(node, limits, args.frames, args.max_spread_m, args.timeout_s)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    out = report(pair, cfg, walk)
    out.update({'frames': args.frames, 'rejected_frames': rejected,
                'stamp': time.strftime('%Y-%m-%dT%H:%M:%S%z')})
    path = args.out or Path('results/pick_targets') / (time.strftime('%Y%m%d-%H%M%S') + '.json')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=2))
    print(f'Saved {path}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (ValueError, RuntimeError, OSError, KeyError, yaml.YAMLError) as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(1)
