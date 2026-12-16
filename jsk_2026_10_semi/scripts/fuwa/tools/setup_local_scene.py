#!/usr/bin/env python3
"""Register and read back the floor and table. Defaults to isolated simulation."""
import argparse
import os
from pathlib import Path
import sys

import rclpy
from rclpy.node import Node
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'motion'))
from g1_measured_spread import make_config, set_table_pose
from g1_reach_cloth_corner import CornerReach
from g1_spread_scene import sync_scene, validate_mode, walk_objects


class SceneNode(Node):
    wait = CornerReach.wait
    confirm = CornerReach.confirm


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='config/spread_measured.yaml')
    parser.add_argument('--walk')
    parser.add_argument('--mode', choices=['simulation','hardware'], default='simulation')
    parser.add_argument('--near-m', type=float)
    parser.add_argument('--y-m', type=float)
    parser.add_argument('--yaw-rad', type=float, default=0.)
    args = parser.parse_args()
    validate_mode(args.mode, os.environ)
    if args.mode == 'hardware' and (not args.walk or args.near_m is None):
        parser.error('Hardware requires --walk and --near-m')
    spec = yaml.safe_load(Path(args.config).read_text())
    cfg, _, _ = make_config(spec, yaml.safe_load(Path(spec['source']['waypoint_file']).read_text()))
    opt = yaml.safe_load(Path(args.walk).read_text()) if args.walk else None
    near = args.near_m if args.near_m is not None else (
        opt['initial_near_m'] if opt else cfg['measured_table']['near_edge_distance_m'])
    set_table_pose(cfg, near, args.y_m, args.yaw_rad)
    rclpy.init()
    node = SceneNode('g1_spread_scene')
    try:
        sync_scene(node, cfg, opt, args.mode, node.confirm)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
