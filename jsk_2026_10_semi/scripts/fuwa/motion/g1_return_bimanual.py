#!/usr/bin/env python3
"""Plan a return to a saved pose; hardware execution requires explicit confirmation."""
import argparse
import json
from pathlib import Path
import sys
import yaml
from joint_pose import validate_pose
from g1_measured_spread import make_config
from g1_spread_cloth import ARMS, WAIST, PELVIS, run_ros, urdf_limits


def validate_return_pose(cfg,pose):
    pose=validate_pose(pose)
    if pose['group']!='both_arms_with_waist':raise ValueError('Saved pose must be both_arms_with_waist')
    limits=urdf_limits(cfg['planning']['joint_limits_urdf'],ARMS+WAIST+(PELVIS,))
    for name,value in pose['positions'].items():
        if not limits[name][0]<=value<=limits[name][1]:raise ValueError('Saved joint outside URDF limit: '+name)
        if name in WAIST and not cfg['planning']['waist_limits'][name][0]<=value<=cfg['planning']['waist_limits'][name][1]:raise ValueError('Saved waist outside configured bounds: '+name)
    return pose


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--input',required=True);p.add_argument('--config',default='config/spread_measured.yaml');p.add_argument('--dry-run',action='store_true');p.add_argument('--local-simulation',action='store_true');p.add_argument('--execute',choices=['hardware','simulation']);p.add_argument('--controllers',nargs='+');args=p.parse_args()
    if args.execute and args.dry_run:p.error('--execute cannot be combined with --dry-run')
    if args.execute and not args.controllers:p.error('--execute requires --controllers configured in MoveIt')
    spec=yaml.safe_load(Path(args.config).read_text());plan=yaml.safe_load(Path(spec['source']['waypoint_file']).read_text());cfg,targets,_=make_config(spec,plan)
    pose=validate_return_pose(cfg,json.loads(Path(args.input).read_text()))
    print(((args.execute.upper() + ' execution enabled.') if args.execute else 'PLAN ONLY.')+' Both arms + waist; fixed pelvis height; no hand commands.',flush=True)
    if args.dry_run:print('Pose, limits and configuration valid; ROS/MoveIt not contacted.',flush=True);return
    if args.local_simulation or args.execute=='simulation':
        from g1_spread_cloth import FIXED_GROUP
        cfg['planning']['group']=FIXED_GROUP
    run_ros(cfg,targets,return_pose=pose['positions'],execute=args.execute,controllers=args.controllers)

if __name__=='__main__':
    try:main()
    except (OSError,ValueError,RuntimeError,KeyError,yaml.YAMLError) as exc:print('ERROR:',exc,file=sys.stderr);sys.exit(1)
