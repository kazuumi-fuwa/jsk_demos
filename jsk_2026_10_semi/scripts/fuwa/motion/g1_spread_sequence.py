#!/usr/bin/env python3
"""Full tablecloth spread in one session, PLAN ONLY unless --execute.

PREPARE -> LIFT -> walk -> LOWER -> walk -> SPREAD_1..3 -> SPREAD ->
hands opened (operator) -> RAISE -> walk back -> SAFE POSE (safety.py port:
hands close, straight joint move). --return-from still retraces an aborted run.

Every arm stage is planned with MoveIt, FK/whole-body checked, shown in RViz
and, with --execute, sent via the standard ExecuteTrajectory action only after
the operator types the confirmation phrase. Walks (--walk-mode script, the
default) are open-loop GEAR Sonic /cmd_vel commands sent after a confirmation
(motion/g1_base_walk.py); with --walk-mode operator the operator walks the
robot. Either way the operator then types the measured table distance, and
the Planning Scene is updated and read back before the next stage is planned.

--pick-from live|PICK_JSON replaces the fixed PREPARE with a perceived two-hand
pick (motion/cloth_pick_stages.py): PICK_PREGRASP -> PICK_DESCEND -> GRASP (both
hands close after confirmation) -> PICK_LIFT, then LIFT and the rest as before.
--reach-only stops after PICK_DESCEND (two-hand reach, no grasp).
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

import yaml

from g1_measured_spread import load_walk
from g1_spread_cloth import run_ros


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--mode', choices=['simulation', 'hardware'], required=True,
                   help='simulation: local mock MoveIt (domain 165); hardware: laboratory MoveIt (domain 164)')
    p.add_argument('--execute', action='store_true', help='Execute after each confirmation (default: plan only)')
    p.add_argument('--near-m', type=float, help='Measured pelvis X of the table near-edge midpoint (hardware: required)')
    p.add_argument('--y-m', type=float, help='Pelvis Y of the near-edge midpoint (default from config)')
    p.add_argument('--yaw-rad', type=float, default=0., help='Table rotation about pelvis Z')
    p.add_argument('--config', default='config/spread_measured.yaml')
    p.add_argument('--walk', default='config/spread_walk.yaml')
    p.add_argument('--log-dir', type=Path, help='Default results/sequence_runs/<time>-<mode>')
    p.add_argument('--nominal-walk', action='store_true',
                   help='Simulation only: accept the nominal distance after each walk without asking')
    p.add_argument('--walk-mode', choices=['script', 'operator'], default='script',
                   help='script: send /cmd_vel from here after a confirmation (open loop, config base_walk); '
                        'operator: walk with teleop in another terminal')
    p.add_argument('--pick-from', metavar='live|PICK_JSON',
                   help='Grasp the perceived near cloth corners instead of the fixed PREPARE: '
                        '"live" reads /cloth/corners_3d, otherwise a JSON from motion/cloth_pick_targets.py')
    p.add_argument('--reach-only', action='store_true',
                   help='With --pick-from: stop after both hands reach the cloth (no grasp, lift or walk)')
    p.add_argument('--return-from', type=Path, metavar='LOG_DIR',
                   help='Only retrace the stage endpoints recorded in LOG_DIR/history.json back to its start pose')
    args = p.parse_args()

    from g1_spread_scene import validate_mode
    validate_mode(args.mode, os.environ)
    if args.mode == 'hardware' and args.near_m is None:
        p.error('Hardware requires --near-m (measured)')
    if args.nominal_walk and args.mode == 'hardware':
        p.error('--nominal-walk is simulation only')
    if args.reach_only and not args.pick_from:
        p.error('--reach-only requires --pick-from')
    if args.pick_from and args.return_from:
        p.error('--pick-from cannot be combined with --return-from')
    if args.pick_from not in (None, 'live') and not Path(args.pick_from).is_file():
        p.error(f'{args.pick_from} not found')
    history = None
    if args.return_from:
        history = args.return_from / 'history.json'
        if not history.is_file():
            p.error(f'{history} not found')
    opt_near = yaml.safe_load(Path(args.walk).read_text())['initial_near_m']
    if args.return_from and args.near_m is None:
        p.error('--return-from requires the current --near-m')
    near = args.near_m if args.near_m is not None else opt_near
    execute = args.mode if args.execute else None
    cfg, opt, controllers = load_walk(args.config, args.walk, near, args.y_m, args.yaw_rad, args.mode,
                                      execute, fixed_pelvis=args.mode == 'simulation')
    pick = None
    if args.pick_from:
        from cloth_pick_stages import load_pick_config
        pick = {'config': load_pick_config(opt), 'source': args.pick_from, 'reach_only': args.reach_only}
        if pick['config']['surface_object_id']:
            cfg['required_objects'].append(pick['config']['surface_object_id'])
    log_dir = args.log_dir or Path('results/sequence_runs') / (
        time.strftime('%Y%m%d-%H%M%S') + f'-{args.mode}' + ('-execute' if execute else '-plan'))
    log_dir.mkdir(parents=True, exist_ok=False)
    (log_dir / 'run.json').write_text(json.dumps({
        'argv': sys.argv, 'mode': args.mode, 'execute': bool(execute), 'near_m': near,
        'group': cfg['planning']['group'], 'controllers': controllers,
        'return_from': str(args.return_from) if args.return_from else None,
        'walk_mode': args.walk_mode, 'pick_from': args.pick_from, 'reach_only': args.reach_only}, indent=2))
    if args.pick_from not in (None, 'live'):
        (log_dir / 'pick_targets.json').write_text(Path(args.pick_from).read_text())
    (log_dir / 'walk.yaml').write_text(Path(args.walk).read_text())
    (log_dir / 'measured.yaml').write_text(Path(args.config).read_text())
    cfg['sequence'] = {'log_dir': str(log_dir), 'nominal_walk': args.nominal_walk,
                       'return_from': str(history) if history else None, 'walk': args.walk_mode,
                       'pick': pick}
    what = 'RETURN ONLY' if history else (
        'PICK REACH ONLY' if args.reach_only else 'PICK + SEQUENCE' if pick else 'SEQUENCE')
    print(f"{(execute or 'PLAN ONLY').upper()} / {what} / "
          f"scene {args.mode} / near {near:.3f} m / walk {args.walk_mode} / log {log_dir}", flush=True)
    run_ros(cfg, {}, walk_stage=(opt, 'SEQUENCE'), execute=execute, controllers=controllers)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('Interrupted. Remaining stages stopped.', file=sys.stderr)
        sys.exit(130)
    except (ValueError, RuntimeError, OSError, KeyError, yaml.YAMLError) as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(1)
