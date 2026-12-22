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

Phased testing (see LAB_PROCEDURE.md):
  pick phase    --pick-from live --stop-after PICK_DESCEND|GRASP|PICK_LIFT
                (--reach-only = --stop-after PICK_DESCEND)
                --approach walks by /cmd_vel until the perceived cloth is in
                reach (re-perceiving after every step); a pick-only run needs no
                --near-m (the spread table is then not modelled)
  spread phase  no --pick-from; the cloth is already held, or --handover lets
                the operator give it at PREPARE
  --grasp-mode attached: the operator attaches (tapes) the cloth instead of a
                finger close; release is a typed confirmation too.

On a failure or Ctrl+C during --execute the active goal is cancelled, walking
stops, and a recovery menu (HOLD / RELEASE / RETRACE / SAFE POSE) is offered
(motion/sequence_recovery.py). Nothing moves without a typed confirmation.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import sys
import time

import yaml

from g1_measured_spread import load_walk
from g1_spread_cloth import run_ros


def close_flow(walk_opt, near_m=None, no_walk=False):
    """--close: the sequence for a robot that already stands close to the table (a copy of the config)."""
    c, opt = walk_opt.get('close') or {}, copy.deepcopy(walk_opt)
    near = float(c['near_m'] if near_m is None else near_m)
    behind, tolerance = float(c['arms_behind_edge_m']), float(c['near_tolerance_m'])
    final = float(opt['initial_near_m']) - sum(s.get('advance_m', 0.) for s in opt['sequence'])
    if not all(map(math.isfinite, (near, behind, tolerance))) or not final + .05 <= near <= .60 or not 0 < tolerance <= .05:
        raise ValueError(f'close.near_m must be {final + .05:.2f}..0.60 m and close.near_tolerance_m at most 0.05 m')
    # LIFT only clears the table's edge during APPROACH; here the cloth already hangs in front of it.
    opt['sequence'] = [s for s in opt['sequence'] if s['name'] not in ('LIFT', 'APPROACH')]
    for step in opt['sequence']:
        if step['name'] in ('PREPARE', 'LOWER'):
            step['target'][0] = round(near - behind, 4)
        elif step['name'] == 'DRAW':
            step['advance_m'] = round(near - final, 4)
    if no_walk:         # the arm targets stay where they are, so the hands end walk-distance short of the usual place
        opt['sequence'] = [s for s in opt['sequence'] if s['name'] != 'DRAW']
    opt['initial_near_m'], opt['initial_near_tolerance_m'] = near, tolerance
    return opt


STOP_CHOICES = ('PICK_DESCEND', 'GRASP', 'PICK_LIFT')


def near_argument(text):
    return text if text == 'camera' else float(text)


def argument_errors(args, walk_opt):
    """CLI combinations that are refused before ROS is contacted (pure; unit tested)."""
    errors = []
    camera = args.near_m == 'camera'
    if camera and args.mode != 'hardware':
        errors.append('--near-m camera is hardware only (the mock scene has no camera)')
    if camera and args.return_from:
        errors.append('--return-from needs a measured --near-m; the cloth may cover the table edges')
    if getattr(args, 'fetch', False) and (args.handover or args.return_from or args.pick_from not in (None, 'live')):
        errors.append('--fetch picks the cloth itself (no --handover, --return-from or saved PICK_JSON)')
    pick_only = bool(args.pick_from and (args.stop_after or args.reach_only))
    approach = getattr(args, 'approach', False)
    if args.mode == 'hardware' and args.near_m is None and not pick_only:
        errors.append('Hardware requires --near-m (measured; optional only for a pick-only run with --stop-after)')
    if approach:
        if args.pick_from != 'live':
            errors.append('--approach needs --pick-from live (it re-perceives after every step)')
        if getattr(args, 'walk_mode', 'script') != 'script':
            errors.append('--approach walks by script; it cannot be used with --walk-mode operator')
        if (walk_opt.get('pick') or {}).get('surface_object_id'):
            errors.append('--approach cannot use a manual pick.surface_object_id (it does not move with '
                          'the robot); use pick.surface.estimate')
    if args.nominal_walk and args.mode == 'hardware':
        errors.append('--nominal-walk is simulation only')
    if args.reach_only and args.stop_after not in (None, 'PICK_DESCEND'):
        errors.append('--reach-only conflicts with --stop-after ' + args.stop_after)
    if (args.reach_only or args.stop_after) and not args.pick_from:
        errors.append('--reach-only/--stop-after require --pick-from')
    if args.pick_from and args.return_from:
        errors.append('--pick-from cannot be combined with --return-from')
    if getattr(args, 'close', False) and (not args.handover or camera):
        errors.append('--close takes the cloth by hand and uses no camera (no --fetch, --pick-from, --return-from '
                      'or --near-m camera)')
    if getattr(args, 'no_walk', False) and not getattr(args, 'close', False):
        errors.append('--no-walk is for --close')
    if getattr(args, 'no_cloth', False) and not getattr(args, 'close', False):
        errors.append('--no-cloth is for --close')
    if args.handover and (args.pick_from or args.return_from):
        errors.append('--handover is for the spread phase alone (no --pick-from/--return-from)')
    if args.pick_from not in (None, 'live') and not Path(args.pick_from).is_file():
        errors.append(f'{args.pick_from} not found')
    if args.return_from and args.near_m is None:
        errors.append('--return-from requires the current --near-m')
    # The window protects the fixed PREPARE (shifted with the table); a pick replaces PREPARE.
    if args.near_m is not None and not camera and not args.return_from and not args.pick_from:
        tolerance = float(walk_opt.get('initial_near_tolerance_m', 0.15))
        offset = args.near_m - float(walk_opt['initial_near_m'])
        if abs(offset) > tolerance + 1e-9:
            errors.append(f'--near-m {args.near_m:.3f} is {offset:+.3f} m from initial_near_m '
                          f'{walk_opt["initial_near_m"]:.3f} (allowed ±{tolerance:.2f}); re-position the robot')
    return errors


def camera_near(args, walk_opt):
    """--near-m camera: measure, show, and let the operator accept the value (nothing moves)."""
    from table_camera import measure_start
    if not sys.stdin.isatty():
        raise RuntimeError('--near-m camera requires an interactive terminal')
    measured = yaml.safe_load(Path(args.config).read_text())['measured']
    table = {**measured, 'initial_near_m': float(walk_opt['initial_near_m'])}
    if args.y_m is not None:
        table['table_center_y_m'] = args.y_m
    print('Measuring the spread table with the head camera; robot and table must stand still.', flush=True)
    seen = measure_start(table)
    print(f'Camera: {seen["text"]}', flush=True)
    if not seen['offer']:
        raise RuntimeError('No usable camera distance; measure with a tape and pass --near-m <metres>')
    if input(f'Type \'cam\' to use {seen["near_m"]:.3f} m, anything else cancels: ').strip().lower() != 'cam':
        raise RuntimeError('Camera distance not accepted')
    return round(seen['near_m'], 3)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--mode', choices=['simulation', 'hardware'], required=True,
                   help='simulation: local mock MoveIt (domain 165); hardware: laboratory MoveIt (domain 164)')
    p.add_argument('--execute', action='store_true', help='Execute after each confirmation (default: plan only)')
    p.add_argument('--near-m', type=near_argument, metavar='M|camera',
                   help='Measured pelvis X of the table near-edge midpoint (hardware: required); '
                        '"camera" (hardware) measures it with the head camera and asks')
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
    p.add_argument('--stop-after', choices=STOP_CHOICES,
                   help='With --pick-from: end the run after this pick stage (phased testing)')
    p.add_argument('--reach-only', action='store_true', help='Same as --stop-after PICK_DESCEND')
    p.add_argument('--approach', action='store_true',
                   help='With --pick-from live: walk by /cmd_vel until the perceived cloth is at '
                        'pick.approach.target_x_m, re-perceiving after every step')
    p.add_argument('--fetch', action='store_true',
                   help='Whole flow: turn to the cloth stand, pick, walk back, turn to the table, spread '
                        '(implies --pick-from live --approach; layout in the walk config, fetch)')
    p.add_argument('--pick-style', choices=['scoop', 'top'],
                   help='scoop (default with --fetch): the cloth hangs over the edge of a high stand and is scooped '
                        'from below, palms up (config pick.scoop); top: from above, cloth flat on a low stand')
    p.add_argument('--grasp-mode', choices=['hands', 'attached'], default='hands',
                   help='hands: close the fingers; attached: the operator attaches (tapes) the cloth')
    p.add_argument('--handover', action='store_true',
                   help='Spread phase alone: after PREPARE, grasp/attach the cloth the operator hands over')
    p.add_argument('--close', action='store_true',
                   help='The robot already stands close to the table (config close.near_m): no camera and no long walk, '
                        'only a short step forward before spreading (implies --handover)')
    p.add_argument('--no-walk', action='store_true',
                   help='With --close: never walk (no /cmd_vel); arms only, e.g. while the robot hangs. The cloth then '
                        'reaches only the near part of the table')
    p.add_argument('--no-cloth', action='store_true',
                   help='With --close: trial without cloth and without a table. Does not ask about the cloth and does '
                        'not check the distance between the hands')
    p.add_argument('--return-from', type=Path, metavar='LOG_DIR',
                   help='Only retrace the stage endpoints recorded in LOG_DIR/history.json back to its start pose')
    args = p.parse_args()
    if args.fetch:
        args.pick_from, args.approach = args.pick_from or 'live', True
    args.pick_style = args.pick_style or ('scoop' if args.fetch else 'top')

    walk_opt = yaml.safe_load(Path(args.walk).read_text())
    if args.close:
        if not (args.fetch or args.pick_from or args.return_from):
            args.handover = True
        walk_opt = close_flow(walk_opt, no_walk=args.no_walk)
    errors = argument_errors(args, walk_opt)
    if errors:
        p.error('; '.join(errors))
    stop_after = 'PICK_DESCEND' if args.reach_only else args.stop_after
    from g1_spread_scene import validate_mode
    validate_mode(args.mode, os.environ)
    history = None
    if args.return_from:
        history = args.return_from / 'history.json'
        if not history.is_file():
            p.error(f'{history} not found')
    near_source = 'operator' if args.near_m is not None else 'nominal'
    if args.near_m == 'camera':
        args.near_m, near_source = camera_near(args, walk_opt), 'camera'
        errors = argument_errors(args, walk_opt)
        if errors:
            p.error('; '.join(errors))
    near = args.near_m if args.near_m is not None else walk_opt['initial_near_m']
    execute = args.mode if args.execute else None
    cfg, opt, controllers = load_walk(args.config, args.walk, near, args.y_m, args.yaw_rad, args.mode,
                                      execute, fixed_pelvis=args.mode == 'simulation')
    if args.close:
        # Without walking the arms' reach counts, not a place over the table: only LOWER follows the measured edge.
        opt = close_flow(opt, near if args.no_walk else None, args.no_walk)
    pick = pick_config = None
    if args.pick_from or args.handover:
        from cloth_pick_stages import load_pick_config
        pick_config = load_pick_config(opt)
        if args.pick_from and args.pick_style == 'scoop':
            from scoop_pick import load_scoop
            pick_config['scoop'] = load_scoop(opt['pick'])
    if args.pick_from:
        pick = {'config': pick_config, 'source': args.pick_from, 'stop_after': stop_after,
                'approach': args.approach}
        if pick_config['surface_object_id']:
            cfg['required_objects'].append(pick_config['surface_object_id'])
    align = None
    if args.handover and not args.close:       # second half alone: square up to the table before taking the cloth
        from fetch_cloth import load_fetch
        align = load_fetch(opt)
    fetch = None
    if args.fetch:
        from fetch_cloth import assumed_stand, fit_scoop, load_fetch
        fetch, surface = load_fetch(opt), pick_config['surface']
        if not surface['estimate']:
            p.error('--fetch needs pick.surface.estimate')
        if pick_config.get('scoop'):
            fit_scoop(pick_config, fetch, opt, cfg['measured_table']['cloth_width_m'])
        cfg['stand_box'] = {'id': surface['id'], **assumed_stand(fetch, pick_config, cfg['measured_table'])}
        cfg['required_objects'].append(surface['id'])
    elif pick_config and pick_config.get('scoop'):
        from fetch_cloth import fit_scoop
        fit_scoop(pick_config, None, opt, cfg['measured_table']['cloth_width_m'])
    if args.near_m is None and pick and stop_after and not fetch:
        # Pick-only run without a measured spread table: do not model that table at all.
        cfg['no_spread_table'] = True
        table_ids = (cfg['measured_table']['id'], 'spread_assumed_legs')
        cfg['required_objects'][:] = [o for o in cfg['required_objects'] if o not in table_ids]
    log_dir = args.log_dir or Path('results/sequence_runs') / (
        time.strftime('%Y%m%d-%H%M%S') + f'-{args.mode}' + ('-execute' if execute else '-plan'))
    log_dir.mkdir(parents=True, exist_ok=False)
    (log_dir / 'run.json').write_text(json.dumps({
        'argv': sys.argv, 'mode': args.mode, 'execute': bool(execute), 'near_m': near,
        'near_source': near_source,
        'group': cfg['planning']['group'], 'controllers': controllers,
        'return_from': str(args.return_from) if args.return_from else None,
        'walk_mode': args.walk_mode, 'pick_from': args.pick_from, 'stop_after': stop_after,
        'pick_style': args.pick_style if args.pick_from else None, 'grasp_mode': args.grasp_mode, 'handover': args.handover, 'approach': args.approach,
        'spread_table_modelled': not cfg.get('no_spread_table')}, indent=2))
    if args.pick_from not in (None, 'live'):
        (log_dir / 'pick_targets.json').write_text(Path(args.pick_from).read_text())
    (log_dir / 'walk.yaml').write_text(Path(args.walk).read_text())
    (log_dir / 'measured.yaml').write_text(Path(args.config).read_text())
    cfg['sequence'] = {'log_dir': str(log_dir), 'nominal_walk': args.nominal_walk,
                       'return_from': str(history) if history else None, 'walk': args.walk_mode,
                       'pick': pick, 'fetch': fetch, 'pick_config': pick_config, 'handover': args.handover,
                       'grasp_mode': args.grasp_mode, 'align': align, 'camera': not args.close, 'no_walk': args.no_walk,
                       'no_cloth': args.no_cloth, 'loose': args.close,
                       # Pick and handover start empty-handed; a plain spread phase may hold the cloth.
                       'holding_at_start': False if (pick or args.handover) else None}
    what = ('RETURN ONLY' if history else f'PICK until {stop_after}' if stop_after else
            'FETCH + SEQUENCE' if fetch else 'PICK + SEQUENCE' if pick else 'SPREAD from close to the table' if args.close else 'SPREAD with HANDOVER' if args.handover else 'SEQUENCE')
    print(f"{(execute or 'PLAN ONLY').upper()} / {what} / "
          f"scene {args.mode} / near {near:.3f} m / walk {'NONE' if args.no_walk else args.walk_mode} / log {log_dir}", flush=True)
    if args.close:
        limits = opt['close']
        print(f"Hands may end up to {limits['loose_tolerance_m']:.2f} m off; SPREAD is one motion and passes after "
              f"{limits['loose_reach_ratio']:.0%} of the way forward.", flush=True)
    if args.no_cloth:
        print('NO CLOTH trial: the distance between the hands is NOT checked. Keep the real table and cloth away.', flush=True)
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
