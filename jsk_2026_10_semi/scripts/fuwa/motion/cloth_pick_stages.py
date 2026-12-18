#!/usr/bin/env python3
"""Perceived two-hand pick for g1_spread_sequence.py: replaces the fixed PREPARE.

PICK_PREGRASP (both grasp points above the near cloth corners) -> PICK_DESCEND
(down to the cloth) -> GRASP (close both hands, operator-confirmed) -> PICK_LIFT
(straight up to the LIFT height) -> the existing LIFT and later stages.

Corners come from /cloth/corners_3d (live, via cloth_pick_targets) or from a JSON
saved by cloth_pick_targets.py. Every arm stage still goes through
WalkSession.stage: MoveIt plan, FK/whole-body/cloth-width checks, RViz, typed
confirmation, ExecuteTrajectory, endpoint check. PLAN ONLY unless --execute.

The geometry helpers below need no ROS and are unit tested offline. All pick
values in config/spread_walk.yaml `pick:` are PROVISIONAL (not run on the robot).
"""
from datetime import datetime, timezone
import json
import math
from pathlib import Path

PICK_STAGES = ('PICK_PREGRASP', 'PICK_DESCEND', 'GRASP', 'PICK_LIFT')
REACH_STAGES = ('PICK_PREGRASP', 'PICK_DESCEND')

_RANGES = {  # key: (min, max) accepted values, metres / radians / seconds
    'approach_m': (0.03, 0.25),
    'clearance_m': (0.0, 0.10),
    'inset_side_m': (0.0, 0.10),
    'inset_depth_m': (0.0, 0.10),
    'waist_pitch_rad': (-0.10, 0.20),
    'max_age_s': (1.0, 600.0),
    'min_lift_m': (0.02, 0.50),
}


def _number(value, label, lo=None, hi=None):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f'pick.{label} must be a finite number')
    if (lo is not None and value < lo) or (hi is not None and value > hi):
        raise ValueError(f'pick.{label} = {value} outside [{lo}, {hi}]')
    return float(value)


def load_pick_config(opt):
    """Validate the `pick:` section of the walk config; returns a normalized copy."""
    p = opt.get('pick')
    if not isinstance(p, dict):
        raise ValueError('Walk config requires a pick section for --pick-from')
    out = {k: _number(p.get(k), k, *r) for k, r in _RANGES.items()}
    live = p.get('live', {})
    out['live'] = {
        'frames': int(_number(live.get('frames'), 'live.frames', 1, 100)),
        'max_spread_m': _number(live.get('max_spread_m'), 'live.max_spread_m', 0.001, 0.05),
        'spacing_tolerance_m': _number(live.get('spacing_tolerance_m'), 'live.spacing_tolerance_m', 0.0, 0.20),
        'timeout_s': _number(live.get('timeout_s'), 'live.timeout_s', 1.0, 120.0),
    }
    hands = p.get('hands', {})
    positions = hands.get('positions')
    if not isinstance(positions, list) or len(positions) != 6:
        raise ValueError('pick.hands.positions needs six finger targets')
    out['hands'] = {'positions': [_number(v, 'hands.positions', -0.5, 2.0) for v in positions],
                    'duration_s': _number(hands.get('duration_s'), 'hands.duration_s', 0.5, 15.0)}
    surface = p.get('surface_object_id')
    if surface is not None and (not isinstance(surface, str) or not surface):
        raise ValueError('pick.surface_object_id must be a collision object ID or null')
    out['surface_object_id'] = surface
    return out


def _xyz(value, label):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'{label} must be [x, y, z]')
    return [float(_number(v, label)) for v in value]


def load_pick_file(path, max_age_s, now=None):
    """Near cloth corners {'left','right'} (pelvis) from cloth_pick_targets.py JSON.
    Rejects other frames and files older than max_age_s (the robot may have moved)."""
    data = json.loads(Path(path).read_text())
    if data.get('frame') != 'pelvis':
        raise ValueError(f'{path}: frame {data.get("frame")!r} is not pelvis')
    try:
        stamp = datetime.strptime(data['stamp'], '%Y-%m-%dT%H:%M:%S%z')
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'{path}: missing or malformed stamp') from exc
    now = now or datetime.now(timezone.utc)
    age = (now - stamp).total_seconds()
    if not -5.0 <= age <= max_age_s:
        raise ValueError(f'{path}: corners are {age:.0f} s old (allowed {max_age_s:.0f} s); '
                         'perceive again without moving the robot')
    points = data.get('grasp_points_m', {})
    return {side: _xyz(points.get(side), f'grasp_points_m.{side}') for side in ('left', 'right')}, age


def grasp_points(corners, pick):
    """Near corners -> grasp points, moved onto the cloth.

    inset_side_m: along the near edge toward the other corner.
    inset_depth_m: perpendicular to the near edge, away from the robot (+x side).
    clearance_m: above the perceived surface (grasp point = pad, not the wrist).
    """
    left, right = (_xyz(corners[s], s) for s in ('left', 'right'))
    ex, ey = left[0] - right[0], left[1] - right[1]
    length = math.hypot(ex, ey)
    if length < 1e-3:
        raise ValueError('Near corners coincide')
    ex, ey = ex / length, ey / length
    nx, ny = ey, -ex  # clockwise normal; left has larger Y, so this points to +x
    if nx < 0:
        raise ValueError('Near edge faces away from the robot; check the corner order')
    s, d, c = pick['inset_side_m'], pick['inset_depth_m'], pick['clearance_m']
    return {
        'left': [left[0] - ex*s + nx*d, left[1] - ey*s + ny*d, left[2] + c],
        'right': [right[0] + ex*s + nx*d, right[1] + ey*s + ny*d, right[2] + c],
    }


def check_grasp_geometry(points, hands, cloth_width_m):
    """Same limits verify_walk_path applies along every path: spacing and level."""
    spacing = math.dist(points['left'], points['right'])
    hi = min(cloth_width_m, hands['max_distance'])
    if not hands['min_distance'] <= spacing <= hi:
        raise ValueError(f'Grasp spacing {spacing:.3f} m outside [{hands["min_distance"]:.3f}, {hi:.3f}]; '
                         'increase pick.inset_side_m or check the corners')
    dz = abs(points['left'][2] - points['right'][2])
    if dz > hands['max_height_difference']:
        raise ValueError(f'Grasp points differ in height by {dz:.3f} m')
    return spacing


def raised(points, dz):
    return {side: [xyz[0], xyz[1], xyz[2] + dz] for side, xyz in points.items()}


def pick_targets(grasp, pick, lift_height_m, pelvis_height_m):
    """Ordered (stage, points) for the arm stages; GRASP has no arm motion."""
    lift_z = lift_height_m - pelvis_height_m
    top = max(xyz[2] for xyz in grasp.values())
    if lift_z - top < pick['min_lift_m']:
        raise ValueError(f'LIFT height {lift_height_m:.3f} m is only {lift_z - top:.3f} m above the grasp '
                         f'(need {pick["min_lift_m"]:.3f}); the cloth surface is too high for this sequence')
    return [
        ('PICK_PREGRASP', raised(grasp, pick['approach_m'])),
        ('PICK_DESCEND', grasp),
        ('GRASP', None),
        ('PICK_LIFT', {side: [xyz[0], xyz[1], lift_z] for side, xyz in grasp.items()}),
    ]


def lift_height(opt):
    for step in opt['sequence']:
        if step['name'] == 'LIFT':
            return float(step['target'][1])
    raise ValueError('Walk config has no LIFT stage to continue from')


# ---------------------------------------------------------------- ROS side
def perceive(session, pick, source):
    """Return near corners: live from /cloth/corners_3d, or from a saved JSON."""
    from cloth_pick_targets import collect_pick_targets, limits_from_config
    cfg = session.cfg
    if source != 'live':
        corners, age = load_pick_file(source, pick['max_age_s'])
        session.record(name='PICK_CORNERS', source=str(source), age_s=round(age, 1),
                       corners_pelvis_m=corners)
        return corners
    live = pick['live']
    limits = limits_from_config({'measured': {'cloth_width_m': cfg['measured_table']['cloth_width_m']},
                                 'workspace': cfg['workspace']}, live['spacing_tolerance_m'])
    pair, rejected = collect_pick_targets(session.node, limits, live['frames'], live['max_spread_m'],
                                          live['timeout_s'])
    corners = {side: [float(v) for v in pair[side]] for side in ('left', 'right')}
    session.record(name='PICK_CORNERS', source='live', frames=live['frames'], rejected_frames=rejected,
                   corners_pelvis_m=corners)
    return corners


def close_hands(session, pick, safe_pose_config='config/safe_pose.yaml'):
    """Both hands to pick.hands.positions, reusing the safe-pose hand client."""
    from g1_safe_pose import SafePose, load_safe_pose
    cfg = load_safe_pose(safe_pose_config)
    cfg['hands'] = {**cfg['hands'], **pick['hands'], 'close_first': True}
    SafePose(session.node, cfg, session.execute, lambda: None).close_hands()


def run_pick(session, state, waist, pick, source, reach_only=False, after_stage=None):
    """Perceive, then PICK_PREGRASP -> PICK_DESCEND [-> GRASP -> PICK_LIFT]. Returns (state, waist)."""
    from g1_measured_spread import joint_values
    cfg, node = session.cfg, session.node
    t = cfg['measured_table']
    corners = perceive(session, pick, source)
    grasp = grasp_points(corners, pick)
    spacing = check_grasp_geometry(grasp, cfg['hands'], t['cloth_width_m'])
    stages = pick_targets(grasp, pick, lift_height(session.opt), t['pelvis_height_m'])
    session.record(name='PICK_TARGETS', grasp_pelvis_m=grasp, spacing_m=round(spacing, 4),
                   stages={name: pts for name, pts in stages if pts})
    print(f'PICK: grasp points {json.dumps(grasp)} (spacing {spacing:.3f} m)', flush=True)
    target = [None, None, pick['waist_pitch_rad']]
    for name, points in stages:
        if reach_only and name not in REACH_STAGES:
            break
        if name == 'GRASP':
            state, waist = grasp_cloth(session, state, waist, pick)
            continue
        joints, goals = session.solve(joint_values(state), target, points=points)
        state, waist = session.stage(name, state, waist, joints=joints, goals=goals)
        if after_stage:
            after_stage(name)
    return state, waist


def grasp_cloth(session, state, waist, pick):
    node = session.node
    if not session.execute:
        print('GRASP (plan only): both hands would close to '
              f'{pick["hands"]["positions"]} in {pick["hands"]["duration_s"]:.1f} s', flush=True)
        session.record(name='GRASP', executed=False)
        return state, waist
    print('=== GRASP: both hands close on the cloth. Check that the pads are at the corners '
          'and nothing else is between the fingers. ===', flush=True)
    if not node.confirm('GRASP CLOTH'):
        raise RuntimeError('Grasp cancelled; hands open at the cloth')
    close_hands(session, pick)
    if not node.confirm('CLOTH GRASPED'):
        raise RuntimeError('Grasp not confirmed by the operator; stopped before PICK_LIFT')
    # Finger joints changed: plan the next stage from a fresh state, not the old one.
    state, waist = session.fresh()
    session.record(name='GRASP', executed=True)
    return state, waist
