#!/usr/bin/env python3
"""Perceived two-hand pick for g1_spread_sequence.py: replaces the fixed PREPARE.

PICK_PREGRASP (both grasp points above the near cloth corners) -> PICK_DESCEND
(down to the cloth) -> GRASP (close both hands, operator-confirmed) -> PICK_LIFT
(straight up to the LIFT height) -> the existing LIFT and later stages.

Corners come from /cloth/corners_3d (live, via cloth_pick_targets) or from a JSON
saved by cloth_pick_targets.py. Every arm stage still goes through
WalkSession.stage: MoveIt plan, FK/whole-body/cloth-width checks, RViz, typed
confirmation, ExecuteTrajectory, endpoint check. PLAN ONLY unless --execute.

Phased testing: stop_after ends the pick at PICK_DESCEND (two-hand reach), GRASP
or PICK_LIFT. grasp_mode 'attached' replaces the finger close by an operator
attaching (e.g. taping) the cloth to both hands, confirmed by typing.
With --pick-from live and --execute the corners are perceived again after
PICK_PREGRASP; if the cloth moved more than recheck_tolerance_m, the descend
is refused.

The geometry helpers below need no ROS and are unit tested offline. All pick
values in config/spread_walk.yaml `pick:` are PROVISIONAL (not run on the robot).
"""
from datetime import datetime, timezone
import json
import math
from pathlib import Path

PICK_STAGES = ('PICK_PREGRASP', 'PICK_DESCEND', 'GRASP', 'PICK_LIFT')
STOP_POINTS = ('PICK_DESCEND', 'GRASP', 'PICK_LIFT')
GRASP_MODES = ('hands', 'attached')
OPEN_POSITIONS = [0.0] * 6
LOW_HAND_Z_M = -.10      # pelvis frame. Working postures are above 0; hanging arms and the safe pose at -0.23..-0.30

_RANGES = {  # key: (min, max) accepted values, metres / radians / seconds
    'approach_m': (0.03, 0.25),
    'clearance_m': (0.0, 0.10),
    'inset_side_m': (0.0, 0.10),
    'inset_depth_m': (0.0, 0.10),
    'waist_pitch_rad': (-0.10, 0.20),
    'max_age_s': (1.0, 600.0),
    'min_lift_m': (0.02, 0.50),
    'recheck_tolerance_m': (0.005, 0.10),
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
    a = p.get('approach', {})
    out['approach'] = {
        'target_x_m': _number(a.get('target_x_m'), 'approach.target_x_m', 0.15, 0.60),
        'tolerance_m': _number(a.get('tolerance_m'), 'approach.tolerance_m', 0.005, 0.10),
        'max_step_m': _number(a.get('max_step_m'), 'approach.max_step_m', 0.02, 0.50),
        'max_total_m': _number(a.get('max_total_m'), 'approach.max_total_m', 0.05, 1.50),
        'max_iterations': int(_number(a.get('max_iterations'), 'approach.max_iterations', 1, 10)),
        'max_lateral_m': _number(a.get('max_lateral_m'), 'approach.max_lateral_m', 0.0, 0.30),
        'max_yaw_rad': _number(a.get('max_yaw_rad'), 'approach.max_yaw_rad', 0.0, 0.50),
    }
    if out['approach']['tolerance_m'] >= out['approach']['max_step_m']:
        raise ValueError('pick.approach.tolerance_m must be below max_step_m')
    s = p.get('surface', {})
    if not isinstance(s.get('estimate'), bool):
        raise ValueError('pick.surface.estimate must be true or false')
    out['surface'] = {
        'estimate': s['estimate'],
        'id': s.get('id') if isinstance(s.get('id'), str) and s.get('id') else 'pick_surface_estimated',
        **{k: _number(s.get(k), 'surface.' + k, 0.0, 0.30)
           for k in ('margin_near_m', 'margin_far_m', 'margin_side_m')},
        'gap_m': _number(s.get('gap_m'), 'surface.gap_m', 0.0, 0.05),
    }
    if out['surface']['estimate'] and surface:
        raise ValueError('Use either pick.surface.estimate or pick.surface_object_id, not both')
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
    # A long lift in one joint-space motion bends away from the straight line (path_check allows 3 cm).
    middle = ([('PICK_LIFT_MID', {side: [xyz[0], xyz[1], (xyz[2] + lift_z) / 2] for side, xyz in grasp.items()})]
              if lift_z - top > .20 else [])
    return [
        ('PICK_PREGRASP', raised(grasp, pick['approach_m'])),
        ('PICK_DESCEND', grasp),
        ('GRASP', None),
        *middle,
        ('PICK_LIFT', {side: [xyz[0], xyz[1], lift_z] for side, xyz in grasp.items()}),
    ]


def lift_height(opt):
    for step in opt['sequence']:
        if step['name'] == 'LIFT':
            return float(step['target'][1])
    raise ValueError('Walk config has no LIFT stage to continue from')


def lift_points(session, name='LIFT'):
    """LIFT (or PREPARE) in front of the robot, wherever the spread table is."""
    opt = session.opt
    x, height, _ = next(s['target'] for s in opt['sequence'] if s['name'] == name)
    z, half = height - session.cfg['measured_table']['pelvis_height_m'], opt['spacing_m'] / 2
    return {'left': [x, half, z], 'right': [x, -half, z]}


def edge_frame(corners):
    """Near edge of the cloth: midpoint xyz, unit edge direction e (right->left)
    and unit normal n pointing away from the robot, both in the pelvis XY plane."""
    left, right = (_xyz(corners[s], s) for s in ('left', 'right'))
    ex, ey = left[0] - right[0], left[1] - right[1]
    length = math.hypot(ex, ey)
    if length < 1e-3:
        raise ValueError('Near corners coincide')
    e = (ex / length, ey / length)
    n = (e[1], -e[0])
    if n[0] < 0:
        raise ValueError('Near edge faces away from the robot; check the corner order')
    mid = [(a + b) / 2 for a, b in zip(left, right)]
    return mid, e, n, length


def approach_step(corners, approach):
    """Signed forward walk [m] that brings the near-edge midpoint toward target_x_m.
    0 when within tolerance; at most max_step_m. Refuses lateral/yaw misalignment,
    which forward walking cannot fix."""
    mid, _, n, _ = edge_frame(corners)
    if abs(mid[1]) > approach['max_lateral_m']:
        raise ValueError(f'Cloth midpoint is {mid[1]:+.3f} m to the side (limit '
                         f'{approach["max_lateral_m"]:.2f}); re-align the robot in front of the cloth')
    yaw = math.atan2(n[1], n[0])
    if abs(yaw) > approach['max_yaw_rad']:
        raise ValueError(f'Cloth edge rotated {yaw:+.3f} rad (limit {approach["max_yaw_rad"]:.2f}); '
                         're-align the robot square to the cloth')
    error = mid[0] - approach['target_x_m']
    if abs(error) <= approach['tolerance_m']:
        return 0.0
    return max(-approach['max_step_m'], min(approach['max_step_m'], error))


def shifted(corners, forward_m):
    """Corners as seen after the pelvis walked forward_m straight ahead."""
    return {side: [xyz[0] - forward_m, xyz[1], xyz[2]] for side, xyz in corners.items()}


def surface_box(corners, surface, cloth_length_m, pelvis_height_m):
    """Box under the cloth: footprint (+margins), from the floor to just below the cloth.
    Returns center xyz, size [along n, along e, z] and yaw (box X axis along n)."""
    mid, e, n, spacing = edge_frame(corners)
    top = min(corners['left'][2], corners['right'][2]) - surface['gap_m']
    bottom = -pelvis_height_m
    if top - bottom < 0.05:
        raise ValueError(f'Perceived cloth height {top + pelvis_height_m:.3f} m above the floor is implausible')
    depth = cloth_length_m + surface['margin_near_m'] + surface['margin_far_m']
    offset = cloth_length_m / 2 + (surface['margin_far_m'] - surface['margin_near_m']) / 2
    center = [mid[0] + n[0] * offset, mid[1] + n[1] * offset, (top + bottom) / 2]
    return {'center': center, 'size': [depth, spacing + 2 * surface['margin_side_m'], top - bottom],
            'yaw': math.atan2(n[1], n[0])}


# ---------------------------------------------------------------- ROS side
def perceive(session, pick, source, label='PICK_CORNERS'):
    """Return near corners: live from /cloth/corners_3d, or from a saved JSON."""
    from cloth_pick_targets import collect_pick_targets, limits_from_config
    cfg = session.cfg
    if source != 'live':
        corners, age = load_pick_file(source, pick['max_age_s'])
        session.record(name=label, source=str(source), age_s=round(age, 1), corners_pelvis_m=corners)
        return corners
    live = pick['live']
    limits = limits_from_config({'measured': {'cloth_width_m': cfg['measured_table']['cloth_width_m']},
                                 'workspace': cfg['workspace']}, live['spacing_tolerance_m'])
    pair, rejected = collect_pick_targets(session.node, limits, live['frames'], live['max_spread_m'],
                                          live['timeout_s'])
    corners = {side: [float(v) for v in pair[side]] for side in ('left', 'right')}
    session.record(name=label, source='live', frames=live['frames'], rejected_frames=rejected,
                   corners_pelvis_m=corners)
    return corners


def corner_shift(a, b):
    """Largest corner displacement [m] between two {'left','right'} observations."""
    return max(math.dist(a[s], b[s]) for s in ('left', 'right'))


def set_hands(session, positions, duration_s, safe_pose_config='config/safe_pose.yaml'):
    """Both hands to `positions`, reusing the safe-pose hand client (cancels on timeout/Ctrl+C)."""
    from g1_safe_pose import SafePose, load_safe_pose
    cfg = load_safe_pose(safe_pose_config)
    cfg['hands'] = {**cfg['hands'], 'positions': list(positions), 'duration_s': duration_s,
                    'close_first': True}
    SafePose(session.node, cfg, session.execute, lambda: None).close_hands()
    if session.execute == 'simulation':
        session.spin(duration_s + .5)       # no hand controller to wait for; the simulated fingers take this long


def grasp_mode(session):
    return session.cfg.get('sequence', {}).get('grasp_mode', 'hands')


def hands_low(session):
    """True if a hand is down beside the legs, where opening fingers catch on the knee (seen 2026-12-22)."""
    heights = [xyz[2] for xyz in session.node.fk(session.node.initial()[0]).values()]
    return min(heights) < LOW_HAND_Z_M


def confirm_opening(session):
    """The usual question; with low hands a phrase without a short word, so that it is never typed by habit."""
    if not hands_low(session):
        return session.node.confirm('OPEN BOTH HANDS')
    print('!!! 手が低い位置にあります。ここで開くと指が膝に当たります。ふつうは開かず、腕を上げてから開いてください。\n'
          '    指の周りが空いているのを見て、それでも開くときだけ、下の長い言葉をそのまま打ってください。', flush=True)
    return session.node.confirm('OPEN HANDS WHILE LOW')


def close_before_lowering(session, state, waist):
    """RETRACE ends with the arms down: close the hands while they are still up."""
    if not session.execute or grasp_mode(session) != 'hands' or session.cfg.get('sequence', {}).get('no_cloth'):
        return state, waist
    from g1_safe_pose import load_safe_pose
    session.node.stage = 'CLOSE_HANDS'
    print('=== CLOSE_HANDS: 腕を下ろす前に両手を閉じます。布と指が手の中にないことを確かめてください。 ===', flush=True)
    if not session.node.confirm('CLOSE BOTH HANDS'):
        raise RuntimeError('Hand closing cancelled; the arms stay up')
    hands = load_safe_pose('config/safe_pose.yaml')['hands']
    set_hands(session, hands['positions'], hands['duration_s'])
    return session.fresh()


def release_cloth(session, duration_s=2.0):
    """Operator-confirmed release: open both hands, or detach an attached cloth."""
    node = session.node
    if grasp_mode(session) == 'attached':
        print('=== RELEASE: detach the cloth from both hands by hand. ===', flush=True)
        if not node.confirm('CLOTH DETACHED'):
            raise RuntimeError('Cloth detach not confirmed')
    else:
        print('=== RELEASE: both hands will OPEN. The cloth drops where it is. ===', flush=True)
        if not confirm_opening(session):
            raise RuntimeError('Hand opening cancelled')
        set_hands(session, OPEN_POSITIONS, duration_s)
    session.holding = False
    session.record(name='RELEASE', mode=grasp_mode(session))


def open_empty_hands(session, state, waist, duration_s=2.0):
    """At PREPARE, before the handover: the safe pose left the hands closed, and down there they must not open."""
    if not session.execute:
        print('OPEN_HANDS (plan only): both hands would open', flush=True)
        return state, waist
    session.node.stage = 'OPEN_HANDS'
    print('=== OPEN_HANDS: both hands will open. Keep fingers clear. ===', flush=True)
    if not confirm_opening(session):
        raise RuntimeError('Hand opening cancelled')
    set_hands(session, OPEN_POSITIONS, duration_s)
    session.record(name='OPEN_HANDS', executed=True)
    return session.fresh()       # the finger joints changed


def close_on_handed_cloth(session, pick, label):
    """Close on the cloth the operator holds into the hands; again opens them for another try."""
    from g1_measured_spread import ask
    while True:
        print(f'=== {label}: 布の角を両手のひらに当ててください。grasp で両手が閉じます。指を挟まないように。 ===', flush=True)
        if not session.node.confirm('GRASP CLOTH'):
            raise RuntimeError('Grasp cancelled')
        session.holding = True  # fingers may be closed even if a later step fails
        set_hands(session, pick['hands']['positions'], pick['hands']['duration_s'])
        text = ask(session.node, '布を軽く引いて確かめてください。held = 持てた、again = 手を開いてやり直す:').lower()
        if text == 'held':
            return
        if text != 'again':
            raise RuntimeError('Grasp not confirmed by the operator')
        set_hands(session, OPEN_POSITIONS, pick['hands']['duration_s'])
        session.holding = False


def grasp_cloth(session, state, waist, pick, label='GRASP'):
    """Close both hands (grasp_mode hands) or let the operator attach the cloth."""
    node, mode = session.node, grasp_mode(session)
    if not session.execute:
        what = (f'both hands would close to {pick["hands"]["positions"]} in {pick["hands"]["duration_s"]:.1f} s'
                if mode == 'hands' else 'the operator would attach the cloth to both hands')
        print(f'{label} (plan only): {what}', flush=True)
        session.record(name=label, executed=False, mode=mode)
        return state, waist
    node.stage = label
    if mode == 'attached':
        print(f'=== {label}: attach (e.g. tape) the cloth corners to both hands now. Keep clear of the '
              'arms; nothing moves until you confirm. ===', flush=True)
        if not node.confirm('CLOTH ATTACHED'):
            raise RuntimeError('Cloth attachment not confirmed; stopped before lifting')
    elif label == 'HANDOVER':
        close_on_handed_cloth(session, pick, label)
    else:
        print(f'=== {label}: both hands close on the cloth. Check that the pads are at the corners '
              'and nothing else is between the fingers. ===', flush=True)
        if not node.confirm('GRASP CLOTH'):
            raise RuntimeError('Grasp cancelled; hands open at the cloth')
        session.holding = True  # fingers may be closed even if a later step fails
        set_hands(session, pick['hands']['positions'], pick['hands']['duration_s'])
        if not node.confirm('CLOTH GRASPED'):
            raise RuntimeError('Grasp not confirmed by the operator; stopped before lifting')
    session.holding = True
    # Finger joints changed: plan the next stage from a fresh state, not the old one.
    state, waist = session.fresh()
    session.record(name=label, executed=True, mode=mode)
    return state, waist


def recheck_corners(session, pick, corners):
    """After PICK_PREGRASP (live, executing): refuse to descend if the cloth moved."""
    try:
        again = perceive(session, pick, 'live', label='PICK_RECHECK')
    except (RuntimeError, ValueError) as exc:
        print(f'Corner recheck failed ({exc}); the arms may hide the cloth.', flush=True)
        if not session.node.confirm('DESCEND UNCHECKED'):
            raise RuntimeError('Descend cancelled: corners not re-observed') from exc
        session.record(name='PICK_RECHECK', skipped_by_operator=True)
        return
    shift = corner_shift(corners, again)
    if shift > pick['recheck_tolerance_m']:
        raise ValueError(f'Cloth corners moved {shift:.3f} m since perception '
                         f'(limit {pick["recheck_tolerance_m"]:.3f}); descend refused, perceive again')
    print(f'Corner recheck: moved {shift:.3f} m (limit {pick["recheck_tolerance_m"]:.3f})', flush=True)


def apply_surface(session, box, surface):
    """Add/replace the estimated pick surface box in the Planning Scene and read it back."""
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from g1_spread_scene import box_object
    node, cfg = session.node, session.cfg
    if session.execute == 'hardware' or cfg.get('walk_scene') == 'hardware':
        if not getattr(session, 'surface_approved', False):
            print(f'Pick surface box {surface["id"]}: center {[round(v, 3) for v in box["center"]]}, '
                  f'size {[round(v, 3) for v in box["size"]]}, yaw {box["yaw"]:+.3f}', flush=True)
            if not node.confirm('UPDATE HARDWARE SCENE'):
                raise RuntimeError('Pick surface update cancelled')
            session.surface_approved = True
    if 'stand_box' in cfg:   # --fetch: part of the world that moves with every walk and turn
        cfg['stand_box'] = {'id': surface['id'], **box}
        session.sync_world(lambda _: True)
        session.record(name='PICK_SURFACE', **box)
        return
    obj = box_object({'id': surface['id'], **box})

    def call(kind, name, request):
        client = node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=5.):
                raise RuntimeError(name + ' unavailable')
            return node.wait(client.call_async(request), 5., name)
        finally:
            node.destroy_client(client)
    request = ApplyPlanningScene.Request()
    request.scene.is_diff = request.scene.robot_state.is_diff = True
    request.scene.world.collision_objects = [obj]
    if not call(ApplyPlanningScene, '/apply_planning_scene', request).success:
        raise RuntimeError('Pick surface update failed')
    read = GetPlanningScene.Request()
    read.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
    ids = {o.id for o in call(GetPlanningScene, '/get_planning_scene', read).scene.world.collision_objects}
    if surface['id'] not in ids:
        raise RuntimeError(f'Pick surface {surface["id"]} missing after update')
    if surface['id'] not in cfg['required_objects']:
        cfg['required_objects'].append(surface['id'])
    session.record(name='PICK_SURFACE', **box)


def stand_shape(corners, pick, table):
    """Collision box of what the cloth lies on: solid down to the floor, or only a top to reach under (scoop)."""
    size = table['cloth_length_m'], table['pelvis_height_m']
    if pick.get('scoop'):
        from scoop_pick import board_box
        return board_box(corners, pick['scoop'], pick['surface'], *size)
    return surface_box(corners, pick['surface'], *size)


def update_surface(session, pick, corners):
    if pick['surface']['estimate']:
        apply_surface(session, stand_shape(corners, pick, session.cfg['measured_table']), pick['surface'])


def approach_cloth(session, state, pick, corners=None):
    """Walk by /cmd_vel until the cloth is at approach.target_x_m, re-perceiving after
    every step. Plan only: the walk is simulated by shifting the corners.
    Returns the corners as seen from the final pose."""
    a = pick['approach']
    has_table = not session.cfg.get('no_spread_table')
    fetch = session.cfg.get('sequence', {}).get('fetch')
    if corners is None:
        corners = perceive(session, pick, 'live', label='APPROACH_CORNERS')
    walked = 0.
    for i in range(1, a['max_iterations'] + 1):
        step = approach_step(corners, a)
        if step == 0.:
            mid = edge_frame(corners)[0]
            print(f'APPROACH done: cloth near edge {mid[0]:.3f} m ahead (target {a["target_x_m"]:.3f}), '
                  f'walked {walked:+.3f} m', flush=True)
            session.record(name='PICK_APPROACH', walked_m=round(walked, 4), near_edge_x_m=round(mid[0], 4))
            return corners
        if abs(walked + step) > a['max_total_m']:
            raise ValueError(f'Approach would walk {walked + step:+.3f} m in total (limit {a["max_total_m"]:.2f}); '
                             'place the robot closer to the cloth')
        # Whole-body clearance at the predicted pose, before any walking.
        label = f'PICK_APPROACH_{i}'
        session.node.stage = label
        if fetch:
            from fetch_cloth import sweep
            update_surface(session, pick, corners)
            sweep(session, state, forward=step)
        elif has_table:
            near = session.cfg['measured_table']['near_edge_distance_m']
            session.sweep(state, near, near - step)
        update_surface(session, pick, shifted(corners, step))
        session.valid(state)
        if not session.execute:
            print(f'{label} (plan only): would walk {step:+.3f} m on /cmd_vel', flush=True)
            corners, walked = shifted(corners, step), walked + step
            continue
        session.script_walk(label, step)
        walked += step
        state, _ = session.fresh()
        try:
            corners = perceive(session, pick, 'live', label=f'APPROACH_CORNERS_{i}')
        except (RuntimeError, ValueError) as exc:
            if not pick.get('scoop'):
                raise
            # So close to the high stand a little sideways offset already hides a corner.
            corners = shifted(corners, step)
            print(f'WARNING: cloth corners not seen after this walk ({exc}). Going on with the last ones seen, '
                  f'moved by the commanded {step:+.3f} m; look closely before the hands go in.', flush=True)
            session.record(name=f'APPROACH_CORNERS_{i}', source='dead_reckoned', corners_pelvis_m=corners)
    raise ValueError(f'Cloth not within {a["tolerance_m"]:.3f} m of the target after '
                     f'{a["max_iterations"]} steps; check perception and the walk')


def run_pick(session, state, waist, pick, source, stop_after=None, after_stage=None, corners=None):
    """Perceive (unless corners are given), then PICK_PREGRASP -> PICK_DESCEND
    [-> GRASP -> PICK_LIFT]. Returns (state, waist). stop_after: None (all) or one of STOP_POINTS.
    With pick['scoop'] the stages of scoop_pick.py instead (PICK_DESCEND is then PICK_SCOOP)."""
    from g1_measured_spread import joint_values
    if stop_after not in (None, *STOP_POINTS):
        raise ValueError(f'stop_after must be one of {STOP_POINTS}')
    cfg = session.cfg
    t = cfg['measured_table']
    if corners is None:
        corners = perceive(session, pick, source)
    update_surface(session, pick, corners)
    scoop = pick.get('scoop')
    if scoop:
        from scoop_pick import check_hanging, scoop_stages, stage_joints
        check_hanging(corners, scoop, t['pelvis_height_m'])
        stages = scoop_stages(corners, scoop, session.opt['offsets'], lift_points(session))
        grasp = dict((s[0], s[1]) for s in stages)['PICK_SCOOP']
        stop_after = 'PICK_SCOOP' if stop_after == 'PICK_DESCEND' else stop_after
    else:
        grasp = grasp_points(corners, pick)
        stages = [(name, points, None, pick['waist_pitch_rad']) for name, points in
                  pick_targets(grasp, pick, lift_height(session.opt), t['pelvis_height_m'])]
    spacing = check_grasp_geometry(grasp, cfg['hands'], t['cloth_width_m'])
    session.record(name='PICK_TARGETS', grasp_pelvis_m=grasp, spacing_m=round(spacing, 4),
                   stages={s[0]: s[1] for s in stages if s[1]})
    print(f'PICK: grasp points {json.dumps(grasp)} (spacing {spacing:.3f} m)', flush=True)
    for name, points, rotations, pitch in stages:
        if name == 'GRASP':
            state, waist = grasp_cloth(session, state, waist, pick)
        else:
            if name == 'PICK_DESCEND' and source == 'live' and session.execute:
                recheck_corners(session, pick, corners)
            elif name == 'PICK_SCOOP' and session.execute:
                # Bent forward, the head camera no longer sees the far corners: a person looks instead.
                print('Look: the fingertips must be in front of and BELOW the hanging end of the cloth, and nothing '
                      '(a leg, a hand) may be under the edge of the stand.', flush=True)
            if scoop:
                joints, goals = stage_joints(session.solve, joint_values(state), (name, points, rotations, pitch),
                                             lift_points(session))
            else:
                joints, goals = session.solve(joint_values(state), [None, None, pitch], points=points)
            state, waist = session.stage(name, state, waist, joints=joints, goals=goals)
            if after_stage:
                after_stage(name)
        if name == stop_after:
            break
    return state, waist
