#!/usr/bin/env python3
"""Plan a measured cloth path; hardware execution requires explicit confirmation."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import yaml
from g1_spread_cloth import validate_config, run_ros, table_xy
from short_words import expand, SafeRequested, is_safe, typed_safe

STAGE_MAP={'lift':'lift','approach':'stretch','lower':'reach','forward':'lower','spread':'pull'}


def finite_number(value,label,positive=False):
    if type(value) not in (int,float) or not math.isfinite(value) or (positive and value<=0):raise ValueError('Invalid '+label)
    return float(value)


def normalized_xyzw(q):
    if not isinstance(q,list) or len(q)!=4:raise ValueError('Expected quaternion xyzw')
    values=[finite_number(a,'orientation') for a in q];norm=math.sqrt(sum(a*a for a in values))
    if norm<1e-8 or abs(norm-1.)>.001:raise ValueError('Quaternion must be unit xyzw')
    return [a/norm for a in values]


def rotate_xyzw(q,v):
    if not isinstance(q,list) or len(q)!=4 or not isinstance(v,list) or len(v)!=3:raise ValueError('Expected quaternion xyzw and wrist-frame XYZ offset')
    x,y,z,w=normalized_xyzw(q);vx,vy,vz=[finite_number(a,'offset') for a in v]
    tx=2*(y*vz-z*vy);ty=2*(z*vx-x*vz);tz=2*(x*vy-y*vx)
    return [vx+w*tx+y*tz-z*ty,vy+w*ty+z*tx-x*tz,vz+w*tz+x*ty-y*tx]


def converted_grasp(x,y,z,source,measured):
    """Old world -> measured pelvis; x axes aligned and table centered at configured Y."""
    old_depth=finite_number(source['old_table_depth_m'],'old depth',True);new_depth=finite_number(measured['table_depth_m'],'depth',True)
    old_width=finite_number(source['old_cloth_width_m'],'old width',True);new_width=finite_number(measured['cloth_width_m'],'width',True)
    old_len=finite_number(source['old_cloth_length_m'],'old length',True);new_len=finite_number(measured['cloth_length_m'],'length',True)
    distance=finite_number(measured['near_edge_distance_m'],'near edge distance')
    if distance<0:raise ValueError('near edge distance must be nonnegative')
    dx=finite_number(x,'x')+old_depth/2
    return [distance+dx*(new_len/old_len if dx<0 else new_depth/old_depth),
            finite_number(measured['table_center_y_m'],'table y')+finite_number(y,'y')*new_width/old_width,
            finite_number(z,'z')-finite_number(source['old_table_height_m'],'old height',True)+finite_number(measured['table_height_m'],'height',True)-finite_number(measured['pelvis_height_m'],'pelvis height',True)]


def make_config(spec,plan):
    source=spec['source'];measured=spec['measured'];hands=spec['hands'];extra=finite_number(spec['motion']['lift_extra_m'],'lift_extra_m')
    old_cfg=yaml.safe_load(Path(source['cloth_config_file']).read_text())
    digest=hashlib.sha256(json.dumps(old_cfg,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    if digest!=plan.get('reference_config_sha256'):raise ValueError('Source cloth configuration does not match the validated trajectory hash')
    old_table=old_cfg['table'];old_cloth=old_cfg['cloth']
    if old_table['position']!=[0.,0.]:raise ValueError('Source table center must be [0,0]')
    expected={'old_table_depth_m':old_table['depth'],'old_table_height_m':old_table['height'],
              'old_cloth_width_m':old_cloth['width'],'old_cloth_length_m':old_cloth['length'],
              'initial_grasp_x_m':-old_table['depth']/2-old_cloth['length']-.03,
              'initial_grasp_height_m':old_table['height']+old_cfg['motion']['initial_height'],
              'old_grasp_y_m':old_cloth['width']/2}
    if any(not math.isclose(finite_number(source[k],k),v,abs_tol=1e-9) for k,v in expected.items()):raise ValueError('Source dimensions or initial grasp disagree with the validated cloth config')

    if not 0<=extra<=.20:raise ValueError('lift_extra_m must be between 0 and 0.20 m')
    if plan.get('frame_id')!='mujoco_world':raise ValueError('Source must be in mujoco_world')
    source_points={w['name']:w for w in plan['waypoints']}
    required=('approach_near_edge','lower_free_edge','draw_across_table','release_position')
    if any(n not in source_points for n in required):raise ValueError('Source waypoint missing')
    old_y=finite_number(source['old_grasp_y_m'],'old grasp y',True)
    spacing=finite_number(measured.get('grasp_spacing_m',measured['cloth_width_m']),'grasp spacing',True)
    if spacing>finite_number(measured['cloth_width_m'],'cloth width',True):raise ValueError('Grasp spacing exceeds cloth width')
    points=[(source['initial_grasp_x_m'],source['initial_grasp_height_m']+extra),
            (source_points[required[0]]['x'],source_points[required[0]]['z']+extra),
            (source_points[required[1]]['x'],source_points[required[1]]['z']),
            (source_points[required[2]]['x'],source_points[required[2]]['z']),
            (source_points[required[3]]['x'],source_points[required[3]]['z'])]
    cfg={'frame_id':'pelvis','planning':spec['planning'],'workspace':spec['workspace'],
         'required_objects':spec['required_objects'],'hands':spec['hand_distance'],'stages':{},
         'measured_table':{'id':spec['table_collision_id'],**measured},
         'path_check':spec.get('path_check',{}), 'grasp_offsets':{side:hands[side]['wrist_to_grasp_m'] for side in ('left','right')}}
    coordinates={}
    for (name,legacy),(x,z) in zip(STAGE_MAP.items(),points):
        cfg['stages'][legacy]={};coordinates[name]={}
        for side,y in (('left',old_y),('right',-old_y)):
            grasp=converted_grasp(x,y,z,source,measured)
            grasp[1]=finite_number(measured['table_center_y_m'],'table y') + (spacing/2 if side=='left' else -spacing/2)
            q=normalized_xyzw(hands[side]['wrist_orientation_xyzw'])
            delta=spec['motion']['stage_offset_m'][name]
            if not isinstance(delta,list) or len(delta)!=3:raise ValueError('Each stage offset must be XYZ')
            side_delta=spec['motion'].get('stage_side_offset_m',{}).get(name,{}).get(side,[0.,0.,0.])
            if not isinstance(side_delta,list) or len(side_delta)!=3:raise ValueError('Each side offset must be XYZ')
            grasp=[a+finite_number(b,'stage offset')+finite_number(c,'side offset') for a,b,c in zip(grasp,delta,side_delta)]
            offset=rotate_xyzw(q,hands[side]['wrist_to_grasp_m']);wrist=[a-b for a,b in zip(grasp,offset)]
            cfg['stages'][legacy][side]={'position':wrist,'orientation':q}
            coordinates[name][side]={'grasp_pelvis_m':grasp,'wrist_pelvis_m':wrist,'wrist_orientation_xyzw':q}
    cfg['initial_target'] = {side: ([*cfg['stages']['lift'][side]['position'][:2], cfg['stages']['lift'][side]['position'][2]-extra], cfg['stages']['lift'][side]['orientation']) for side in ('left','right')}
    targets=validate_config(cfg)
    return cfg,{name:targets[legacy] for name,legacy in STAGE_MAP.items()},coordinates


MAX_TABLE_Y_M = 0.20    # larger lateral offsets: re-align the robot instead
MAX_TABLE_YAW_RAD = 0.35


def set_table_pose(cfg, near, y, yaw):
    table = cfg['measured_table']
    table['near_edge_distance_m'] = finite_number(near, 'near distance', True)
    if y is not None:
        table['table_center_y_m'] = finite_number(y, 'near-edge midpoint y')
        if abs(table['table_center_y_m']) > MAX_TABLE_Y_M:
            raise ValueError(f'Table offset y {y:.3f} m above {MAX_TABLE_Y_M} m; re-align the robot')
    table['yaw_rad'] = finite_number(yaw, 'table yaw')
    if abs(table['yaw_rad']) > MAX_TABLE_YAW_RAD:
        raise ValueError(f'Table yaw {yaw:.3f} rad above {MAX_TABLE_YAW_RAD} rad; re-align the robot')


def walk_solver(cfg, opt):
    import xml.etree.ElementTree as ET
    import numpy as np
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    from g1_spread_cloth import ARMS, WAIST, urdf_limits
    from joint_pose import GROUPS

    t = cfg['measured_table']
    if not 0 < opt['spacing_m'] <= t['cloth_width_m']:
        raise ValueError('Invalid cloth spacing')
    sides = ('left', 'right')
    path = Path(cfg['planning']['joint_limits_urdf']).expanduser()
    root = ET.parse(path)
    bounds = urdf_limits(path, ARMS + WAIST)
    chains = {}
    for side in sides:
        chain = []
        link = 'pelvis'
        for name in WAIST + GROUPS[side + '_arm']:
            joint = root.find(f"joint[@name='{name}']")
            if joint.find('parent').get('link') != link:
                raise ValueError('Unexpected URDF chain')
            link = joint.find('child').get('link')
            origin = joint.find('origin')
            chain.append((np.fromstring(origin.get('xyz'), sep=' '),
                          Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' ')).as_matrix(),
                          np.fromstring(joint.find('axis').get('xyz'), sep=' ')))
        chains[side] = chain

    def solve(seed, target, points=None, rotations=None):
        # rotations: optional wrist rotations (3x3 rows, pelvis); default level, palms inward.
        # Fix the shared waist once. Penalize wrist rotation and branch jumps.
        # points: optional {'left': xyz, 'right': xyz} grasp goals in pelvis
        # (perceived pick); then only the waist pitch of target is used.
        x, height, pitch = target
        solution = dict(zip(WAIST, [0., 0., pitch]))
        goals = {}
        for side, sign in zip(sides, (1, -1)):
            names = GROUPS[side + '_arm']
            previous = np.array([seed[k] for k in names])
            if points is not None:
                goal = np.array(points[side], dtype=float)
            else:
                xy = table_xy(t, x - t['near_edge_distance_m'], sign * opt['spacing_m']/2)
                goal = np.array([*xy, height - t['pelvis_height_m']])
            if not np.all(np.isfinite(goal)) or not np.all((cfg['workspace']['min'] <= goal) & (goal <= cfg['workspace']['max'])):
                raise ValueError('Grasp outside workspace')
            goals[side] = goal.tolist()

            wanted = None if rotations is None else np.array(rotations[side], dtype=float)

            def error(q):
                p, r = np.zeros(3), np.eye(3)
                for (origin, fixed, axis), value in zip(chains[side], [0., 0., pitch, *q]):
                    p += r @ origin
                    r = r @ fixed @ Rotation.from_rotvec(axis * value).as_matrix()
                residual = p + r @ opt['offsets'][side] - goal
                if wanted is not None:      # the direction of the palm matters here
                    return np.r_[1000 * residual, 60 * Rotation.from_matrix(r @ wanted.T).as_rotvec(),
                                 .3 * (q - previous), .1 * q,
                                 20 * max(0., .10 - sign * q[1])]     # upper arm clear of the torso
                return np.r_[1000 * residual, 2 * Rotation.from_matrix(r).as_rotvec(),
                             q - previous, .15 * q]

            lo, hi = np.array([bounds[k] for k in names]).T
            q = least_squares(error, np.clip(previous, lo+.003, hi-.003), bounds=(lo+.002, hi-.002)).x
            if wanted is not None and np.linalg.norm(error(q)[3:6]) > 60 * .15:
                raise ValueError(f'{side} unreachable with this palm direction, '
                                 f'{np.degrees(np.linalg.norm(error(q)[3:6]) / 60):.0f} deg off')
            if np.linalg.norm(error(q)[:3]) > 2:
                raise ValueError(f'{side} unreachable, residual mm {error(q)[:3]}')
            solution.update(zip(names, q.tolist()))
        return solution, goals

    return solve


def verify_walk_path(cfg, node, result, start_xyz, goals, valid):
    from g1_spread_cloth import sampled_states, point_segment_distance
    from g1_plan_approach import chained_start
    end = chained_start(result)
    sides = ('left', 'right')
    t = cfg['measured_table']
    deviation = 0.
    spacing = []
    for sample in sampled_states(result, cfg['path_check']['max_joint_step_rad']):
        valid(sample)
        xyz = node.fk(sample)
        spacing.append(math.dist(*xyz.values()))
        if not cfg['hands']['min_distance'] <= spacing[-1] <= min(t['cloth_width_m'],cfg['hands']['max_distance']) or abs(xyz['left'][2]-xyz['right'][2]) > cfg['hands']['max_height_difference']:
            raise ValueError(f'Cloth geometry {xyz}')
        for side in sides:
            deviation = max(deviation, point_segment_distance(xyz[side], start_xyz[side], goals[side]))
    if deviation > cfg['path_check']['max_deviation_m']:
        raise ValueError(f'FK deviation {deviation}')
    if any(math.dist(node.fk(end)[s], goals[s]) > cfg['planning']['position_tolerance'] for s in sides):
        raise ValueError('FK endpoint failed')
    return deviation, spacing


def angle_between(a, b):
    return 2*math.acos(min(1., abs(sum(x*y for x, y in zip(a, b)))))


def execution_check(opt):
    """Post-execution acceptance limits. Hardware compares wrist poses only."""
    c = opt.get('execution_check')
    if not isinstance(c, dict):
        raise ValueError('Walk config requires execution_check')
    out = {k: finite_number(c.get(k), k, True) for k in
           ('position_tolerance_m', 'orientation_tolerance_rad', 'settle_timeout_s',
            'walk_hold_tolerance_m')}
    if out['position_tolerance_m'] > .05 or out['walk_hold_tolerance_m'] > .10:
        raise ValueError('Execution tolerances are too loose')
    return out


def loose_check(check, opt):
    """--close only: wider hand limits, and SPREAD is good enough after most of the way forward."""
    close = opt.get('close') or {}
    limit, angle, ratio, wider = (finite_number(close.get(k), 'close.' + k, True) for k in
                                  ('loose_tolerance_m', 'loose_orientation_rad', 'loose_reach_ratio', 'loose_spacing_m'))
    if not check['position_tolerance_m'] <= limit <= .15 or not check['orientation_tolerance_rad'] <= angle <= .35:
        raise ValueError('close.loose_* limits must be between the normal ones and 0.15 m / 0.35 rad')
    if wider > .05:
        raise ValueError('close.loose_spacing_m must be at most 0.05')
    if not .5 <= ratio <= 1.:
        raise ValueError('close.loose_reach_ratio must be 0.5..1')
    return {**check, 'position_tolerance_m': limit, 'orientation_tolerance_rad': angle, 'reach_ratio': ratio,
            'spacing_margin_m': wider,
            'walk_hold_tolerance_m': limit}


def reached_far_enough(start, expected, actual, ratio, limit):
    """Both hands went at least ratio of the way forward; sideways and in height they are within limit."""
    for side in expected:
        planned = expected[side][0] - start[side][0]
        if planned <= 0. or actual[side][0] - start[side][0] < ratio * planned:
            return False
        if actual[side][0] - expected[side][0] > limit or math.dist(actual[side][1:], expected[side][1:]) > limit:
            return False
    return True


def joint_values(state):
    return dict(zip(state.joint_state.name, state.joint_state.position))


def discard_typeahead():
    """Short words repeat, so a word typed before its question must not answer it."""
    try:
        import termios
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    except Exception:
        pass


def ask(node, prompt, menu=False):
    """menu: the recovery menu, where safe is one of the answers; elsewhere it stops everything."""
    import select
    import rclpy
    if not sys.stdin.isatty():
        raise RuntimeError('Operator input requires an interactive terminal')
    if not menu and typed_safe():
        raise SafeRequested()
    discard_typeahead()
    print(prompt, flush=True)
    intent = getattr(node, 'intent', None)
    if intent is not None:
        intent.status(getattr(node, 'stage', ''), 'WAITING', 'answer in the terminal: ' + prompt[:70])
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.05)
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if not line:
                raise RuntimeError('Operator input closed')
            if not menu and is_safe(line):
                raise SafeRequested()
            return expand(line.strip())
    raise RuntimeError('ROS shut down')


def planned_near(opt, name):
    """Configured pelvis-to-near-edge distance after the named walk step."""
    near = opt['initial_near_m']
    for step in opt['sequence']:
        if 'advance_m' in step:
            near -= step['advance_m']
            if step['name'] == name:
                return round(near, 9)
    raise ValueError('Unknown walk step ' + name)


def stop_window(step):
    lo, hi = (finite_number(v, 'stop_window_m') for v in step['stop_window_m'])
    if not lo <= 0 <= hi or hi - lo > .10:
        raise ValueError('stop_window_m must contain 0 and span at most 0.10 m')
    return lo, hi


def parse_table_input(text, nominal, y, yaw, allow_default, window):
    """'near [y [yaw]]' in metres/radians. Empty keeps the nominal values if allowed.
    window = (lo, hi) allowed measured-minus-nominal offsets, checked in the mock."""
    if not text:
        if not allow_default:
            raise ValueError('Enter the measured pelvis-to-near-edge distance')
        return nominal, y, yaw
    parts = text.split()
    if len(parts) > 3:
        raise ValueError('Expected: near_m [y_m [yaw_rad]]')
    try:
        values = [float(v) for v in parts]
    except ValueError as exc:
        raise ValueError('Expected numbers: near_m [y_m [yaw_rad]]') from exc
    near = finite_number(values[0], 'near distance', True)
    lo, hi = window
    if not lo - 1e-9 <= near - nominal <= hi + 1e-9:
        raise ValueError(f'{near:.3f} m is outside the validated stop window '
                         f'{nominal+lo:.3f}..{nominal+hi:.3f} m; adjust the walk and measure again')
    if len(values) > 1:
        y = finite_number(values[1], 'table y')
    if len(values) > 2:
        yaw = finite_number(values[2], 'table yaw')
    if abs(yaw) > .35:
        raise ValueError('Table yaw above 0.35 rad; re-align the robot')
    return near, y, yaw


def correction_distance(text, nominal):
    """Measured-minus-nominal distance from an operator entry, or None if not a plausible number."""
    try:
        value = float(text.split()[0])
    except (ValueError, IndexError):
        return None
    if not math.isfinite(value) or abs(value - nominal) > .30:
        return None
    return round(value - nominal, 4)


def bend_through(trajectory, middle):
    """Bend a straight joint-space motion so that it passes through the joints `middle` halfway.
    Start, end and timing stay as they are. False (nothing changed) if the motion is not straight."""
    import numpy as np
    names, points = list(trajectory.joint_names), trajectory.points
    first, last = np.array(points[0].positions), np.array(points[-1].positions)
    delta = last - first
    length2 = float(delta @ delta)
    if length2 < 1e-4:
        return False
    share = [float((np.array(p.positions) - first) @ delta) / length2 for p in points]
    if max(np.abs(np.array(p.positions) - first - u * delta).max() for p, u in zip(points, share)) > .005:
        return False
    bump = np.array([middle.get(n, (a + b) / 2) - (a + b) / 2 for n, a, b in zip(names, first, last)])
    for p, u in zip(points, share):
        speed = float(np.array(p.velocities) @ delta) / length2 if p.velocities else 0.
        gain = float(np.array(p.accelerations) @ delta) / length2 if p.accelerations else 0.
        p.positions = (np.array(p.positions) + 4 * u * (1 - u) * bump).tolist()
        if p.velocities:
            p.velocities = (np.array(p.velocities) + 4 * (1 - 2 * u) * speed * bump).tolist()
        if p.accelerations:
            p.accelerations = (np.array(p.accelerations) + (4 * (1 - 2 * u) * gain - 8 * speed ** 2) * bump).tolist()
    return True


MOVE_TABLE = {
    'SPREAD': '机をロボットの方へ寄せてください。目安は腰の中心から机の縁まで 15〜20 cm。ロボットに当てないこと。',
    'BACK': '机をロボットから離してください。腰の中心から机の縁まで 70 cm 以上。上げた手に当てないこと。',
}


def table_notice(seq, label):
    """--no-walk: the operator moves the table instead of the robot walking. '' where there is nothing to move."""
    if not seq.get('no_walk') or seq.get('no_cloth') or label not in MOVE_TABLE:
        return ''
    return (f'\n*** 机を動かす所です ***\n    {MOVE_TABLE[label]}\n'
            '    プログラムは机の動きを見ていません。動かし終わって、人が離れてから go を打ってください。'
            '（机を使わない練習なら、そのまま go）')


class WalkSession:
    """One ROS session: plan, review, execute and check stationary arm stages."""

    def __init__(self, cfg, node, opt, execute, log_dir=None):
        from moveit_msgs.srv import GetStateValidity
        self.cfg, self.node, self.opt, self.execute = cfg, node, opt, execute
        self.mode = cfg.get('walk_scene')
        self.check = execution_check(opt)
        self.no_cloth = bool((cfg.get('sequence') or {}).get('no_cloth'))
        self.loose = bool((cfg.get('sequence') or {}).get('loose'))
        if self.loose:         # --close: GEAR Sonic was seen to stop 5 cm short
            self.check = loose_check(self.check, opt)
        self.client = node.create_client(GetStateValidity, '/check_state_validity')
        if not self.client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('State validity unavailable')
        self.solve = walk_solver(cfg, opt)
        self.reviewed = []
        self.records = []
        self.log_dir = Path(log_dir) if log_dir else None
        from table_camera import make_table_reader
        self.table_reader = make_table_reader(node, cfg, execute)  # None except on hardware
        self.table_estimated = False  # table distance calculated, not yet measured
        self.holding = None  # cloth in the hands: True / False / None (unknown)

    def valid(self, sample):
        from moveit_msgs.srv import GetStateValidity
        request = GetStateValidity.Request()
        request.robot_state = sample
        response = self.node.wait(self.client.call_async(request), 5., 'Whole body check')
        if not response.valid:
            contacts = [(c.contact_body_1, c.contact_body_2) for c in response.contacts[:5]]
            raise ValueError(f'Invalid whole-body state {contacts}')

    def spin(self, seconds):
        import time
        import rclpy
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if self.execute and typed_safe():
                raise SafeRequested()

    def record(self, **row):
        row.setdefault('near_m', self.cfg['measured_table']['near_edge_distance_m'])
        self.records.append(row)
        print('RECORD', json.dumps(row), flush=True)
        if self.log_dir:
            (self.log_dir / 'sequence.json').write_text(json.dumps(self.records, indent=2))

    def require_scene(self, message):
        after = self.node.scene_snapshot()
        if self.node.scene_before != after:
            before_data, after_data = json.loads(self.node.scene_before), json.loads(after)
            changed = [key for key in before_data if before_data[key] != after_data.get(key)]
            raise RuntimeError(f'{message}: {changed}')

    def start_from_here(self, plan, limit=.03):
        """Execute the confirmed path with its first point moved to the present posture (the robot sways a little
        while the operator reads). Further than limit from the plan: MoveIt refuses as before."""
        import copy
        plan = copy.deepcopy(plan)
        traj = plan.planned_trajectory.joint_trajectory
        first = traj.points[0]
        now = joint_values(self.fresh()[0])
        here = [now.get(name, value) for name, value in zip(traj.joint_names, first.positions)]
        if max(abs(a - b) for a, b in zip(here, first.positions)) <= limit:
            first.positions = here
        self.node.execute_plan(plan)

    def refused_before_moving(self, exc, start, limit=.05):
        """True only for a refusal at the start with every arm and waist joint still where the plan began."""
        from g1_spread_cloth import ARMS, WAIST
        if not ('MoveIt code=-4' in str(exc) or 'Robot moved since planning' in str(exc)):
            return False
        self.spin(.5)
        planned, now = joint_values(start), joint_values(self.fresh()[0])
        return max(abs(now[k] - planned[k]) for k in ARMS + WAIST) <= limit

    def stage(self, name, state, waist, joints=None, goals=None, label=None, retries=5):
        """Plan one arm stage from state. Returns the new (state, waist)."""
        from g1_plan_approach import chained_start
        from g1_spread_cloth import execute_reviewed_segments
        node, cfg = self.node, self.cfg
        label = label or name
        node.scene_before = node.scene_snapshot()
        self.valid(state)
        start_xyz = node.fk(state)
        if joints is None:
            target = stationary_target(self.opt, name, cfg['measured_table']['near_edge_distance_m'])
            joints, goals = self.solve(joint_values(state), target)
        if self.no_cloth:
            goals = None       # nothing between the hands: no straight line or spacing to keep, collisions only
        attempts = int(self.opt.get('planning_attempts', 1))
        if label == 'PREPARE' or self.loose:     # empty hands, perhaps hanging beside the table's edge: a path is harder to find
            attempts *= 4
        for attempt in range(1, attempts + 1):
            # OMPL is stochastic: a rejected path is discarded and planned again.
            # Nothing is executed until a path passes every check.
            try:
                result, row = self.plan_checked(label, state, waist, joints, goals, start_xyz)
                break
            except (ValueError, RuntimeError) as exc:
                if attempt == attempts or 'scene' in str(exc).lower():
                    raise
                print(f'{label}: plan attempt {attempt}/{attempts} rejected ({exc}); replanning', flush=True)
                self.require_scene('Planning scene changed')
        self.require_scene('Planning scene changed')
        predicted = chained_start(result)
        self.last_planned = predicted  # validated endpoint, used for the return path
        expected, expected_q = node.fk(predicted, True)
        if not self.execute:
            self.reviewed.append(result)
            node.publish(label, self.reviewed)
            self.record(**row, executed=False, grasp_pelvis_m=expected)
            return predicted, waist
        node.notice = table_notice(cfg.get('sequence') or {}, label)      # shown right above the question
        try:
            execute_reviewed_segments(label, [result], node.publish, node.confirm,
                                      node.revalidate, self.start_from_here if self.loose else node.execute_plan,
                                      self.execute)
        except (ValueError, RuntimeError) as exc:
            # The standing robot sways: MoveIt refuses (code -4) when a joint is 0.01 rad off the planned start.
            if retries <= 0 or not self.refused_before_moving(exc, state):
                raise
            print(f'{label}: NOT started, the robot swayed since planning ({exc}). Planning again from the present '
                  'posture; type go soon after it is shown.', flush=True)
            state, waist = self.fresh()
            return self.stage(name, state, waist, joints=joints, goals=goals, label=label, retries=retries - 1)
        hold = self.opt['finish_s'] if name == 'BACK' or name == 'SPREAD' and not self.no_cloth else .25
        state, waist, errors = self.settle(predicted, expected, expected_q, hold,
                                           start_xyz if self.loose and name == 'SPREAD' else None,
                                           self.loose and name == 'BACK')
        self.record(**row, executed=True, **errors)
        return state, waist

    def plan_checked(self, label, state, waist, joints, goals, start_xyz):
        from g1_spread_cloth import check_plan_result, plan_return, sampled_states, stretch_trajectory
        from cloth_reach_checks import check_trajectory
        cfg, node = self.cfg, self.node
        result = plan_return(cfg, cfg['initial_target'], state, waist, joints, node.plan_one,
                             lambda *_: None, stage=label)
        stretch_trajectory(result, self.opt['time_stretch'])
        if self.loose and goals is not None:
            self.keep_hands_in_line(result, state, start_xyz, goals)
        check_plan_result(cfg, state, waist, result)
        row = {'name': label, 'duration_s': check_trajectory(result.planned_trajectory.joint_trajectory)}
        if goals is None:
            for sample in sampled_states(result, cfg['path_check']['max_joint_step_rad']):
                self.valid(sample)
        elif self.loose:
            # The hands start some cm off, so no straight line. The cloth hangs loose and errors
            # are unavoidable: allow some cm more than its width, but not hands that swing far apart.
            limit = max(cfg['measured_table']['cloth_width_m'], math.dist(*start_xyz.values())) + self.check['spacing_margin_m']
            spacing = []
            for sample in sampled_states(result, cfg['path_check']['max_joint_step_rad']):
                self.valid(sample)
                spacing.append(math.dist(*node.fk(sample).values()))
            if max(spacing) > limit:
                raise ValueError(f'Hands {max(spacing):.3f} m apart, the cloth allows {limit:.3f} m')
            row.update(spacing_m=[min(spacing), max(spacing)])
        else:
            deviation, spacing = verify_walk_path(cfg, node, result, start_xyz, goals, self.valid)
            row.update(max_deviation_m=deviation, spacing_m=[min(spacing), max(spacing)])
            print(f'{label} max deviation {deviation:.5f} m, spacing {min(spacing):.5f}..{max(spacing):.5f} m',
                  flush=True)
        return result, row

    def keep_hands_in_line(self, result, state, start_xyz, goals):
        """A straight joint-space motion swings the hands outward on the way: 58.5 cm apart from 56 cm at the start,
        so every plan was refused (robot, 2026-12-22). Lead it through the middle of the straight hand path instead.
        The bent path goes through all the checks that follow."""
        from g1_spread_cloth import ARMS
        traj = result.planned_trajectory.joint_trajectory
        start = joint_values(state)
        halfway = {**start, **{n: (a + b) / 2 for n, a, b in
                               zip(traj.joint_names, traj.points[0].positions, traj.points[-1].positions)}}
        points = {side: [(a + b) / 2 for a, b in zip(start_xyz[side], goals[side])] for side in goals}
        try:
            joints, _ = self.solve(halfway, [None, None, halfway['waist_pitch_joint']], points=points)
        except ValueError:
            return
        bend_through(traj, {n: joints[n] for n in ARMS})

    def fresh(self):
        self.node.joints.clear()
        state, waist = self.node.initial()
        self.valid(state)
        return state, waist

    def settle(self, predicted, expected, expected_q, hold, reach_from=None, anywhere=False):
        """Simulation: strict joint and FK endpoint. Hardware: wrist poses with a settle window."""
        import time
        from g1_spread_cloth import ARMS, WAIST, PELVIS
        cfg, c = self.cfg, self.check
        hardware = self.execute == 'hardware'
        ref = joint_values(predicted)
        self.spin(hold)
        deadline = time.monotonic() + (c['settle_timeout_s'] if hardware else 0.)
        while True:
            state, waist = self.fresh()
            self.require_scene('Scene changed during execution; stop')
            actual = joint_values(state)
            if abs(actual[PELVIS] - ref[PELVIS]) > cfg['planning']['pelvis_height']['tolerance']:
                raise ValueError('Pelvis changed during execution')
            xyz, q = self.node.fk(state, True)
            errors = {'joint_error_rad': max(abs(actual[k]-ref[k]) for k in ARMS+WAIST),
                      'grasp_error_m': max(math.dist(xyz[s], expected[s]) for s in xyz),
                      'wrist_angle_error_rad': max(angle_between(q[s], expected_q[s]) for s in q)}
            if hardware:
                near_enough = errors['grasp_error_m'] <= c['position_tolerance_m'] or (
                    reach_from is not None and
                    reached_far_enough(reach_from, expected, xyz, c['reach_ratio'], c['position_tolerance_m']))
                ok = near_enough and errors['wrist_angle_error_rad'] <= c['orientation_tolerance_rad']
                if anywhere and not ok:
                    # BACK: GEAR Sonic does not bring raised hands this close to the body (13 cm off, 2026-12-22).
                    # Nothing depends on it: the safe pose starts from, and is checked from, the real posture.
                    print(f'Hands ended {errors["grasp_error_m"]:.3f} m off; going on to the safe pose from here.', flush=True)
                    ok = True
            else:
                ok = (errors['joint_error_rad'] <= .03 and
                      errors['grasp_error_m'] <= cfg['planning']['position_tolerance'])
            if ok:
                print('Endpoint verified ' + ', '.join(f'{k} {v:.4f}' for k, v in errors.items()), flush=True)
                self.show('status', getattr(self.node, 'stage', ''), 'DONE', f'grasp error {errors["grasp_error_m"]:.3f} m')
                return state, waist, errors
            if time.monotonic() >= deadline:
                raise ValueError(f'Endpoint mismatch {errors}; check the actual posture before replanning')
            self.spin(.2)

    def set_table(self, near, y, yaw, confirm=None):
        t = self.cfg['measured_table']
        before = t['near_edge_distance_m'], t['table_center_y_m'], t.get('yaw_rad', 0.)
        set_table_pose(self.cfg, near, y, yaw)
        if 'stand_box' in self.cfg:   # --fetch: the stand stands still relative to the table
            from fetch_cloth import carried, table_pose
            self.cfg['stand_box'] = carried(self.cfg['stand_box'], before, table_pose(self.cfg['measured_table']))
        self.sync_world(confirm)

    def place_world(self, pose, confirm=None):
        """Table (x, y, yaw) anywhere around the robot, with the stand; set_table is for facing it."""
        from fetch_cloth import carried, table_pose
        t = self.cfg['measured_table']
        if 'stand_box' in self.cfg:
            self.cfg['stand_box'] = carried(self.cfg['stand_box'], table_pose(t), pose)
        t['near_edge_distance_m'], t['table_center_y_m'], t['yaw_rad'] = pose
        self.sync_world(confirm)

    def sync_world(self, confirm=None):
        from g1_spread_scene import sync_scene
        self.cfg['verified_objects'] = sync_scene(self.node, self.cfg, self.opt, self.mode,
                                                 confirm or self.node.confirm, quiet=confirm is not None)

    def sweep(self, state, start, end):
        """Geometric body movement: whole-body validity along the walk, before walking."""
        t = self.cfg['measured_table']
        y, yaw = t['table_center_y_m'], t.get('yaw_rad', 0.)
        count = max(1, math.ceil(abs(start - end) / self.opt['walk_sample_m']))
        approved = []

        def once(prompt):
            if not approved:
                approved.append(self.node.confirm(prompt.replace('UPDATE', 'SWEEP')))
            return approved[0]
        for i in range(1, count + 1):
            self.set_table(round(start + (end - start) * i / count, 9), y, yaw, once)
            self.valid(state)
        print(f'Walk sweep {start:.3f} -> {end:.3f} m: {count} samples valid', flush=True)

    def show(self, method, *args):
        """Display only: never raises, does nothing without an IntentDisplay on the node."""
        try:
            intent = getattr(self.node, 'intent', None)
            if intent is not None: getattr(intent, method)(*args)
        except Exception: pass

    def show_walk(self, step, near, nominal, window):
        try:
            # Display label only: the walk confirmation that follows shows this stage, not the last arm stage.
            self.node.stage = step['name']
            t = self.cfg['measured_table']
            self.show('walk', step['name'], near - nominal, near, nominal, window,
                      max(t['table_front_width_m'], t['table_rear_width_m']) / 2, -t['pelvis_height_m'])
            self.show('status', step['name'], 'WALKING',
                      f'{abs(near - nominal):.3f} m {"forward" if near > nominal else "BACKWARD"}, '
                      f'near edge -> {nominal:.3f} m (allowed {nominal+window[0]:.3f}..{nominal+window[1]:.3f})')
        except Exception: pass

    def script_walk(self, label, distance):
        """Confirmed open-loop /cmd_vel walk (g1_base_walk). Hardware needs a GEAR Sonic subscriber."""
        from g1_base_walk import BaseWalker
        b = self.opt['base_walk']
        if not hasattr(self, 'walker'):
            self.walker = BaseWalker(self.node, b.get('topic', '/cmd_vel'))
        if not self.node.confirm(f'WALK {label} {distance:.3f} m'):
            raise RuntimeError(f'Walk {label} cancelled')
        self.walker.walk(distance, b['speed_m_s'], b['max_speed_m_s'],
                         require_subscriber=self.execute == 'hardware', settle_s=b['settle_s'])
        self.record(name=label, commanded_walk_m=distance, speed_m_s=b['speed_m_s'])

    def script_turn(self, label, angle, speed):
        """Confirmed open-loop turn on the spot, positive = left."""
        from g1_base_walk import BaseWalker
        b = self.opt['base_walk']
        if not hasattr(self, 'walker'):
            self.walker = BaseWalker(self.node, b.get('topic', '/cmd_vel'))
        if not self.node.confirm(f'TURN {label} {math.degrees(angle):+.0f} deg'):
            raise RuntimeError(f'Turn {label} cancelled')
        self.walker.turn(angle, speed, require_subscriber=self.execute == 'hardware', settle_s=b['settle_s'])
        self.record(name=label, commanded_turn_rad=round(angle, 4), speed_rad_s=speed)

    def script_sidestep(self, label, distance):
        """Confirmed open-loop walk sideways, positive = left."""
        from g1_base_walk import BaseWalker
        b = self.opt['base_walk']
        if not hasattr(self, 'walker'):
            self.walker = BaseWalker(self.node, b.get('topic', '/cmd_vel'))
        if not self.node.confirm(f'SIDESTEP {label} {"left" if distance > 0 else "right"} {abs(distance):.3f} m'):
            raise RuntimeError(f'Sidestep {label} cancelled')
        self.walker.sidestep(distance, b['speed_m_s'], b['max_speed_m_s'],
                             require_subscriber=self.execute == 'hardware', settle_s=b['settle_s'])
        self.record(name=label, commanded_sidestep_m=distance, speed_m_s=b['speed_m_s'])

    def walk_by_checkpoint(self, step, near, nominal, stop):
        """Script walk in two parts: stop where the camera still sees the table's far edge, measure,
        walk the rest. Without a usable estimate the rest is the commanded distance. Returns whether
        the distance at the checkpoint was measured (camera or operator)."""
        from table_camera import rest_distance
        name, t = step['name'], self.cfg['measured_table']
        self.script_walk(name, near - stop)
        seen = self.table_reader.latest(stop)
        print(f'Camera at the {name} checkpoint: {seen["text"]} / dead-reckoned {stop:.3f} m', flush=True)
        used, rest = 'camera' if seen['offer'] else 'dead_reckoned', rest_distance(seen, stop, nominal)
        if seen['near_m'] is not None and not seen['offer']:
            # The camera sees a table but not reliably, or far from where it should be: ask.
            while True:
                text = ask(self.node, f'Measured pelvis X of the near-edge midpoint at the checkpoint '
                                      f'(Enter = dead-reckoned {stop:.3f}):')
                try:
                    here, _, _ = parse_table_input(text, stop, t['table_center_y_m'], t.get('yaw_rad', 0.),
                                                   True, (-.20, .20))
                    break
                except ValueError as exc:
                    print('Rejected:', exc, flush=True)
            used, rest = 'operator' if text else 'dead_reckoned', round(here - nominal, 4)
        self.record(name=name + '_CHECKPOINT', near_source=used, camera_near_m=seen['near_m'],
                    dead_reckoned_near_m=stop, rest_m=rest)
        print(f'Remaining {name} walk: {rest:.3f} m ({used}; commanded {stop - nominal:.3f} m)', flush=True)
        self.script_walk(name + ' REST', rest)
        return used != 'dead_reckoned'

    def check_after_lower(self, state):
        """The table is visible again after LOWER. DRAW starts from its distance, so an ESTIMATE from
        APPROACH must be replaced by a measurement here, and an entered value must agree with the camera."""
        from table_camera import LOWER_TOLERANCE_M, confirm_repeat
        if self.table_reader is None:
            return
        t, estimated = self.cfg['measured_table'], self.table_estimated
        near, y, yaw = t['near_edge_distance_m'], t['table_center_y_m'], t.get('yaw_rad', 0.)
        seen = self.table_reader.latest(near)
        what = 'estimated' if estimated else 'entered'
        print(f'Camera after LOWER: {seen["text"]} / {what} after APPROACH {near:.3f} m', flush=True)
        agrees = seen['near_m'] is None or abs(seen['near_m'] - near) <= LOWER_TOLERANCE_M
        near_new, source = near, 'kept'
        if estimated or not agrees:
            if not agrees:
                print(f'WARNING: the camera sees the table {seen["near_m"] - near:+.3f} m from the {what} distance.',
                      flush=True)
            choices = [f'cam uses {seen["near_m"]:.3f}'] if seen['offer'] else []
            choices.append('type a tape-measured near_m')
            if not estimated:
                choices.append(f'keep uses {near:.3f}')
            while True:
                text = ask(self.node, f'Table distance before DRAW: {", ".join(choices)} (Enter stops):')
                if not text:
                    raise RuntimeError('Table distance not confirmed after LOWER; stopped before DRAW')
                if text == 'CONTINUE DRAW' and not estimated:
                    break
                try:
                    source = 'operator'
                    if text == 'CAMERA' and seen['offer']:
                        text, source = f'{confirm_repeat(self.table_reader, seen, near):.3f}', 'camera'
                    near_new, y, yaw = parse_table_input(text, near, y, yaw, False, (-.10, .10))
                    break
                except ValueError as exc:
                    print('Rejected:', exc, flush=True)
            if near_new != near:
                self.set_table(near_new, y, yaw)
                self.valid(state)
        self.table_estimated = False
        self.record(name='LOWER_TABLE_CHECK', near_source=source, camera_near_m=seen['near_m'],
                    usable=seen['offer'], near_before_m=near)

    def remeasure_table(self, state, required=False):
        """After approaching the cloth, before holding it: the walks only shifted the table by the
        commanded distance. The operator may replace that by the camera's or a tape's value.
        required (--fetch, after two open-loop turns): on hardware the prediction alone is not enough."""
        from table_camera import confirm_repeat
        if self.table_reader is None:
            if not (required and self.execute):
                return
        t = self.cfg['measured_table']
        near, y, yaw = t['near_edge_distance_m'], t['table_center_y_m'], t.get('yaw_rad', 0.)
        seen = (self.table_reader.latest(near) if self.table_reader else
                {'near_m': None, 'offer': False, 'text': 'no camera'})
        print(f'Camera, spread table after the approach: {seen["text"]} / dead-reckoned {near:.3f} m', flush=True)
        if not seen['offer'] and not required:
            return
        keep = not required or self.execute != 'hardware'
        # With both sides of the table seen, 'cam' takes its whole pose, not only the distance.
        whole = seen['offer'] and seen.get('centre_y_m') is not None
        choices = [f'Enter keeps {near:.3f}'] if keep else []
        if seen['offer']:
            pose = f', middle {seen["centre_y_m"]:+.3f}, {math.degrees(seen["yaw_rad"]):+.1f} deg' if whole else ''
            choices.append(f'cam uses {seen["near_m"]:.3f}{pose}')
        limit = .30 if required else .15
        while True:
            text = ask(self.node, f'Spread table distance: {", ".join(choices + ["or type a measured near_m [y_m [yaw_rad]]"])}:')
            try:
                source = 'camera' if text == 'CAMERA' and seen['offer'] else 'operator' if text else 'dead_reckoned'
                if source == 'camera':
                    text = f'{confirm_repeat(self.table_reader, seen, near):.3f}'
                    if whole:
                        text += f' {seen["centre_y_m"]:.4f} {seen["yaw_rad"]:.4f}'
                near_new, y, yaw = parse_table_input(text, near, y, yaw, keep, (-limit, limit))
                break
            except ValueError as exc:
                print('Rejected:', exc, flush=True)
        if source != 'dead_reckoned':
            self.set_table(near_new, y, yaw)
            self.valid(state)
        self.record(name='SPREAD_TABLE', near_source=source, camera_near_m=seen['near_m'],
                    dead_reckoned_near_m=near)

    def walk(self, step, state, waist, nominal_input=False, nominal=None):
        from g1_spread_cloth import PELVIS
        from table_camera import checkpoint, confirm_repeat
        node, cfg, c = self.node, self.cfg, self.check
        t = cfg['measured_table']
        near = t['near_edge_distance_m']
        if nominal is None:
            nominal = planned_near(self.opt, step['name'])
        window = stop_window(step)
        y, yaw = t['table_center_y_m'], t.get('yaw_rad', 0.)
        before = node.fk(state)
        pelvis = joint_values(state)[PELVIS]
        forward = near > nominal
        # Whole-body sweep up to the stop nearest to (forward) or farthest from (backward) the table.
        self.sweep(state, near, nominal + (window[0] if forward else window[1]))
        hardware_walk = self.execute == 'hardware'
        script_walk = self.execute and self.cfg.get('sequence', {}).get('walk') == 'script'
        reader, seen, source, estimate = None, None, None, False
        self.show_walk(step, near, nominal, window)
        if script_walk:
            print(f'=== WALK {step["name"]} by script: {abs(near - nominal):.3f} m '
                  f'{"forward" if forward else "BACKWARD"} on /cmd_vel (open loop) until the near edge is '
                  f'{nominal:.3f} m ahead of the pelvis (allowed {nominal+window[0]:.3f}..'
                  f'{nominal+window[1]:.3f} m). ===', flush=True)
            reader = self.table_reader
            stop = checkpoint(step, near, nominal) if reader else None
            if stop is None:
                self.script_walk(step['name'], near - nominal)
            else:
                estimate = self.walk_by_checkpoint(step, near, nominal, stop)
        elif self.execute:
            print(f'=== WALK {step["name"]}: {"advance" if near > nominal else "walk BACKWARD"} about '
                  f'{abs(near - nominal):.3f} m with GEAR Sonic /cmd_vel '
                  f'(separate terminal) until the near edge is {nominal:.3f} m ahead of the pelvis '
                  f'(allowed {nominal+window[0]:.3f}..{nominal+window[1]:.3f} m). Keep the hands still. '
                  f'Stop and wait until the robot is steady. ===', flush=True)
        while True:
            offer = ''
            if nominal_input:
                text = ''
            else:
                if reader:
                    seen = reader.latest(nominal)
                    print(f'Camera: {seen["text"]} / dead-reckoned {nominal:.3f} m', flush=True)
                    if seen['offer']:
                        offer = f', or cam to use {seen["near_m"]:.3f}'
                    elif estimate and seen['near_m'] is None:
                        # The held cloth hides the table here. Only a short walk since the checkpoint is
                        # unmeasured, and check_after_lower replaces this value before DRAW.
                        offer = f', or est to use {nominal:.3f} (measured again after LOWER)'
                text = ask(node, f'Measured pelvis X of the near-edge midpoint after {step["name"]} '
                                 f'[near_m [y_m [yaw_rad]]], nominal {nominal:.3f}'
                                 + ('' if hardware_walk else ', Enter = nominal') + offer + ':')
            source = 'operator' if text else 'nominal'
            if text == 'ESTIMATE' and 'est to use' in offer:
                text, source = f'{nominal:.4f}', 'estimate'
            if reader and seen['offer'] and text == 'CAMERA':
                try:
                    text, source = f'{confirm_repeat(reader, seen, nominal):.3f}', 'camera'
                except ValueError as exc:
                    print('Rejected:', exc, flush=True)
                    continue
            try:
                near_new, y_new, yaw_new = parse_table_input(text, nominal, y, yaw, not hardware_walk, window)
                break
            except ValueError as exc:
                if nominal_input:
                    raise
                print('Rejected:', exc, flush=True)
                correction = correction_distance(text, nominal)
                if script_walk and correction is not None:
                    # Outside the window: walk the remaining difference, then measure again.
                    self.script_walk(step['name'] + ' CORRECTION', correction)
        self.table_estimated = source == 'estimate'
        self.set_table(near_new, y_new, yaw_new)
        self.show('clear', 'intent/walk')
        node.scene_before = node.scene_snapshot()
        if self.execute:
            state, waist = self.fresh()
            if abs(joint_values(state)[PELVIS] - pelvis) > cfg['planning']['pelvis_height']['tolerance']:
                raise ValueError('Pelvis height changed while walking')
            moved = max(math.dist(a, b) for a, b in zip(node.fk(state).values(), before.values()))
            limit = c['walk_hold_tolerance_m'] if self.execute == 'hardware' else cfg['planning']['position_tolerance']
            if moved > limit:
                raise ValueError(f'Grasp moved {moved:.4f} m relative to pelvis while walking')
        else:
            moved = 0.
            self.valid(state)
        self.record(name=step['name'], near_nominal_m=nominal, near_m=near_new,
                    table_y_m=y_new, table_yaw_rad=yaw_new, grasp_hold_error_m=moved,
                    near_source=source, camera_near_m=seen['near_m'] if seen else None,
                    dead_reckoned_near_m=nominal)
        return state, waist


def run_walk_stages(cfg, node, state, waist, opt, stage, execute, return_pose):
    if stage == 'SEQUENCE':
        return run_sequence(cfg, node, state, waist, opt, execute)
    session = WalkSession(cfg, node, opt, execute)
    names = SPREAD_STAGES if stage == 'SPREAD_ALL' else (stage,)
    for name in names:
        if name == 'RETURN':
            if execute and not node.confirm('CLOTH REMOVED'):
                raise RuntimeError('Cloth removal not confirmed; return cancelled')
            state, waist = session.stage(name, state, waist, joints=return_pose)
        else:
            state, waist = session.stage(name, state, waist)


def history_entry(node, label, state):
    from g1_spread_cloth import ARMS, WAIST
    values = joint_values(state)
    return {'label': label, 'positions': {k: values[k] for k in ARMS + WAIST}, 'grasp_pelvis_m': node.fk(state)}


def run_return(session, state, waist, history):
    """Retrace the executed stage endpoints backwards, ending at the saved start pose."""
    node = session.node
    if len(history) < 2:
        raise ValueError('Nothing to return from')
    if session.execute and not node.confirm('CLOTH REMOVED'):
        raise RuntimeError('Cloth removal not confirmed; return cancelled')
    for i, item in enumerate(reversed(history[:-1]), 1):
        if i == len(history) - 1:
            from cloth_pick_stages import close_before_lowering
            state, waist = close_before_lowering(session, state, waist)
        state, waist = session.stage('RETURN', state, waist, joints=item['positions'],
                                     goals=None if history[-i].get('free') else item['grasp_pelvis_m'],
                                     label=f'RETURN_{i}')
    return state, waist


def run_retreat(session, state, waist):
    """After SPREAD: confirm open hands, raise straight up, walk back clear of the table.
    The hands and safety.py are operated outside this script."""
    node, opt, cfg = session.node, session.opt, session.cfg
    r = opt.get('return')
    if not isinstance(r, dict):
        raise ValueError('Walk config requires a return section')
    raise_m = finite_number(r.get('raise_m'), 'return.raise_m', True)
    if raise_m > .25:
        raise ValueError('return.raise_m above 0.25 m')
    step = r['walk_back']
    back = finite_number(step.get('back_to_m'), 'return.walk_back.back_to_m', True)
    window = stop_window(step)
    seq = cfg.get('sequence', {})
    if session.execute and seq.get('handover') and seq.get('grasp_mode') == 'hands' and not seq.get('no_cloth'):
        from cloth_pick_stages import release_cloth
        node.stage = 'RELEASE'
        release_cloth(session)       # open -> both hands open here
        state, waist = session.fresh()
    elif session.execute and not seq.get('no_cloth'):
        if cfg.get('sequence', {}).get('grasp_mode') == 'attached':
            print('=== RELEASE: detach the cloth from both hands. '
                  'The cloth must lie free on the table. ===', flush=True)
        else:
            print('=== RELEASE: open both hands in a separate terminal, e.g. '
                  'python3 motion/g1_hand_control.py --hand left --action open --execute (and --hand right). '
                  'The cloth must lie free on the table. ===', flush=True)
        node.stage = 'RELEASE'
        if not node.confirm('HANDS OPEN'):
            raise RuntimeError('Hand release not confirmed; stopped holding the cloth')
        session.holding = False
    near = cfg['measured_table']['near_edge_distance_m']
    target = stationary_target(opt, 'SPREAD', near)
    target[1] += raise_m
    joints, goals = session.solve(joint_values(state), target)
    if cfg.get('sequence', {}).get('loose'):
        goals = None       # the cloth is off the hands: collisions only
    state, waist = session.stage('RAISE', state, waist, joints=joints, goals=goals)
    if cfg['sequence'].get('no_walk'):
        # The feet stay: draw the raised hands back over the cloth to where they held it.
        from cloth_pick_stages import lift_points
        target = stationary_target(opt, 'PREPARE', opt['initial_near_m'])
        # Further back and higher, so that the straight move down to the safe pose clears the table.
        points = {side: [x - .08, y, z + .13] for side, (x, y, z) in lift_points(session, 'PREPARE').items()}
        joints, _ = session.solve(joint_values(state), target, points=points)
        state, waist = session.stage('BACK', state, waist, joints=joints)      # no cloth: collisions only
        print('RETREAT complete. Hands are raised in front of the robot; it has not walked.', flush=True)
        return state, waist
    hands_x = max(xyz[0] for xyz in node.fk(state).values())
    if back + window[0] < hands_x + .05:
        raise ValueError(f'return.walk_back.back_to_m {back:.3f} m (window {window}) leaves the hands '
                         f'(pelvis X {hands_x:.3f} m) less than 5 cm behind the table near edge')
    state, waist = session.walk(step, state, waist, cfg['sequence'].get('nominal_walk', False), nominal=back)
    print('RETREAT complete. Hands are raised and clear of the table.', flush=True)
    return state, waist


def run_safe_pose_now(session, config='config/safe_pose.yaml'):
    """safe typed by the operator: no table question; the operator looks and types safe once more.
    The table of the Planning Scene may be gone or elsewhere, so it is reported but does not refuse."""
    from g1_safe_pose import SafePose, load_safe_pose
    safe = SafePose(session.node, load_safe_pose(config), session.execute,
                    lambda: joint_values(session.node.initial()[0]))
    safe.run(session.node.confirm, full_state=joint_values(session.node.initial()[0]),
             operator_clears=(session.cfg['measured_table']['id'], 'spread_assumed_legs'))
    session.record(name='SAFE_POSE', executed=True)


def run_safe_pose(session, state, config='config/safe_pose.yaml'):
    """safety.py port: close hands, then a straight joint move to safe pose 0.
    Plan only: collision-check that path at the walked-back table position."""
    from g1_safe_pose import SafePose, load_safe_pose
    mode = session.execute or session.mode
    safe = SafePose(session.node, load_safe_pose(config), mode, lambda: joint_values(session.fresh()[0]))
    if not session.execute:
        current = joint_values(state)
        checked = safe.check_path(current, current)
        if checked is None:
            raise RuntimeError('Safe pose path check needs /check_state_validity')
        print(f'SAFE POSE (plan only): straight joint path collision-free ({checked} samples) '
              f'via {safe.controller}', flush=True)
        session.record(name='SAFE_POSE', executed=False, checked_samples=checked)
        return
    safe.run(session.node.confirm, full_state=joint_values(session.fresh()[0]))
    session.record(name='SAFE_POSE', executed=True)


def run_sequence(cfg, node, state, waist, opt, execute):
    import time
    seq = cfg['sequence']
    log_dir = Path(seq['log_dir'])
    session = WalkSession(cfg, node, opt, execute, log_dir)
    t = cfg['measured_table']
    initial_table = (t['near_edge_distance_m'], t['table_center_y_m'], t.get('yaw_rad', 0.))
    if seq.get('return_from'):
        history = json.loads(Path(seq['return_from']).read_text())
        current = node.fk(state)
        error = max(math.dist(current[s], history[-1]['grasp_pelvis_m'][s]) for s in current)
        if error > session.check['walk_hold_tolerance_m']:
            raise ValueError(f'Current grasp is {error:.3f} m from the last recorded endpoint {history[-1]["label"]}')
        session.record(name='RETURN_FROM', source=seq['return_from'], last=history[-1]['label'], grasp_error_m=error)
        run_return(session, state, waist, history)
        print('RETURN complete', flush=True)
        return
    history = [history_entry(node, 'START', state)]
    stamp = time.time_ns()
    (log_dir / 'start_pose.json').write_text(json.dumps({
        'version': 1, 'group': 'both_arms_with_waist',
        'stamp': {'sec': stamp // 10**9, 'nanosec': stamp % 10**9},
        'positions': history[0]['positions']}, indent=2))
    session.record(name='START', grasp_pelvis_m=history[0]['grasp_pelvis_m'])
    session.holding = seq.get('holding_at_start')

    def remember(name, free=False):
        # free: reached without a cloth and not along a straight line, so RETRACE need not follow one.
        history.append({**history_entry(node, name, session.last_planned), 'free': free})
        (log_dir / 'history.json').write_text(json.dumps(history, indent=2))
    try:
        finished = sequence_steps(session, state, waist, opt, seq, remember)
    except (Exception, KeyboardInterrupt) as exc:
        if not execute:
            raise
        # Fallback: goals are already cancelled and walking stopped; the operator
        # chooses HOLD / RELEASE / RETRACE / SAFE POSE (sequence_recovery.py).
        from sequence_recovery import recover
        # Display only: drop the stale plan and say the run stopped and waits in the terminal menu.
        try: node.clear_planned_path()
        except Exception: pass
        session.show('clear', 'intent/arm')
        session.show('clear', 'intent/walk')
        session.show('status', getattr(node, 'stage', ''), 'ABORTED',
                     f'STOPPED ({type(exc).__name__}) - recovery menu in terminal')
        recover(session, history, exc)
        raise
    if not execute:
        # Plan-only runs leave the robot where it is; put the table back too.
        session.set_table(*initial_table)
        show_whole_plan(session)
    print(finished, flush=True)


def show_whole_plan(session):
    """RViz drops the path when this program ends, long before it has played it: wait for the operator."""
    if not session.reviewed or not sys.stdin.isatty():
        return
    while True:
        session.node.publish('WHOLE PLAN', session.reviewed)
        text = ask(session.node, f'RViz now plays all {len(session.reviewed)} arm steps in a row (walks and the safe pose '
                                 'are not shown). Nothing moves. r = play again, Enter = end:')
        if text.lower() != 'r':
            return


PICK_STOP_MESSAGES = {
    'PICK_DESCEND': 'REACH complete. Both hands are at the cloth; no grasp, lift or walk.',
    'GRASP': 'GRASP complete. The cloth is held on its surface; not lifted.',
    'PICK_LIFT': ('PICK complete. The cloth is lifted and held. Next: the spread phase without '
                  '--pick-from (it starts with PREPARE, holding the cloth), or release + safe pose.'),
}


def sequence_steps(session, state, waist, opt, seq, remember):
    """The ordered stages of one run. Returns the completion message."""
    pick = seq.get('pick')
    if seq.get('align') and session.table_reader and seq.get('walk') == 'script':
        # Hands still empty: the camera sees the whole table.
        from fetch_cloth import align_to_table
        state, waist, moved = align_to_table(session, state, waist, 'ALIGN_TURN', 'ALIGN_SIDE',
                                              ask_again=True)
        session.node.stage = 'TABLE_MEASURE'
        session.remeasure_table(state, required=moved)
    for step in opt['sequence']:
        if 'advance_m' in step:
            state, waist = session.walk(step, state, waist, seq.get('nominal_walk', False))
            continue
        if pick and step['name'] == 'PREPARE':
            # Perceived two-hand pick replaces the fixed PREPARE grasp.
            from cloth_pick_stages import approach_cloth, run_pick
            corners = None
            if pick['config'].get('scoop') and not seq.get('fetch'):      # fetch: after turning to the stand
                from scoop_pick import prepare_hands
                state, waist = prepare_hands(session, state, waist, pick['config'], remember)
            if seq.get('fetch'):
                from fetch_cloth import go_to_cloth
                state, waist, corners = go_to_cloth(session, state, waist, pick['config'], remember)
            elif pick.get('approach'):
                corners = approach_cloth(session, state, pick['config'])
                session.remeasure_table(state)
            state, waist = run_pick(session, state, waist, pick['config'], pick['source'],
                                    pick['stop_after'], remember, corners=corners)
            if pick['stop_after']:
                return PICK_STOP_MESSAGES[pick['stop_after']]
            continue
        if pick and step['name'] == 'LIFT':
            # After a pick the table distance is arbitrary (it is corrected by the
            # APPROACH walk); keep LIFT at its nominal pelvis pose instead of shifting it.
            if not pick['config'].get('scoop'):      # the scooping pick already ends there
                target, points = stationary_target(opt, 'LIFT', opt['initial_near_m']), None
                if seq.get('fetch'):
                    # The table is beside the robot now, and arm targets follow the table: give them directly.
                    from cloth_pick_stages import lift_points
                    points = lift_points(session)
                joints, goals = session.solve(joint_values(state), target, points=points)
                state, waist = session.stage('LIFT', state, waist, joints=joints, goals=goals)
                remember('LIFT')
            if seq.get('fetch'):
                from fetch_cloth import return_to_table
                state, waist = return_to_table(session, state, waist)
            continue
        if session.loose and step['name'] in ('SPREAD_1', 'SPREAD_2', 'SPREAD_3'):
            continue      # one motion to SPREAD: the arms are held out for less time (hot shoulders, 2026-12-22)
        joints = goals = None
        if seq.get('handover') and step['name'] in ('PREPARE', 'LIFT'):
            # Nothing to do with the table yet: always in front of the robot, however far the table is.
            from cloth_pick_stages import lift_points
            target = stationary_target(opt, step['name'], opt['initial_near_m'])
            seed = joint_values(state)
            if step['name'] == 'PREPARE':      # the same elbows whatever the arms did before: later steps depend on it
                from joint_pose import GROUPS
                seed = dict.fromkeys(GROUPS['left_arm'] + GROUPS['right_arm'], 0.)
            joints, goals = session.solve(seed, target, points=lift_points(session, step['name']))
        # Empty hands need not move in a straight line (hanging arms cannot); collisions are still checked.
        empty = session.no_cloth or bool(seq.get('handover')) and step['name'] == 'PREPARE'
        if empty:
            goals = None
        state, waist = session.stage(step['name'], state, waist, joints=joints, goals=goals)
        remember(step['name'], free=empty or session.loose)
        if step['name'] == 'LOWER':
            session.check_after_lower(state)
        if step['name'] == 'PREPARE' and seq.get('handover') and not session.no_cloth:
            # Spread phase on its own: the operator gives the cloth at PREPARE.
            from cloth_pick_stages import grasp_cloth, open_empty_hands
            if seq.get('grasp_mode') == 'hands':      # only now: beside the legs the fingers catch on the knees
                state, waist = open_empty_hands(session, state, waist)
            state, waist = grasp_cloth(session, state, waist, seq['pick_config'], label='HANDOVER')
    print('SPREAD complete. ' + ('Hands (no cloth)' if session.no_cloth else 'Cloth held') + ' at the final pose.', flush=True)
    state, waist = run_retreat(session, state, waist)
    if session.execute and seq.get('no_walk'):
        run_safe_pose_now(session)      # the table may still be close: the operator moves it if the path meets it
    else:
        run_safe_pose(session, state)
    return 'SEQUENCE complete'


SPREAD_STAGES = ('SPREAD_1', 'SPREAD_2', 'SPREAD_3', 'SPREAD')
ARM_STAGES = ('PREPARE', 'LIFT', 'LOWER', *SPREAD_STAGES)


def stationary_target(opt, name, measured_near):
    near = opt['initial_near_m']
    for step in opt['sequence']:
        if 'advance_m' in step:
            near -= step['advance_m']
        elif step['name'] == name:
            target = list(step['target'])
            target[0] += measured_near - near
            return target
    raise ValueError('Select a stationary arm stage')


def load_walk(config, walk, near, y, yaw, mode, execute, controllers=None, fixed_pelvis=False):
    """Shared measured/walk configuration for single stages and the full sequence."""
    from g1_spread_cloth import FIXED_GROUP
    if execute:
        controller = 'gear_sonic_controller' if execute == 'hardware' else 'upper_body_controller'
        if controllers and controllers != [controller]:
            raise ValueError('This mode requires ' + controller)
        controllers = [controller]
    opt = yaml.safe_load(Path(walk or 'config/spread_walk.yaml').read_text())
    spec = yaml.safe_load(Path(config).read_text())
    cfg, _, _ = make_config(spec, yaml.safe_load(Path(spec['source']['waypoint_file']).read_text()))
    set_table_pose(cfg, near, y, yaw or 0.)
    cfg['grasp_offsets'] = opt['offsets']
    for side in ('left','right'):
        rotate_xyzw([0.,0.,0.,1.], opt['offsets'][side])
    finite_number(opt['finish_s'], 'finish_s', True)
    execution_check(opt)
    b = opt.get('base_walk')
    if not isinstance(b, dict):
        raise ValueError('Walk config requires base_walk (speed_m_s, max_speed_m_s, settle_s)')
    from g1_base_walk import walk_plan
    walk_plan(0.1, finite_number(b.get('speed_m_s'), 'base_walk.speed_m_s', True),
              finite_number(b.get('max_speed_m_s'), 'base_walk.max_speed_m_s', True))
    finite_number(b.get('settle_s'), 'base_walk.settle_s', True)
    cfg['required_objects'].extend([cfg['measured_table']['id'], 'spread_assumed_legs'])
    if fixed_pelvis:
        cfg['planning']['group'] = FIXED_GROUP
    if mode:
        cfg['walk_scene'] = mode
    return cfg, opt, controllers


def configure_walk(args, parser):
    import os
    from g1_spread_scene import validate_mode
    from g1_return_bimanual import validate_return_pose

    if not args.plan_stage or args.near_m is None or args.stage or args.dry_run:
        parser.error('Use --plan-stage and --near-m without --stage or --dry-run')
    if bool(args.return_pose) != (args.plan_stage == 'RETURN'):
        parser.error('RETURN requires --return-pose with a saved initial pose')
    if args.execute and args.scene and args.execute != args.scene:
        parser.error('Execution and scene modes must agree')
    mode = args.execute or args.scene
    if args.local_simulation and mode == 'hardware':
        parser.error('Hardware cannot use --local-simulation')
    if mode:
        validate_mode(mode, os.environ)
    cfg, opt, args.controllers = load_walk(args.config, args.walk, args.near_m, args.y_m, args.yaw_rad,
                                           mode, args.execute, args.controllers,
                                           args.local_simulation or args.execute == 'simulation')
    saved = None
    if args.return_pose:
        saved = validate_return_pose(cfg, json.loads(Path(args.return_pose).read_text()))['positions']
    print(f"{args.execute or 'PLAN ONLY'} / {args.plan_stage} / scene {mode or 'read only'}", flush=True)
    run_ros(cfg, {}, walk_stage=(opt,args.plan_stage), execute=args.execute,
            controllers=args.controllers, return_pose=saved)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',default='config/spread_measured.yaml');p.add_argument('--stage',choices=STAGE_MAP);p.add_argument('--dry-run',action='store_true');p.add_argument('--local-simulation',action='store_true');p.add_argument('--execute',choices=['hardware','simulation']);p.add_argument('--controllers',nargs='+')
    p.add_argument('--walk', help='Walking strategy, default config/spread_walk.yaml')
    p.add_argument('--plan-stage', choices=(*ARM_STAGES, 'SPREAD_ALL', 'RETURN'))
    p.add_argument('--return-pose')
    p.add_argument('--near-m', type=float, help='Pelvis X of near-edge midpoint')
    p.add_argument('--y-m', type=float, help='Pelvis Y of near-edge midpoint')
    p.add_argument('--yaw-rad', type=float, help='Table rotation about pelvis Z')
    p.add_argument('--scene', choices=['hardware','simulation'], help='Update scene even for plan-only')
    args=p.parse_args()
    if any(v is not None for v in (args.walk,args.plan_stage,args.return_pose,args.near_m,
                                    args.y_m,args.yaw_rad,args.scene)):
        return configure_walk(args, p)
    if args.execute and args.dry_run:p.error('--execute cannot be combined with --dry-run')
    if args.execute and not args.controllers:p.error('--execute requires --controllers configured in MoveIt')
    spec=yaml.safe_load(Path(args.config).read_text());plan=yaml.safe_load(Path(spec['source']['waypoint_file']).read_text());cfg,targets,coords=make_config(spec,plan)
    print(((args.execute.upper() + ' execution enabled.') if args.execute else 'PLAN ONLY.')+' Table alignment, wrist offsets and orientations require physical calibration.',flush=True)
    print(yaml.safe_dump(coords,sort_keys=False),flush=True)
    if args.dry_run:print('Dry run: no ROS/MoveIt contacted.',flush=True);return
    if args.stage:
        names=list(STAGE_MAP)
        index=names.index(args.stage)
        if index: cfg['initial_target']=targets[names[index-1]]
    if args.local_simulation or args.execute=='simulation':
        from g1_spread_cloth import FIXED_GROUP
        cfg['planning']['group']=FIXED_GROUP
    run_ros(cfg,{args.stage:targets[args.stage]} if args.stage else targets, execute=args.execute, controllers=args.controllers)

if __name__=='__main__':
    try:main()
    except (ValueError,RuntimeError,OSError,KeyError,yaml.YAMLError) as exc:print('ERROR:',exc,file=sys.stderr);sys.exit(1)
