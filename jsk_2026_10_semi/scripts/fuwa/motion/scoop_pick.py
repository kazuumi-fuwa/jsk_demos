"""Pick a cloth whose near edge hangs over the edge of the stand, by scooping it from below.

  SCOOP_READY (before walking up to the stand) -> PICK_PREGRASP (in front of and below the hanging end)
  -> PICK_SCOOP (forward and up: the end of the cloth lies on both palms) -> GRASP
  -> PICK_PULL (back, clear of the stand) -> PICK_LIFT_LOW -> PICK_LIFT_MID -> PICK_LIFT_TURN
  -> PICK_LIFT_LEVEL -> PICK_LIFT (up, palms turned inward again)

Palms up and fingers tilted down. Reach and collisions are checked with the mock MoveIt; whether the fingers
hold the cloth is open (simulation/HANGING_EDGE_GRASP.md). Never run on the robot. After PICK_LIFT the hands are as after the pick from above.
"""
import math

from cloth_pick_stages import _number, edge_frame, surface_box

SIDES = {'left': 1, 'right': -1}
_RANGES = {
    'stand_height_m': (.60, 1.10), 'overhang_m': (.08, .30), 'board_m': (.01, .12), 'height_tolerance_m': (.01, .08),
    'view_near_m': (.30, .65), 'target_x_m': (.25, .60), 'tolerance_m': (.005, .05),
    'look_pitch_rad': (-.10, .10), 'max_step_m': (.03, .30), 'tilt_rad': (0., .80), 'waist_pitch_rad': (-.10, .20),
    'ahead_m': (.08, .20), 'inset_side_m': (.04, .12), 'above_end_m': (-.05, .08),
    'enter_back_m': (.05, .20), 'enter_below_m': (0., .15),
    'pull_back_m': (.02, .20), 'lift_back_m': (0., .10), 'clear_m': (.02, .30),
}


def load_scoop(pick):
    s = pick.get('scoop')
    if not isinstance(s, dict):
        raise ValueError('Walk config requires pick.scoop for the scooping pick')
    out = {k: _number(s.get(k), 'scoop.' + k, *r) for k, r in _RANGES.items()}
    ready = s.get('ready_wrist_m')
    if not isinstance(ready, list) or len(ready) != 3:
        raise ValueError('pick.scoop.ready_wrist_m must be [x, y, z]')
    out['ready_wrist_m'] = [_number(v, 'scoop.ready_wrist_m', -.5, .6) for v in ready]
    if out['ready_wrist_m'][1] <= 0:
        raise ValueError('pick.scoop.ready_wrist_m is given for the left hand (y > 0)')
    return out


def palm_up(tilt, side, roll=math.pi / 2):
    """Wrist rotation (rows) in the pelvis frame: fingers forward and tilted down, palm up (roll 0: inward)."""
    c, s = math.cos(tilt), math.sin(tilt)
    cr, sr = math.cos(roll), -SIDES[side] * math.sin(roll)      # Ry(tilt) * Rx(-roll left, +roll right)
    return [[c, s * sr, s * cr], [0., cr, -sr], [-s, c * sr, c * cr]]


def turned(R, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c * R[0][j] - s * R[1][j] for j in range(3)], [s * R[0][j] + c * R[1][j] for j in range(3)], list(R[2])]


def grasp_point(wrist, R, offset):
    return [wrist[i] + sum(R[i][j] * offset[j] for j in range(3)) for i in range(3)]


def ready_pose(scoop, offsets):
    R = {side: palm_up(scoop['tilt_rad'], side) for side in SIDES}
    x, y, z = scoop['ready_wrist_m']
    return {side: grasp_point([x, k * y, z], R[side], offsets[side]) for side, k in SIDES.items()}, R


def check_hanging(corners, scoop, pelvis_height_m):
    """The stand is not measured: its top is taken to be overhang_m above the hanging end."""
    expected = scoop['stand_height_m'] - scoop['overhang_m']
    seen = sum(p[2] for p in corners.values()) / 2 + pelvis_height_m
    if abs(seen - expected) > scoop['height_tolerance_m']:
        raise ValueError(f'The lower end of the cloth is {seen:.3f} m above the floor, expected {expected:.3f} m. Check that '
                         f'{scoop["overhang_m"]:.2f} m of it hang down (has it slipped?) and that the stand is '
                         f'{scoop["stand_height_m"]:.2f} m high')


# The hand is tilted around the middle of the palm, this far from the wrist.
PALM_M = .12


def scoop_stages(corners, scoop, offsets, lift):
    """[(stage, points, rotations or None = hands level, palms inward, waist pitch)]; lift = LIFT points."""
    _, e, n, _ = edge_frame(corners)
    yaw = math.atan2(n[1], n[0])
    R = {side: turned(palm_up(scoop['tilt_rad'], side), yaw) for side in SIDES}
    t = scoop['tilt_rad']
    wrist = {}
    for side, k in SIDES.items():
        # With level fingers the wrist would be ahead_m before the cloth, above_end_m above its lower end.
        back = scoop['ahead_m'] - PALM_M + PALM_M * math.cos(t)
        up = scoop['above_end_m'] + PALM_M * math.sin(t)
        c, s = corners[side], scoop['inset_side_m']
        wrist[side] = [c[0] - n[0] * back - k * e[0] * s, c[1] - n[1] * back - k * e[1] * s, c[2] + up]

    def at(forward, up):
        return {side: grasp_point([w[0] + n[0] * forward, w[1] + n[1] * forward, w[2] + up], R[side], offsets[side])
                for side, w in wrist.items()}
    pitch = scoop['waist_pitch_rad']
    pull = -scoop['pull_back_m']
    # Fist (about 5 cm below the wrist) above the top of the stand.
    rise = scoop['overhang_m'] + scoop['clear_m'] - scoop['above_end_m']
    middle = at(pull - scoop['lift_back_m'], rise)
    def between(u):
        return {s: [a + u * (b - a) for a, b in zip(middle[s], lift[s])] for s in SIDES}
    half = {side: turned(palm_up(t / 2, side, math.pi / 4), yaw / 2) for side in SIDES}
    return [
        ('PICK_PREGRASP', at(-scoop['enter_back_m'], -scoop['enter_below_m']), R, pitch),
        ('PICK_SCOOP', at(0., 0.), R, pitch),
        ('GRASP', None, None, pitch),
        ('PICK_PULL', at(pull, 0.), R, pitch),
        # In two parts: one long joint motion swings the fists forward into the edge of the stand.
        ('PICK_LIFT_LOW', at(pull - scoop['lift_back_m'], rise / 2), R, pitch / 2),
        ('PICK_LIFT_MID', middle, R, 0.),
        # The palms turn inward on the way up, in parts, so that the grip stays near a straight line.
        ('PICK_LIFT_TURN', between(.5), half, 0.),
        ('PICK_LIFT_LEVEL', between(.75), None, 0.),
        ('PICK_LIFT', lift, None, 0.),
    ]


def stage_joints(solve, joints, stage, lift):
    """(joint targets, points) of one stage of scoop_stages, starting from joints."""
    from g1_spread_cloth import ARMS
    name, points, rotations, pitch = stage
    target = [None, None, pitch]
    if rotations is not None:
        return solve(joints, target, points=points, rotations=rotations)
    # The arms end as in the usual LIFT, not with the elbows turned out.
    usual = {**joints, **dict.fromkeys(ARMS, 0.)}
    if name == 'PICK_LIFT_LEVEL':
        end, _ = solve(usual, target, points=lift)
        usual = {**joints, **{k: (joints[k] + end[k]) / 2 for k in ARMS}}
    return solve(usual, target, points=points)


def board_box(corners, scoop, surface, cloth_length_m, pelvis_height_m):
    """The stand's top. Below it there must be room for the hands: a table with legs, not a cabinet.
    corners: the hanging near corners; the legs are NOT modelled."""
    top = {side: [*p[:2], p[2] + scoop['overhang_m']] for side, p in corners.items()}
    # The cloth hangs about 1 cm in front of the edge: no margin towards the robot.
    box = surface_box(top, {**surface, 'margin_near_m': 0.}, cloth_length_m - scoop['overhang_m'], pelvis_height_m)
    z = box['center'][2] + box['size'][2] / 2
    return {**box, 'center': [*box['center'][:2], z - scoop['board_m'] / 2],
            'size': [*box['size'][:2], scoop['board_m']]}


def prepare_hands(session, state, waist, pick, after_stage=None):
    """SCOOP_READY: before walking up to the stand, whose top is as high as the hands at rest."""
    from g1_measured_spread import joint_values
    points, R = ready_pose(pick['scoop'], session.opt['offsets'])
    joints, _ = session.solve(joint_values(state), [None, None, pick['scoop']['look_pitch_rad']], points=points,
                              rotations=R)
    # Empty hands and free space: no straight line to follow, only the collision checks (goals None).
    state, waist = session.stage('SCOOP_READY', state, waist, joints=joints)
    if after_stage:
        after_stage('SCOOP_READY', free=True)
    return state, waist
