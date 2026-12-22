"""Fetch the cloth from a stand beside the robot (g1_spread_sequence.py --fetch).

  start facing the table -> TURN_TO_CLOTH -> WALK_TO_VIEW -> approach by perception -> pick -> LIFT
  -> WALK_FROM_CLOTH -> TURN_TO_TABLE -> measure the table -> APPROACH as before

There is no odometry. The Planning Scene is kept in the pelvis frame, so every commanded walk
and turn moves the table AND the stand in it, and the whole body is checked along the way.
Commanded motion is only a prediction: at the stand the perceived cloth corrects it, back at
the table the head camera or the operator does. The table's sideways offset is NOT measured.
"""
import math

from cloth_pick_stages import _number, edge_frame, stand_shape

MAX_TYPED_TURN_DEG = 20.
SLACK_M = .01           # the cloth between the hands is not stretched
SWEEP_WALK_M, SWEEP_TURN_RAD = 0.02, math.radians(4.)


def load_fetch(opt):
    f = opt.get('fetch')
    if not isinstance(f, dict):
        raise ValueError('Walk config requires a fetch section for --fetch')
    ranges = {'turn_to_cloth_rad': (-math.pi, math.pi), 'turn_speed_rad_s': (.05, .5),
              'turn_tolerance_rad': (.01, .15), 'turn_margin_rad': (0., .35), 'max_corrections': (0, 4),
              'cloth_near_m': (.40, 1.50), 'view_near_m': (.35, .65), 'cloth_height_m': (.30, 1.10)}
    out = {k: _number(f.get(k), 'fetch.' + k, *r) for k, r in ranges.items()}
    out['max_corrections'] = int(out['max_corrections'])
    return out


def fit_scoop(pick, fetch, opt, cloth_width_m):
    """The scooping pick has its own stand, viewing distance and standing distance, and it holds the cloth
    further in from its sides: from LIFT on the hands stay that much closer together, or they would pull it out."""
    s = pick['scoop']
    pick['approach'].update(target_x_m=s['target_x_m'], tolerance_m=s['tolerance_m'],
                            max_step_m=s['max_step_m'])
    opt['spacing_m'] = round(cloth_width_m - 2 * s['inset_side_m'] - SLACK_M, 4)
    if fetch:
        fetch.update(view_near_m=s['view_near_m'], cloth_height_m=s['stand_height_m'] - s['overhang_m'])


# ------------------------------------------------------------------ geometry
def after_motion(pose, forward, turn):
    """(x, y, yaw) of a fixed object in the pelvis frame after the robot walks, then turns left by turn."""
    x, y, yaw = pose[0] - forward, pose[1], pose[2] - turn
    c, s = math.cos(turn), math.sin(turn)
    return c * x + s * y, -s * x + c * y, math.atan2(math.sin(yaw), math.cos(yaw))


def carried(box, old, new):
    """The box after the pose it is fixed to went from old to new (both x, y, yaw)."""
    c, s = math.cos(old[2]), math.sin(old[2])
    dx, dy = box['center'][0] - old[0], box['center'][1] - old[1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    c, s = math.cos(new[2]), math.sin(new[2])
    return {**box, 'center': [new[0] + c * lx - s * ly, new[1] + s * lx + c * ly, box['center'][2]],
            'yaw': box['yaw'] + new[2] - old[2]}


def table_pose(table):
    return table['near_edge_distance_m'], table['table_center_y_m'], table.get('yaw_rad', 0.)


def assumed_corners(fetch, table):
    """Near cloth corners as expected once the robot faces the stand."""
    z, half = fetch['cloth_height_m'] - table['pelvis_height_m'], table['cloth_width_m'] / 2
    return {'left': [fetch['cloth_near_m'], half, z], 'right': [fetch['cloth_near_m'], -half, z]}


def assumed_stand(fetch, pick, table):
    """Obstacle for the stand before it has been seen, in the pelvis frame of the START pose."""
    box = stand_shape(assumed_corners(fetch, table), pick, table)
    x, y, yaw = after_motion((*box['center'][:2], box['yaw']), 0., -fetch['turn_to_cloth_rad'])
    return {**box, 'center': [x, y, box['center'][2]], 'yaw': yaw}


def edge_yaw(corners):
    n = edge_frame(corners)[2]
    return math.atan2(n[1], n[0])


# ------------------------------------------------------------------ robot side
def place(session, pose):
    """Put the table (with the stand) at pose. Unlike set_table it may be beside or behind the robot."""
    session.place_world(pose, confirm=approve_once(session))


def approve_once(session):
    """Hardware asks once per run before this script moves its own objects in the Planning Scene."""
    def confirm(prompt):
        if not getattr(session, 'world_approved', False):
            session.world_approved = session.node.confirm(prompt)
        return session.world_approved
    return confirm


def sweep(session, state, forward=0., turn=0., margin=0.):
    """Whole-body check along a walk or turn; leaves the world as predicted after it."""
    start = table_pose(session.cfg['measured_table'])
    reach = turn + math.copysign(margin, turn) if turn else 0.
    count = max(1, math.ceil(max(abs(forward) / SWEEP_WALK_M, abs(reach) / SWEEP_TURN_RAD)))
    for i in range(1, count + 1):
        place(session, after_motion(start, forward * i / count, reach * i / count))
        session.valid(state)
    place(session, after_motion(start, forward, turn))
    print(f'Sweep {forward:+.3f} m, {math.degrees(turn):+.0f} deg: {count} samples valid', flush=True)


def move(session, state, waist, label, forward=0., turn=0.):
    """Checked and confirmed open-loop walk or turn. Returns the state after it."""
    from g1_spread_cloth import PELVIS
    from g1_measured_spread import joint_values
    fetch, node = session.cfg['sequence']['fetch'], session.node
    node.stage = label
    before, height = node.fk(state), joint_values(state)[PELVIS]
    sweep(session, state, forward, turn, fetch['turn_margin_rad'])
    if not session.execute:
        print(f'{label} (plan only): would move {forward:+.3f} m, {math.degrees(turn):+.0f} deg', flush=True)
        session.record(name=label, executed=False, forward_m=forward, turn_rad=turn)
        return state, waist
    if turn:
        session.script_turn(label, turn, fetch['turn_speed_rad_s'])
    else:
        session.script_walk(label, forward)
    node.scene_before = node.scene_snapshot()
    state, waist = session.fresh()
    if abs(joint_values(state)[PELVIS] - height) > session.cfg['planning']['pelvis_height']['tolerance']:
        raise ValueError('Pelvis height changed while walking')
    moved = max(math.dist(a, b) for a, b in zip(node.fk(state).values(), before.values()))
    limit = (session.check['walk_hold_tolerance_m'] if session.execute == 'hardware'
             else session.cfg['planning']['position_tolerance'])
    if moved > limit:
        raise ValueError(f'Grasp moved {moved:.4f} m relative to pelvis during {label}')
    return state, waist


def parse_turn(text):
    """Degrees typed by the operator -> radians; empty = 0 (look again)."""
    try:
        degrees = float(text or 0.)
    except ValueError as exc:
        raise ValueError('type a number of degrees') from exc
    if not abs(degrees) <= MAX_TYPED_TURN_DEG:
        raise ValueError(f'at most {MAX_TYPED_TURN_DEG:.0f} degrees at a time')
    return math.radians(degrees)


def ask_turn(session, problem):
    """The cloth is not (completely) in the picture, usually because the turn fell short or went too
    far. The operator sees that on the monitor and says how to turn. 'stop' ends the sequence."""
    from g1_measured_spread import ask
    print(f'Cloth not recognised: {problem}\nLook at the CORNERS picture in rqt. If the cloth is cut off on '
          'the right, turn right (negative).', flush=True)
    while True:
        text = ask(session.node, "Turn by how many degrees (+ left, - right; Enter looks again; 'stop' ends):")
        if text.lower() == 'stop':
            raise RuntimeError('Stopped by the operator: cloth not recognised')
        try:
            return parse_turn(text)
        except ValueError as exc:
            print('Rejected:', exc, flush=True)


def go_to_cloth(session, state, waist, pick, after_stage=None):
    """Turn to the stand, square up to the perceived cloth, walk up to it. Returns (state, waist, corners)."""
    from cloth_pick_stages import approach_cloth, perceive, shifted, update_surface
    cfg = session.cfg
    fetch, start = cfg['sequence']['fetch'], table_pose(cfg['measured_table'])
    state, waist = move(session, state, waist, 'TURN_TO_CLOTH', turn=fetch['turn_to_cloth_rad'])
    if pick.get('scoop'):
        from scoop_pick import prepare_hands
        state, waist = prepare_hands(session, state, waist, pick, after_stage)
    # The head camera sees the whole cloth only from about 0.28 to 0.69 m; from further away its far
    # corners are outside the image. The first part is walked on the configured distance alone.
    blind = max(0., round(fetch['cloth_near_m'] - fetch['view_near_m'], 4))
    if blind:
        state, waist = move(session, state, waist, 'WALK_TO_VIEW', forward=blind)
    turned = after_motion(after_motion(start, 0., fetch['turn_to_cloth_rad']), blind, 0.)
    corners = None if session.execute else shifted(assumed_corners(fetch, cfg['measured_table']), blind)
    for i in range(fetch['max_corrections'] + 1 if session.execute else 0):
        while True:
            try:
                corners = perceive(session, pick, 'live', label='CLOTH_SEEN')
                break
            except (RuntimeError, ValueError) as exc:
                angle = ask_turn(session, exc)
            if angle:
                state, waist = move(session, state, waist, 'TURN_TO_CLOTH_FIX', turn=angle)
                place(session, turned)
        update_surface(session, pick, corners)
        yaw = edge_yaw(corners)
        print(f'Cloth {edge_frame(corners)[0][0]:.3f} m ahead, {math.degrees(yaw):+.1f} deg off square', flush=True)
        if abs(yaw) <= fetch['turn_tolerance_rad']:
            break
        if i == fetch['max_corrections']:
            raise ValueError(f'Still {math.degrees(yaw):+.1f} deg off the cloth after {i} corrections')
        state, waist = move(session, state, waist, 'TURN_TO_CLOTH_FIX', turn=yaw)
        # Square to the stand again: trust that over the sum of open-loop turns.
        place(session, turned)
    first = edge_frame(corners)[0][0]
    corners = approach_cloth(session, state, pick, corners=corners)
    seen_walk = first - edge_frame(corners)[0][0]      # measured by the camera, not commanded
    session.fetched_m = round(blind + seen_walk, 4)
    place(session, after_motion(turned, seen_walk, 0.))
    update_surface(session, pick, corners)
    if session.execute:
        state, waist = session.fresh()
    return state, waist, corners


def return_to_table(session, state, waist):
    """Holding the cloth: back off from the stand, turn to the table and measure it."""
    fetch = session.cfg['sequence']['fetch']
    if abs(session.fetched_m) >= .01:
        state, waist = move(session, state, waist, 'WALK_FROM_CLOTH', forward=-session.fetched_m)
    state, waist = move(session, state, waist, 'TURN_TO_TABLE', turn=-fetch['turn_to_cloth_rad'])
    table = session.cfg['measured_table']
    facing = table_pose(table)
    for i in range(fetch['max_corrections'] if session.table_reader else 0):
        seen = session.table_reader.latest(facing[0])
        yaw = seen.get('yaw_rad')
        if not seen['offer'] or yaw is None:
            print(f'Table direction not measured ({seen["text"]}); look at RViz before going on.', flush=True)
            break
        print(f'Table {math.degrees(yaw - facing[2]):+.1f} deg from the expected direction', flush=True)
        if abs(yaw) <= fetch['turn_tolerance_rad']:
            break
        state, waist = move(session, state, waist, 'TURN_TO_TABLE_FIX', turn=yaw)
        facing = (facing[0], facing[1], 0.)
        place(session, facing)
    session.node.stage = 'TABLE_MEASURE'
    print('The sideways offset of the table is not measured; type "near y" if it is not centred.', flush=True)
    session.remeasure_table(state, required=True)
    return state, waist
