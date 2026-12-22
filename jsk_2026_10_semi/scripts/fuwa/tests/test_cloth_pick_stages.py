"""Offline tests for the perceived two-hand pick stages (no ROS graph, no MoveIt)."""
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
from cloth_pick_stages import (check_grasp_geometry, grasp_points, lift_height, load_pick_config,
                               load_pick_file, pick_targets, run_pick)

SPEC = yaml.safe_load((ROOT / 'config/spread_measured.yaml').read_text())
WALK = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
PICK_CONFIGURED = load_pick_config(WALK)
# Offline: no Planning Scene to put the estimated surface into.
PICK = {**PICK_CONFIGURED, 'surface': {**PICK_CONFIGURED['surface'], 'estimate': False}}
HANDS = SPEC['hand_distance']
# Cloth 0.56 m square on a 0.70 m surface: near edge 0.30 m ahead, pelvis 0.80 m high.
CORNERS = {'left': [0.30, 0.28, -0.10], 'right': [0.30, -0.28, -0.10]}


def test_config_section_is_valid_and_rejects_bad_values():
    assert PICK['approach_m'] > PICK['clearance_m']
    bad = {**WALK, 'pick': {**WALK['pick'], 'approach_m': 0.5}}
    with pytest.raises(ValueError, match='approach_m'):
        load_pick_config(bad)
    with pytest.raises(ValueError, match='pick section'):
        load_pick_config({k: v for k, v in WALK.items() if k != 'pick'})


def test_grasp_points_move_inward_onto_cloth_and_up():
    g = grasp_points(CORNERS, PICK)
    s, d, c = PICK['inset_side_m'], PICK['inset_depth_m'], PICK['clearance_m']
    assert g['left'] == pytest.approx([0.30 + d, 0.28 - s, -0.10 + c])
    assert g['right'] == pytest.approx([0.30 + d, -0.28 + s, -0.10 + c])
    assert check_grasp_geometry(g, HANDS, SPEC['measured']['cloth_width_m']) == pytest.approx(0.56 - 2 * s)


def test_grasp_points_follow_a_rotated_edge():
    yaw = 0.2  # near edge rotated about pelvis Z
    half = 0.28
    corners = {'left': [0.30 - half * math.sin(yaw), half * math.cos(yaw), -0.1],
               'right': [0.30 + half * math.sin(yaw), -half * math.cos(yaw), -0.1]}
    pick = {**PICK, 'inset_side_m': 0.0, 'inset_depth_m': 0.05}
    g = grasp_points(corners, pick)
    for side in g:
        dx, dy = g[side][0] - corners[side][0], g[side][1] - corners[side][1]
        assert (dx, dy) == pytest.approx((0.05 * math.cos(yaw), 0.05 * math.sin(yaw)))


def test_swapped_corners_are_rejected():
    with pytest.raises(ValueError, match='away from the robot'):
        grasp_points({'left': CORNERS['right'], 'right': CORNERS['left']}, PICK)


def test_full_width_grasp_exceeds_cloth_width_check():
    pick = {**PICK, 'inset_side_m': 0.0}
    with pytest.raises(ValueError, match='spacing'):
        check_grasp_geometry(grasp_points(CORNERS, pick), HANDS, 0.55)


def test_stage_order_and_heights():
    g = grasp_points(CORNERS, PICK)
    stages = pick_targets(g, PICK, lift_height(WALK), SPEC['measured']['pelvis_height_m'])
    assert [n for n, _ in stages] == ['PICK_PREGRASP', 'PICK_DESCEND', 'GRASP', 'PICK_LIFT_MID', 'PICK_LIFT']
    pts = dict(stages)
    assert pts['PICK_PREGRASP']['left'][2] == pytest.approx(g['left'][2] + PICK['approach_m'])
    assert pts['PICK_DESCEND'] == g
    assert pts['GRASP'] is None
    lift_z = lift_height(WALK) - SPEC['measured']['pelvis_height_m']
    for side in g:  # straight up: same XY, LIFT height
        assert pts['PICK_LIFT'][side] == pytest.approx([g[side][0], g[side][1], lift_z])


def test_surface_too_high_for_lift_is_rejected():
    high = {s: [x, y, 0.27] for s, (x, y, _) in CORNERS.items()}
    with pytest.raises(ValueError, match='too high'):
        pick_targets(grasp_points(high, PICK), PICK, lift_height(WALK), 0.80)


def write_pick(tmp_path, stamp, frame='pelvis'):
    path = tmp_path / 'pick.json'
    path.write_text(json.dumps({'frame': frame, 'grasp_points_m': CORNERS,
                                'stamp': stamp.strftime('%Y-%m-%dT%H:%M:%S%z')}))
    return path


def test_pick_file_frame_and_age(tmp_path):
    now = datetime.now(timezone.utc)
    corners, age = load_pick_file(write_pick(tmp_path, now - timedelta(seconds=10)), 60, now)
    assert corners == CORNERS and age == pytest.approx(10, abs=1)
    with pytest.raises(ValueError, match='old'):
        load_pick_file(write_pick(tmp_path, now - timedelta(seconds=120)), 60, now)
    with pytest.raises(ValueError, match='not pelvis'):
        load_pick_file(write_pick(tmp_path, now, frame='camera'), 60, now)


class FakeSession:
    """Records what run_pick asks WalkSession for; plans nothing."""

    def __init__(self, execute=None):
        self.cfg = {'measured_table': SPEC['measured'], 'workspace': SPEC['workspace'], 'hands': HANDS}
        self.opt, self.execute, self.node = WALK, execute, None
        self.stages, self.records = [], []

    def solve(self, seed, target, points=None, rotations=None):
        assert target[2] == PICK['waist_pitch_rad'] and points is not None
        return {'q': 0.}, points

    def stage(self, name, state, waist, joints=None, goals=None, label=None):
        self.stages.append((name, goals))
        return state, waist

    def record(self, **row):
        self.records.append(row)


STATE = SimpleNamespace(joint_state=SimpleNamespace(name=['q'], position=[0.]))


def test_run_pick_plan_only_sequence(tmp_path):
    session, seen = FakeSession(), []
    path = write_pick(tmp_path, datetime.now(timezone.utc))
    run_pick(session, STATE, {}, PICK, str(path), after_stage=seen.append)
    assert [n for n, _ in session.stages] == ['PICK_PREGRASP', 'PICK_DESCEND', 'PICK_LIFT_MID', 'PICK_LIFT']
    assert seen == ['PICK_PREGRASP', 'PICK_DESCEND', 'PICK_LIFT_MID', 'PICK_LIFT']
    assert {'name': 'GRASP', 'executed': False, 'mode': 'hands'} in session.records


@pytest.mark.parametrize('stop_after,arm,grasped', [
    ('PICK_DESCEND', ['PICK_PREGRASP', 'PICK_DESCEND'], False),
    ('GRASP', ['PICK_PREGRASP', 'PICK_DESCEND'], True),
    ('PICK_LIFT', ['PICK_PREGRASP', 'PICK_DESCEND', 'PICK_LIFT_MID', 'PICK_LIFT'], True),
])
def test_stop_after_each_phase(tmp_path, stop_after, arm, grasped):
    session = FakeSession()
    run_pick(session, STATE, {}, PICK, str(write_pick(tmp_path, datetime.now(timezone.utc))),
             stop_after=stop_after)
    assert [n for n, _ in session.stages] == arm
    assert any(r['name'] == 'GRASP' for r in session.records) == grasped


def test_unknown_stop_point_is_rejected(tmp_path):
    with pytest.raises(ValueError, match='stop_after'):
        run_pick(FakeSession(), STATE, {}, PICK, 'unused', stop_after='LIFT')


class FakeNode:
    def __init__(self, answers):
        self.answers, self.asked = dict(answers), []

    def confirm(self, phrase):
        self.asked.append(phrase)
        return self.answers.get(phrase, False)


def executing_session(mode, answers):
    session = FakeSession(execute='hardware')
    session.cfg['sequence'] = {'grasp_mode': mode}
    session.node = FakeNode(answers)
    session.fresh = lambda: ('fresh', 'waist')
    return session


def test_attached_grasp_needs_only_operator_confirmation():
    from cloth_pick_stages import grasp_cloth
    session = executing_session('attached', {'CLOTH ATTACHED': True})
    assert grasp_cloth(session, STATE, {}, PICK) == ('fresh', 'waist')
    assert session.node.asked == ['CLOTH ATTACHED'] and session.holding is True


def test_attached_grasp_refused_stops_before_lift():
    from cloth_pick_stages import grasp_cloth
    session = executing_session('attached', {})
    with pytest.raises(RuntimeError, match='not confirmed'):
        grasp_cloth(session, STATE, {}, PICK)
    assert not getattr(session, 'holding', False)


def test_finger_grasp_cancelled_before_any_hand_command():
    from cloth_pick_stages import grasp_cloth
    session = executing_session('hands', {})  # GRASP CLOTH not typed
    with pytest.raises(RuntimeError, match='cancelled'):
        grasp_cloth(session, STATE, {}, PICK)
    assert session.node.asked == ['GRASP CLOTH']


def test_corner_recheck_refuses_moved_cloth():
    from cloth_pick_stages import recheck_corners
    import cloth_pick_stages
    moved = {s: [x + 0.05, y, z] for s, (x, y, z) in CORNERS.items()}
    session = executing_session('hands', {})
    original = cloth_pick_stages.perceive
    try:
        cloth_pick_stages.perceive = lambda *a, **k: moved
        with pytest.raises(ValueError, match='moved'):
            recheck_corners(session, PICK, CORNERS)
        cloth_pick_stages.perceive = lambda *a, **k: (_ for _ in ()).throw(RuntimeError('occluded'))
        with pytest.raises(RuntimeError, match='not re-observed'):
            recheck_corners(session, PICK, CORNERS)
        assert session.node.asked == ['DESCEND UNCHECKED']
    finally:
        cloth_pick_stages.perceive = original


# ------------------------------------------------------------ approach by /cmd_vel
from cloth_pick_stages import approach_cloth, approach_step, shifted, surface_box  # noqa: E402

APPROACH = PICK['approach']


def far(dx):
    return shifted(CORNERS, -dx)  # cloth dx farther than CORNERS


def test_approach_step_is_clamped_and_stops_in_tolerance():
    target = APPROACH['target_x_m']
    at_target = shifted(CORNERS, 0.30 - target)
    assert approach_step(at_target, APPROACH) == 0.0
    assert approach_step(shifted(at_target, -0.10), APPROACH) == pytest.approx(0.10)
    assert approach_step(shifted(at_target, -0.80), APPROACH) == pytest.approx(APPROACH['max_step_m'])
    assert approach_step(shifted(at_target, 0.10), APPROACH) == pytest.approx(-0.10)  # too close: back off


@pytest.mark.parametrize('corners,message', [
    ({'left': [0.6, 0.43, -0.1], 'right': [0.6, -0.13, -0.1]}, 'side'),
    ({'left': [0.5, 0.28, -0.1], 'right': [0.7, -0.24, -0.1]}, 'rotated'),
])
def test_approach_refuses_misalignment(corners, message):
    with pytest.raises(ValueError, match=message):
        approach_step(corners, APPROACH)


def test_surface_box_covers_cloth_and_reaches_floor():
    s = PICK_CONFIGURED['surface']
    box = surface_box(CORNERS, s, 0.56, 0.80)
    assert box['yaw'] == pytest.approx(0.0)
    assert box['center'][0] - box['size'][0] / 2 == pytest.approx(0.30 - s['margin_near_m'])
    assert box['center'][0] + box['size'][0] / 2 == pytest.approx(0.30 + 0.56 + s['margin_far_m'])
    assert box['size'][1] == pytest.approx(0.56 + 2 * s['margin_side_m'])
    assert box['center'][2] + box['size'][2] / 2 == pytest.approx(-0.10 - s['gap_m'])
    assert box['center'][2] - box['size'][2] / 2 == pytest.approx(-0.80)


class ApproachSession(FakeSession):
    def __init__(self, execute, start):
        super().__init__(execute)
        self.cfg['no_spread_table'] = True
        self.walks, self.valid_calls, self.robot_x = [], 0, 0.0
        self.start = start
        self.node = FakeNode({})

    def valid(self, state):
        self.valid_calls += 1

    def script_walk(self, label, distance):
        self.walks.append(distance)
        self.robot_x += distance * 0.9  # open loop: 10 % short every time

    def fresh(self):
        return STATE, {}


def patch_scene(monkeypatch, perceive):
    import cloth_pick_stages
    monkeypatch.setattr(cloth_pick_stages, 'perceive', perceive)
    monkeypatch.setattr(cloth_pick_stages, 'update_surface', lambda *a: None)


def test_approach_closed_loop_corrects_short_walks(monkeypatch):
    session = ApproachSession('hardware', far(0.60))
    patch_scene(monkeypatch, lambda s, p, src, label='': shifted(s.start, s.robot_x))
    corners = approach_cloth(session, STATE, PICK)
    mid_x = (corners['left'][0] + corners['right'][0]) / 2
    assert abs(mid_x - APPROACH['target_x_m']) <= APPROACH['tolerance_m']
    assert len(session.walks) >= 3 and max(session.walks) <= APPROACH['max_step_m']
    assert session.valid_calls == len(session.walks)  # body checked before every walk


def test_approach_plan_only_simulates_without_walking(monkeypatch):
    session = ApproachSession(None, far(0.40))
    patch_scene(monkeypatch, lambda s, p, src, label='': s.start)
    corners = approach_cloth(session, STATE, PICK)
    assert session.walks == []
    assert (corners['left'][0] + corners['right'][0]) / 2 == pytest.approx(APPROACH['target_x_m'], abs=0.021)


def test_approach_refuses_too_far(monkeypatch):
    session = ApproachSession('hardware', far(APPROACH['max_total_m'] + 0.5))
    patch_scene(monkeypatch, lambda s, p, src, label='': shifted(s.start, s.robot_x))
    with pytest.raises(ValueError, match='in total'):
        approach_cloth(session, STATE, PICK)


def test_handover_closes_opens_again_and_releases(monkeypatch):
    import cloth_pick_stages as c
    import g1_measured_spread as m
    moves, answers = [], iter(['again', 'held'])
    monkeypatch.setattr(c, 'set_hands', lambda s, positions, d: moves.append('open' if not any(positions) else 'close'))
    monkeypatch.setattr(m, 'ask', lambda node, prompt: next(answers))
    from types import SimpleNamespace as NS
    asked = []
    height = [.16]
    session = NS(node=NS(confirm=lambda p: asked.append(p) or True, initial=lambda: ('state', {}),
                         fk=lambda _: {'left': [.3, .2, height[0]], 'right': [.3, -.2, height[0]]}), execute='hardware', holding=False,
                 cfg={'sequence': {'grasp_mode': 'hands'}}, fresh=lambda: ('state', {}), record=lambda **k: None)
    pick = {'hands': {'positions': [1.] * 6, 'duration_s': 2.}}
    c.open_empty_hands(session, None, None)
    c.grasp_cloth(session, None, None, pick, label='HANDOVER')
    assert moves == ['open', 'close', 'open', 'close'] and session.holding is True
    c.release_cloth(session)
    assert moves[-1] == 'open' and session.holding is False
    assert asked == ['OPEN BOTH HANDS', 'GRASP CLOTH', 'GRASP CLOTH', 'OPEN BOTH HANDS']
    height[0] = -.25       # hanging arms or the safe pose: the usual word must not open the hands
    c.release_cloth(session)
    assert asked[-1] == 'OPEN HANDS WHILE LOW'
    from short_words import accepted
    assert not accepted('open', asked[-1])


def test_retrace_closes_the_hands_before_the_arms_go_down(monkeypatch):
    import cloth_pick_stages as c
    import g1_measured_spread as m
    from types import SimpleNamespace as NS
    calls = []
    monkeypatch.setattr(c, 'set_hands', lambda s, positions, d: calls.append('close' if any(positions) else 'open'))
    history = [{'positions': {}, 'grasp_pelvis_m': {}, 'free': True} for _ in range(3)]
    for mode, no_cloth, expected in (('hands', False, ['RETURN_1', 'close', 'RETURN_2']),
                                     ('attached', False, ['RETURN_1', 'RETURN_2']),
                                     ('hands', True, ['RETURN_1', 'RETURN_2'])):
        calls.clear()
        session = NS(node=NS(confirm=lambda p: True), execute='hardware', fresh=lambda: ('state', {}),
                     cfg={'sequence': {'grasp_mode': mode, 'no_cloth': no_cloth}},
                     stage=lambda name, state, waist, label=None, **k: calls.append(label) or (state, waist))
        m.run_return(session, 'state', {}, history)
        assert calls == expected
