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
PICK = load_pick_config(WALK)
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
    assert [n for n, _ in stages] == ['PICK_PREGRASP', 'PICK_DESCEND', 'GRASP', 'PICK_LIFT']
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

    def solve(self, seed, target, points=None):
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
    assert [n for n, _ in session.stages] == ['PICK_PREGRASP', 'PICK_DESCEND', 'PICK_LIFT']
    assert seen == ['PICK_PREGRASP', 'PICK_DESCEND', 'PICK_LIFT']
    assert {'name': 'GRASP', 'executed': False, 'mode': 'hands'} in session.records


@pytest.mark.parametrize('stop_after,arm,grasped', [
    ('PICK_DESCEND', ['PICK_PREGRASP', 'PICK_DESCEND'], False),
    ('GRASP', ['PICK_PREGRASP', 'PICK_DESCEND'], True),
    ('PICK_LIFT', ['PICK_PREGRASP', 'PICK_DESCEND', 'PICK_LIFT'], True),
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
