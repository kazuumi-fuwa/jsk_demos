"""Offline tests: CLI refusals, recovery menu, preflight decisions (no ROS graph)."""
from argparse import Namespace
from pathlib import Path
import math
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
sys.path.insert(0, str(ROOT / 'tools'))
from g1_measured_spread import set_table_pose
from g1_spread_sequence import argument_errors
from sequence_recovery import available, failure_report, parse_choice, recover
import preflight_check as pf

WALK = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
SPEC = yaml.safe_load((ROOT / 'config/spread_measured.yaml').read_text())


def args(**kw):
    base = dict(mode='hardware', near_m=0.96, nominal_walk=False, reach_only=False, stop_after=None,
                pick_from=None, return_from=None, handover=False, approach=False, walk_mode='script')
    base.update(kw)
    return Namespace(**base)


# ------------------------------------------------------------ CLI refusals
def test_valid_phase_commands_pass():
    assert argument_errors(args(pick_from='live', stop_after='PICK_LIFT'), WALK) == []
    assert argument_errors(args(handover=True), WALK) == []
    assert argument_errors(args(), WALK) == []
    assert argument_errors(args(near_m='camera'), WALK) == []


@pytest.mark.parametrize('kw,message', [
    ({'near_m': None}, 'requires --near-m'),
    ({'near_m': 1.30}, 're-position'),
    ({'near_m': 'camera', 'mode': 'simulation'}, 'hardware only'),
    ({'near_m': 'camera', 'return_from': Path('run')}, 'cloth may cover'),
    ({'stop_after': 'GRASP'}, 'require --pick-from'),
    ({'pick_from': 'live', 'reach_only': True, 'stop_after': 'PICK_LIFT'}, 'conflicts'),
    ({'pick_from': 'live', 'handover': True}, 'spread phase alone'),
    ({'pick_from': 'no/such.json'}, 'not found'),
    ({'nominal_walk': True}, 'simulation only'),
])
def test_unreasonable_commands_are_refused(kw, message):
    assert any(message in e for e in argument_errors(args(**kw), WALK))


def test_pick_only_needs_no_near_and_pick_skips_window():
    assert argument_errors(args(near_m=None, pick_from='live', stop_after='PICK_LIFT', approach=True), WALK) == []
    assert argument_errors(args(near_m=1.40, pick_from='live'), WALK) == []
    assert any('requires --near-m' in e for e in argument_errors(args(near_m=None, pick_from='live'), WALK))


@pytest.mark.parametrize('kw,message', [
    ({'approach': True}, 'live'),
    ({'approach': True, 'pick_from': 'live', 'walk_mode': 'operator'}, 'operator'),
])
def test_approach_refusals(kw, message):
    assert any(message in e for e in argument_errors(args(**kw), WALK))


def test_approach_refuses_manual_surface():
    walk = {**WALK, 'pick': {**WALK['pick'], 'surface_object_id': 'table2'}}
    assert any('manual' in e for e in argument_errors(args(pick_from='live', approach=True), walk))


def test_return_from_skips_initial_distance_window(tmp_path):
    assert argument_errors(args(return_from=tmp_path, near_m=0.5), WALK) == []


def test_table_pose_limits():
    cfg = {'measured_table': {}}
    set_table_pose(cfg, 0.9, 0.1, 0.2)
    with pytest.raises(ValueError, match='re-align'):
        set_table_pose(cfg, 0.9, 0.3, 0.)
    with pytest.raises(ValueError, match='re-align'):
        set_table_pose(cfg, 0.9, 0., 0.5)


# ------------------------------------------------------------ recovery
def test_recovery_options_depend_on_state():
    assert available(False, 1, False) == ['HOLD', 'SAFE POSE']
    assert available(None, 3, True) == ['HOLD', 'RELEASE', 'RETRACE', 'SAFE POSE']
    assert parse_choice('  safe   pose ', available(True, 1, True)) == 'SAFE POSE'
    assert parse_choice('', ['HOLD']) == 'HOLD'
    with pytest.raises(ValueError):
        parse_choice('RETRACE', available(True, 1, True))


def test_failure_report_contains_state():
    try:
        raise ValueError('Endpoint mismatch')
    except ValueError as exc:
        report = failure_report(exc, [{'name': 'LIFT'}], True, None)
    assert report['error_type'] == 'ValueError' and report['last_record'] == {'name': 'LIFT'}
    assert report['holding_cloth'] is True


class Session:
    def __init__(self, tmp_path, holding, mode='attached', confirm=True):
        self.log_dir, self.execute, self.holding = tmp_path, 'hardware', holding
        self.records = [{'name': 'START'}]
        self.cfg = {'sequence': {'grasp_mode': mode}}
        self.node = type('N', (), {'confirm': lambda _self, phrase: confirm})()

    def record(self, **row):
        self.records.append(row)


def test_hold_is_default_and_moves_nothing(tmp_path, capsys):
    session = Session(tmp_path, True)
    assert recover(session, [{}], RuntimeError('x'), ask=lambda prompt: '') == []
    assert (tmp_path / 'failure.json').is_file()
    assert 'g1_safe_pose.py --mode hardware --execute' in capsys.readouterr().out


def test_invalid_choice_reprompts_then_release_attached(tmp_path):
    answers = iter(['RETRACE', 'release', ''])  # RETRACE not offered with 1 history entry
    session = Session(tmp_path, True)
    assert recover(session, [{}], RuntimeError('x'), ask=lambda prompt: next(answers)) == ['RELEASE']
    assert session.holding is False


def test_failed_recovery_step_keeps_menu_open(tmp_path, capsys):
    answers = iter(['RELEASE', ''])
    session = Session(tmp_path, True, confirm=False)  # operator does not confirm the detach
    assert recover(session, [{}], RuntimeError('x'), ask=lambda prompt: next(answers)) == []
    assert 'failed' in capsys.readouterr().out and session.holding is True


def test_no_terminal_means_hold(tmp_path):
    def ask(prompt):
        raise RuntimeError('Operator input requires an interactive terminal')
    assert recover(Session(tmp_path, None), [{}], RuntimeError('x'), ask=ask) == []


# ------------------------------------------------------------ preflight decisions
def test_close_flow_has_no_long_walk_and_ends_at_the_same_place():
    import copy
    import pytest
    import yaml
    from g1_measured_spread import planned_near, stationary_target
    from g1_spread_sequence import close_flow
    walk = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
    before = copy.deepcopy(walk)
    opt = close_flow(walk)
    assert walk == before
    assert [s['name'] for s in opt['sequence'] if 'advance_m' in s] == ['DRAW']
    assert abs(planned_near(opt, 'DRAW') - planned_near(walk, 'DRAW')) < 1e-6
    for near in (.36, .39, .42):        # LOWER stays at the table's edge, SPREAD at its place over the table
        assert abs(stationary_target(opt, 'LOWER', near)[0] - (near - .01)) < 1e-6
    assert stationary_target(opt, 'SPREAD', .10) == stationary_target(walk, 'SPREAD', .10)
    still = close_flow(walk, .42, no_walk=True)
    assert not [s for s in still['sequence'] if 'advance_m' in s]
    assert stationary_target(still, 'LOWER', .42)[0] == .41 and stationary_target(still, 'SPREAD', .42)[0] == .60
    for bad in (.12, .7, float('nan')):
        with pytest.raises(ValueError):
            close_flow(walk, bad)


def test_close_accepts_the_robots_hand_error_but_not_more(monkeypatch):
    """4.8 cm (measured on the robot) passes with --close only; the wrist direction limit stays."""
    from types import SimpleNamespace as NS
    import g1_measured_spread as m
    from g1_spread_cloth import ARMS, PELVIS, WAIST
    walk = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
    normal = m.execution_check(walk)
    trial = m.loose_check(normal, walk)
    assert normal['position_tolerance_m'] == .02
    assert trial['settle_timeout_s'] == normal['settle_timeout_s']
    names = [*ARMS, *WAIST, PELVIS]
    state = NS(joint_state=NS(name=names, position=[0.] * len(names)))

    def settle(check, off, angle=0.):
        q = [math.sin(angle / 2), 0., 0., math.cos(angle / 2)]
        session = m.WalkSession.__new__(m.WalkSession)
        session.cfg = {'planning': {'pelvis_height': {'tolerance': .01}, 'position_tolerance': .01}}
        session.loose = session.no_cloth = False
        session.check, session.execute = {**check, 'settle_timeout_s': 0.}, 'hardware'
        session.node = NS(fk=lambda *_: ({'left': [off, 0., 0.]}, {'left': q}))
        session.fresh = lambda: (state, {})
        session.spin = session.require_scene = session.show = lambda *a, **k: None
        return session.settle(state, {'left': [0., 0., 0.]}, {'left': [0., 0., 0., 1.]}, 0.)
    assert settle(trial, .048)[2]['grasp_error_m'] == pytest.approx(.048)
    settle(trial, .14, .33)
    for check, off, angle in ((normal, .048, 0.), (trial, .16, 0.), (trial, .048, .37)):
        with pytest.raises(ValueError, match='Endpoint mismatch'):
            settle(check, off, angle)
    for bad in (.01, .2):
        with pytest.raises(ValueError):
            m.loose_check(normal, {'close': {**walk['close'], 'loose_tolerance_m': bad}})
    assert trial['spacing_margin_m'] == .05
    with pytest.raises(ValueError):
        m.loose_check(normal, {'close': {**walk['close'], 'loose_spacing_m': .08}})


def test_spread_is_good_enough_after_most_of_the_way():
    from g1_measured_spread import reached_far_enough
    start, goal = {'left': [.38, .27, .06], 'right': [.38, -.27, .06]}, {'left': [.60, .27, .06], 'right': [.60, -.27, .06]}

    def judge(left_x, dz=0.):
        return reached_far_enough(start, goal, {'left': [left_x, .27, .06 + dz], 'right': [.58, -.27, .06]}, .7, .10)
    assert judge(.54) and judge(.54, -.08)
    assert not judge(.52)            # one hand only 64 % of the way
    assert not judge(.54, -.12)      # too low
    assert not judge(.72)            # too far


def test_a_refused_start_is_retried_only_when_nothing_moved():
    from types import SimpleNamespace as NS
    import g1_measured_spread as m
    from g1_spread_cloth import ARMS, WAIST
    names = [*ARMS, *WAIST]

    def state(value):
        return NS(joint_state=NS(name=names, position=[value] * len(names)))

    def asked(text, now):
        session = m.WalkSession.__new__(m.WalkSession)
        session.spin, session.fresh = lambda s: None, lambda: (state(now), {})
        return session.refused_before_moving(RuntimeError(text), state(0.))
    refused = 'Action failed: status=6, MoveIt code=-4'
    assert asked(refused, .02)
    assert asked('Robot moved since planning: left_elbow_joint; discard plan and retry', .04)
    assert not asked(refused, .06)                                       # it did move
    assert not asked('Action failed: status=6, MoveIt code=-6', 0.)      # timed out on the way
    assert not asked('SPREAD 1/1: execution cancelled; remaining stages stopped', 0.)


def test_preflight_what_a_phase_does_not_need_only_warns():
    report = pf.Report()
    report.run('camera', 'needed', lambda: (pf.FAIL, 'x'))
    report.optional = True
    report.run('camera', 'missing', lambda: (pf.FAIL, 'x'))
    report.run('camera', 'broken', lambda: 1 / 0)
    report.run('camera', 'there', lambda: (pf.PASS, 'x'))
    assert [r['status'] for r in report.results] == [pf.FAIL, pf.WARN, pf.WARN, pf.PASS]


def test_preflight_phase_needs():
    assert pf.needs('pick')['perception'] and not pf.needs('pick')['walk']
    assert pf.needs('spread')['walk'] and not pf.needs('spread')['perception']
    assert pf.needs('fetch') == pf.needs('full')
    assert pf.unseen_cloth_result(0)[0] == pf.FAIL and pf.unseen_cloth_result(1)[0] == pf.WARN
    assert not pf.needs('safe')['planning']


def test_preflight_joint_and_stream_checks():
    assert pf.joint_result(['a', 'b'], ['a', 'c'], [], False)[0] == pf.FAIL
    assert pf.joint_result(['a'], ['a'], ['h'], True)[0] == pf.FAIL
    assert pf.joint_result(['a'], ['a'], ['h'], False)[0] == pf.WARN
    assert pf.publisher_result(2, '/joint_states')[0] == pf.WARN
    assert pf.publisher_result(2, '/joint_states', 2)[0] == pf.PASS      # the robot: broadcaster + gear_sonic_controller
    assert pf.publisher_result(0, '/joint_states')[0] == pf.FAIL
    assert pf.age_result(None, .5, 'x')[0] == pf.FAIL
    assert pf.age_result(3.0, .5, 'x')[0] == pf.FAIL
    assert pf.age_result(.1, .5, 'x')[0] == pf.PASS
    # the run itself refuses joint states more than 0.1 s in the future: no READY for those
    assert pf.age_result(-.3, .5, 'x', pf.JOINT_FUTURE_S)[0] == pf.FAIL
    assert pf.age_result(-.05, .5, 'x', pf.JOINT_FUTURE_S)[0] == pf.PASS
    assert pf.depth_format_result('16UC1; compressedDepth png')[0] == pf.PASS
    assert pf.depth_format_result('16UC1; compressedDepth rvl')[0] == pf.FAIL
    assert pf.depth_format_result('rgb8; jpeg')[0] == pf.FAIL


def test_preflight_corners():
    corners = [(0.86, 0.28, -0.10), (0.30, 0.28, -0.10), (0.30, -0.28, -0.10), (0.86, -0.28, -0.10)]
    assert pf.corners_result(corners, 'pelvis', SPEC, WALK)[0] == pf.PASS
    assert pf.corners_result(corners, 'camera', SPEC, WALK)[0] == pf.FAIL
    narrow = [(0.86, 0.1, -0.1), (0.30, 0.1, -0.1), (0.30, -0.1, -0.1), (0.86, -0.1, -0.1)]
    assert pf.corners_result(narrow, 'pelvis', SPEC, WALK)[0] == pf.FAIL


def test_preflight_summary():
    counts, ok = pf.summarize([{'status': pf.PASS}, {'status': pf.WARN}])
    assert ok and counts[pf.WARN] == 1
    assert not pf.summarize([{'status': pf.FAIL}])[1]


def test_preflight_scene_objects_created_by_sequence_only_warn():
    created = pf.sequence_object_ids(SPEC, WALK)
    assert {'floor', 'spread_assumed_legs', SPEC['table_collision_id']} <= created
    # A fresh MoveIt has no floor yet: the sequence adds it at its first scene update.
    assert pf.scene_objects_result([], ['floor'], created, 'spread')[0] == pf.WARN
    assert 'UPDATE HARDWARE SCENE' in pf.scene_objects_result([], ['floor'], created, 'spread')[1]
    assert pf.scene_objects_result([], ['floor'], created, 'safe')[0] == pf.WARN
    assert pf.scene_objects_result(['floor'], ['floor'], created, 'spread')[0] == pf.PASS
    # A manually placed object the sequence does not create must already be there.
    assert pf.scene_objects_result(['floor'], ['floor', 'my_box'], created, 'pick')[0] == pf.FAIL
    manual = {'pick': {'surface': {'estimate': False, 'id': 'pick_surface_estimated'}}}
    assert 'pick_surface_estimated' not in pf.sequence_object_ids(SPEC, manual)


def test_preflight_waits_for_publisher_discovery():
    counts = iter([0, 0, 1])
    spins = []
    assert pf.wait_publishers(lambda: next(counts), spins.append, 3.) == 1
    assert len(spins) == 2
    assert pf.wait_publishers(lambda: 0, lambda t: None, 0.) == 0   # nobody: still 0 -> FAIL upstream


def test_safe_typed_during_a_run_skips_the_menu_and_the_table_question(tmp_path, monkeypatch):
    import g1_measured_spread as m
    from short_words import SafeRequested
    moved = []
    monkeypatch.setattr(m, 'run_safe_pose_now', lambda session: moved.append('safe'))

    def ask(prompt):
        raise AssertionError('asked: ' + prompt)
    assert recover(Session(tmp_path, False), [{}], SafeRequested(), ask=ask) == ['SAFE POSE']
    assert moved == ['safe']


def test_declined_safe_pose_falls_back_to_the_menu(tmp_path, monkeypatch):
    import g1_measured_spread as m
    from short_words import SafeRequested

    def declined(session):
        raise RuntimeError('Safe pose cancelled')
    monkeypatch.setattr(m, 'run_safe_pose_now', declined)
    asked = []
    assert recover(Session(tmp_path, False), [{}], SafeRequested(), ask=lambda p: asked.append(p) or '') == []
    assert len(asked) == 1


def test_safe_pose_notes_the_table_but_refuses_other_contacts():
    from types import SimpleNamespace as NS
    pytest.importorskip('moveit_msgs')
    from g1_safe_pose import JOINTS, SafePose
    cfg = yaml.safe_load((ROOT / 'config/safe_pose.yaml').read_text())
    pose = SafePose.__new__(SafePose)
    pose.cfg = cfg
    pose.validity = NS(wait_for_service=lambda timeout_sec: True, call_async=lambda request: None)
    here = {n: cfg['positions'][n] + .1 for n in JOINTS}

    def contacts(*pairs):
        pose._wait = lambda *a: NS(valid=not pairs, contacts=[NS(contact_body_1=a, contact_body_2=b) for a, b in pairs])
    contacts(('table', 'left_hand'))
    assert pose.check_path(here, may_touch=('table',)) and pose.touched == {'table'}
    with pytest.raises(ValueError):
        pose.check_path(here)
    contacts(('table', 'left_hand'), ('torso', 'left_hand'))
    with pytest.raises(ValueError):
        pose.check_path(here, may_touch=('table',))


def test_back_goes_on_wherever_the_hands_ended():
    from types import SimpleNamespace as NS
    import g1_measured_spread as m
    from g1_spread_cloth import ARMS, PELVIS, WAIST
    names = [*ARMS, *WAIST, PELVIS]
    state = NS(joint_state=NS(name=names, position=[0.] * len(names)))
    walk = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
    session = m.WalkSession.__new__(m.WalkSession)
    session.cfg = {'planning': {'pelvis_height': {'tolerance': .01}, 'position_tolerance': .01}}
    session.check, session.execute = {**m.loose_check(m.execution_check(walk), walk), 'settle_timeout_s': 0.}, 'hardware'
    session.node = NS(fk=lambda *_: ({'left': [.168, 0., 0.]}, {'left': [0., 0., 0., 1.]}))
    session.fresh = lambda: (state, {})
    session.spin = session.require_scene = session.show = lambda *a, **k: None
    goal = (state, {'left': [0., 0., 0.]}, {'left': [0., 0., 0., 1.]}, 0.)
    assert session.settle(*goal, anywhere=True)[2]['grasp_error_m'] == pytest.approx(.168)
    with pytest.raises(ValueError, match='Endpoint mismatch'):
        session.settle(*goal)


def test_table_notice_only_where_the_operator_moves_the_table():
    from g1_measured_spread import table_notice
    seq = {'no_walk': True}
    assert '寄せて' in table_notice(seq, 'SPREAD') and '離して' in table_notice(seq, 'BACK')
    assert not any(table_notice(seq, label) for label in ('PREPARE', 'LOWER', 'RAISE'))
    assert table_notice({}, 'SPREAD') == '' and table_notice({**seq, 'no_cloth': True}, 'BACK') == ''


def test_bent_motion_keeps_its_ends_and_timing_and_matches_its_velocities():
    import numpy as np
    from types import SimpleNamespace as NS
    from g1_measured_spread import bend_through
    a, d, T = np.array([.1, -.4]), np.array([.8, .3]), 2.
    def point(t):          # smooth straight motion from a to a + d
        u = t / T
        return NS(positions=(a + d * (3 * u**2 - 2 * u**3)).tolist(), velocities=(d * (6 * u - 6 * u**2) / T).tolist(),
                  accelerations=(d * (6 - 12 * u) / T**2).tolist())
    times = np.linspace(0, T, 401)
    traj = NS(joint_names=['p', 'q'], points=[point(t) for t in times])
    assert bend_through(traj, {'q': -.15})
    q = np.array([p.positions for p in traj.points])
    v = np.array([p.velocities for p in traj.points])
    acc = np.array([p.accelerations for p in traj.points])
    assert np.allclose(q[0], a) and np.allclose(q[-1], a + d) and np.allclose(q[200], [.5, -.15])
    assert np.abs(np.gradient(q, times, axis=0) - v)[1:-1].max() < 1e-3
    assert np.abs(np.gradient(v, times, axis=0) - acc)[1:-1].max() < 1e-2
    crooked = NS(joint_names=['p', 'q'], points=[NS(positions=x, velocities=[], accelerations=[]) for x in ([0., 0.], [.5, .2], [1., 0.])])
    assert not bend_through(crooked, {'q': 1.}) and crooked.points[1].positions == [.5, .2]


def test_robot_state_is_read_again_until_the_joints_hold_still():
    from g1_spread_cloth import StateMismatch, until_settled
    ticks, answers = iter(range(100)), iter([StateMismatch('Robot moved: L_thumb'), StateMismatch('x'), 'state'])

    def read():
        answer = next(answers)
        if isinstance(answer, Exception):
            raise answer
        return answer
    assert until_settled(read, clock=lambda: next(ticks)) == 'state'

    def never():
        raise StateMismatch('Stale joint state: R_thumb')
    with pytest.raises(RuntimeError, match='No fresh /joint_states.*Stale joint state: R_thumb'):
        until_settled(never, clock=lambda: next(ticks))

    def other():
        raise RuntimeError('Missing collision objects')
    with pytest.raises(RuntimeError, match='Missing'):
        until_settled(other, clock=lambda: next(ticks))
