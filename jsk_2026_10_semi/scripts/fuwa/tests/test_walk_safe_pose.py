"""Offline tests for script walking and the safe pose (no ROS graph, no robot)."""
from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
from g1_base_walk import walk_plan
from g1_measured_spread import correction_distance, load_walk
from g1_safe_pose import JOINTS, arm_goal, interpolated, load_safe_pose, motion_summary

SAFE = ROOT / 'config/safe_pose.yaml'
URDF = Path('~/g1_hardware_data/hardware_snapshot/g1.urdf').expanduser()


def test_walk_plan_time_and_direction():
    assert walk_plan(0.57, 0.10) == pytest.approx((0.10, 5.7))
    assert walk_plan(-0.03, 0.10) == pytest.approx((-0.10, 0.3))
    assert walk_plan(0.0005, 0.10) == (0., 0.)


@pytest.mark.parametrize('distance,speed,limit', [
    (0.5, 0.3, 0.2),   # above the configured cap
    (0.5, 1.5, 2.0),   # above the reference hard cap 1.2 m/s
    (1.5, 0.1, 0.2),   # too far for one command
    (0.5, 0.0, 0.2),
    (float('nan'), 0.1, 0.2),
])
def test_walk_plan_rejects(distance, speed, limit):
    with pytest.raises(ValueError):
        walk_plan(distance, speed, limit)


def test_correction_distance():
    assert correction_distance('0.43', 0.39) == pytest.approx(0.04)
    assert correction_distance('0.36 0.01', 0.39) == pytest.approx(-0.03)
    assert correction_distance('', 0.39) is None
    assert correction_distance('abc', 0.39) is None
    assert correction_distance('1.5', 0.39) is None  # typo, never walk 1.1 m


def test_spread_config_has_valid_base_walk():
    opt = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
    assert opt['base_walk']['speed_m_s'] <= opt['base_walk']['max_speed_m_s'] <= 0.2


@pytest.mark.skipif(not URDF.is_file(), reason='hardware URDF snapshot not available')
def test_reference_safe_pose_within_urdf_limits():
    cfg = load_safe_pose(SAFE, URDF)
    assert cfg['positions']['left_elbow_joint'] == pytest.approx(1.14)
    assert list(cfg['positions']) == list(JOINTS)


def test_safe_pose_rejects_missing_joint(tmp_path):
    data = yaml.safe_load(SAFE.read_text())
    del data['positions']['right_wrist_yaw_joint']
    path = tmp_path / 'bad.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='right_wrist_yaw_joint'):
        load_safe_pose(path, None)


def test_duration_scales_with_largest_move_and_goal_shape():
    cfg = load_safe_pose(SAFE, None)
    near = dict(cfg['positions'], left_elbow_joint=1.0)    # 0.14 rad away -> minimum 3 s
    far = dict(cfg['positions'], left_elbow_joint=-0.36)   # 1.5 rad away -> 3 s at 0.5 rad/s
    assert motion_summary(near, cfg)[1] == pytest.approx(3.0)
    far['right_elbow_joint'] = -0.75                       # 2.0 rad -> 4 s
    assert motion_summary(far, cfg)[1] == pytest.approx(4.0)
    samples = interpolated(far, cfg)
    assert len(samples) == 40 and samples[-1] == pytest.approx(cfg['positions'])
    goal, duration = arm_goal(far, cfg)
    first, last = goal.trajectory.points
    assert list(goal.trajectory.joint_names) == list(JOINTS)
    assert first.positions[JOINTS.index('right_elbow_joint')] == pytest.approx(-0.75)
    assert first.time_from_start.nanosec == 100_000_000
    assert last.time_from_start.sec == 4 and last.positions == pytest.approx(list(cfg['positions'].values()))


def test_reverse_actions_mirror_forward_sequence():
    from g1_measured_spread import reverse_actions
    opt = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
    labels = ['START', 'PREPARE', 'LIFT', 'LOWER', 'SPREAD_1', 'SPREAD_2', 'SPREAD_3', 'SPREAD']
    actions = reverse_actions(opt, [{'label': l} for l in labels])
    summary = [(k, i['label'] if k == 'arm' else i['name'], x) for k, i, x in actions]
    assert summary == [
        ('arm', 'SPREAD_3', 'RETURN_1'), ('arm', 'SPREAD_2', 'RETURN_2'), ('arm', 'SPREAD_1', 'RETURN_3'),
        ('arm', 'LOWER', 'RETURN_4'), ('walk', 'DRAW', pytest.approx(0.39)), ('arm', 'LIFT', 'RETURN_5'),
        ('walk', 'APPROACH', pytest.approx(0.96)), ('arm', 'PREPARE', 'RETURN_6'), ('arm', 'START', 'RETURN_7')]


def test_load_walk_requires_base_walk(tmp_path):
    opt = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
    opt['base_walk']['speed_m_s'] = 0.5
    path = tmp_path / 'walk.yaml'
    path.write_text(yaml.safe_dump(opt))
    import os
    cwd = os.getcwd()
    os.chdir(ROOT)
    try:
        with pytest.raises(ValueError):
            load_walk('config/spread_measured.yaml', str(path), 0.96, None, 0., None, None)
    finally:
        os.chdir(cwd)
