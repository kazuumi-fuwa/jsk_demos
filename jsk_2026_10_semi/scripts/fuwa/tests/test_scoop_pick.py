"""Scooping pick: geometry, reach and the stand as an obstacle (no ROS)."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
import fetch_cloth as fetch  # noqa: E402
from cloth_pick_stages import load_pick_config, stand_shape  # noqa: E402
from scoop_pick import SIDES, check_hanging, load_scoop, palm_up, ready_pose, scoop_stages, stage_joints  # noqa: E402

OPT = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
SCOOP = load_scoop(OPT['pick'])
OFFSETS = OPT['offsets']
TABLE = {'cloth_length_m': .56, 'cloth_width_m': .56, 'pelvis_height_m': .80}
LIFT = {'left': [.38, .195, .29], 'right': [.38, -.195, .29]}
END_Z = SCOOP['stand_height_m'] - SCOOP['overhang_m'] - .80


def corners(x=SCOOP['target_x_m'], y=0., z=END_Z):
    return {'left': [x, y + .28, z], 'right': [x, y - .28, z]}


def wrists(points, R):
    return {s: np.array(points[s]) - np.array(R[s]) @ OFFSETS[s] for s in SIDES}


def test_palms_up_fingers_forward_and_down():
    for side, k in SIDES.items():
        R = np.array(palm_up(.5, side))
        assert np.allclose(R @ R.T, np.eye(3)) and np.linalg.det(R) == pytest.approx(1.)
        fingers, palm = R[:, 0], R @ [0., -k, 0.]
        assert fingers[0] > .8 and fingers[2] < -.4 and abs(fingers[1]) < 1e-9
        assert palm[2] > .8
        assert np.allclose(palm_up(0., side, 0.), np.eye(3))


def test_hands_go_in_from_below_and_leave_above_the_stand():
    stages = {name: (p, R) for name, p, R, _ in scoop_stages(corners(), SCOOP, OFFSETS, LIFT) if R}
    before, at, pull, high = (wrists(*stages[k]) for k in ('PICK_PREGRASP', 'PICK_SCOOP', 'PICK_PULL', 'PICK_LIFT_MID'))
    top = SCOOP['stand_height_m'] - .80
    for side, k in SIDES.items():
        assert before[side][0] < at[side][0] and before[side][2] < at[side][2] < top
        assert k * at[side][1] == pytest.approx(.28 - SCOOP['inset_side_m'])
        assert pull[side][0] == pytest.approx(at[side][0] - SCOOP['pull_back_m'])
        assert high[side][2] > top + .05
    last = scoop_stages(corners(), SCOOP, OFFSETS, LIFT)[-1]
    assert last[0] == 'PICK_LIFT' and last[1] == LIFT


def test_stages_turn_with_the_cloth():
    a = .08
    c, s = math.cos(a), math.sin(a)
    straight = corners()
    turned = {k: [c * x - s * y, s * x + c * y, z] for k, (x, y, z) in straight.items()}
    p = dict((n, (q, R)) for n, q, R, _ in scoop_stages(straight, SCOOP, OFFSETS, LIFT))['PICK_SCOOP'][0]
    q = dict((n, (q, R)) for n, q, R, _ in scoop_stages(turned, SCOOP, OFFSETS, LIFT))['PICK_SCOOP'][0]
    for side in SIDES:
        x, y, z = p[side]
        assert np.allclose(q[side], [c * x - s * y, s * x + c * y, z])


def test_stand_is_a_top_with_room_below():
    pick = {**load_pick_config(OPT), 'scoop': SCOOP}
    box = stand_shape(corners(), pick, TABLE)
    top = box['center'][2] + box['size'][2] / 2
    assert top == pytest.approx(SCOOP['stand_height_m'] - .80 - pick['surface']['gap_m'])
    assert box['size'][2] == SCOOP['board_m']
    assert box['center'][0] - box['size'][0] / 2 == pytest.approx(SCOOP['target_x_m'])
    solid = stand_shape(corners(), load_pick_config(OPT), TABLE)
    assert solid['center'][2] - solid['size'][2] / 2 == pytest.approx(-.80)


def test_fetch_uses_the_distances_of_the_scoop():
    pick, f, opt = load_pick_config(OPT), fetch.load_fetch(OPT), dict(OPT)
    pick['scoop'] = SCOOP
    fetch.fit_scoop(pick, f, opt, .56)
    assert opt['spacing_m'] < .56 - 2 * SCOOP['inset_side_m'] + 1e-9      # hands do not stretch the cloth
    assert pick['approach']['target_x_m'] == SCOOP['target_x_m'] <= f['view_near_m'] == SCOOP['view_near_m']
    assert f['cloth_height_m'] - .80 == pytest.approx(END_Z)


def test_slipped_cloth_is_noticed():
    check_hanging(corners(z=END_Z + .02), SCOOP, .80)
    with pytest.raises(ValueError, match='slipped'):
        check_hanging(corners(z=END_Z - .06), SCOOP, .80)


def test_config_is_checked():
    for bad in ({'tilt_rad': 2.}, {'ready_wrist_m': [0., -.2, 0.]}, {'overhang_m': None}):
        with pytest.raises(ValueError):
            load_scoop({'scoop': {**OPT['pick']['scoop'], **bad}})
    with pytest.raises(ValueError):
        load_scoop({})


@pytest.mark.parametrize('dx', (-1, 1))
def test_arms_reach_every_stage(dx):
    """Within the distance the approach accepts; needs the robot's URDF."""
    from g1_measured_spread import load_walk, walk_solver
    from g1_spread_cloth import ARMS, WAIST
    if not Path('~/g1_hardware_data/hardware_snapshot/g1.urdf').expanduser().is_file():
        pytest.skip('no URDF')
    import os
    os.chdir(ROOT)
    cfg, opt, _ = load_walk('config/spread_measured.yaml', None, .96, None, 0., None, None)
    solve = walk_solver(cfg, opt)
    points, R = ready_pose(SCOOP, OFFSETS)
    joints, _ = solve(dict.fromkeys(ARMS + WAIST, 0.), [None, None, SCOOP['look_pitch_rad']], points=points, rotations=R)
    for stage in scoop_stages(corners(SCOOP['target_x_m'] + dx * SCOOP['tolerance_m']), SCOOP, OFFSETS, LIFT):
        if stage[1]:
            new, _ = stage_joints(solve, joints, stage, LIFT)
            assert max(abs(new[k] - joints[k]) for k in ARMS) < 1.6, stage[0]
            joints = new
