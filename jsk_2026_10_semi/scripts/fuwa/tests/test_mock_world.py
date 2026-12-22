import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'simulation'))
import mock_world as mw


def test_box_and_mesh_outlines_have_the_twelve_box_edges():
    assert len(mw.box_edges((1., 2., 3.))) == 12
    ends = np.array([[x, y, z] for x in (0, 1) for y in (0, 2) for z in (0, 3)], float)
    faces = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    triangles = [t for a, b, c, d in faces for t in ((a, b, c), (a, c, d))]
    assert len(mw.outline(ends, triangles)) == 12       # no diagonals


def test_points_behind_a_hand_are_not_seen():
    T = np.eye(4)                                        # camera at the origin, looking along z
    depth = np.full((mw.H, mw.W), 1.)
    points = [[0., 0., 1.], [.2, 0., 1.], [5., 0., 1.]]
    u, v = mw.project([points[0]], T, mw.K_DEPTH)[0][0].astype(int)
    depth[v - 3:v + 4, u - 3:u + 4] = .5                 # a hand halfway
    assert mw.seen_from(points, T, mw.K_DEPTH, depth).tolist() == [False, True, False]


def test_drive_turns_and_walks():
    x, y, a = mw.drive((0., 0., 0.), 0., -math.pi / 2, 1.)
    assert mw.drive((x, y, a), .1, 0., 2.) == pytest.approx((0., -.2, -math.pi / 2))
    assert mw.drive((x, y, a), 0., 0., 2., .1) == pytest.approx((.2, 0., -math.pi / 2))      # its left is +x now


def test_cloth_has_a_point_at_each_grip():
    pytest.importorskip('mujoco') if not list(Path('simulation/.venv').glob('lib/python3*')) else None
    from cloth_physics import GRID, cloth_grid, cloth_lines
    points, triangles = cloth_grid(*cloth_lines(.56, .50, .03, .04))
    points = np.array(points)
    for side in (-1, 1):
        assert np.linalg.norm(points - [-.25, side * .21, 0.], axis=1).min() < 1e-9
    assert len(points) == GRID ** 2 and np.ptp(points, axis=0) == pytest.approx([.56, .50, 0.])
    tri = points[np.array(triangles)]
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1).sum() / 2
    assert area == pytest.approx(.56 * .50)
