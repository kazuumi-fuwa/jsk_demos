"""Table edge estimation on depth images ray-cast from simple shapes; no ROS, no simulator."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'perception'))
from table_edge import estimate_table_edges

TABLE = {'table_depth_m': .50, 'table_front_width_m': .60, 'table_rear_width_m': .70,
         'table_height_m': .70, 'pelvis_height_m': .80}
TOP, FLOOR, THICKNESS = -.10, -.80, .03
K = np.array([[430.86, 0, 423.5], [0, 430.86, 239.5], [0, 0, 1.]])
PITCH = math.radians(47.6)
CAM = np.array([.06, .018, .464])
T = np.eye(4)
T[:3, :3] = np.array([[0, -math.sin(PITCH), math.cos(PITCH)], [-1, 0, 0], [0, -math.cos(PITCH), -math.sin(PITCH)]])
T[:3, 3] = CAM
V, U = np.indices((480, 848))
DIRS = np.stack([(U - K[0, 2]) / K[0, 0], (V - K[1, 2]) / K[1, 1], np.ones(U.shape)], -1) @ T[:3, :3].T


def rectangle(origin, a, b):
    """z-depth of the parallelogram origin + s a + t b (0 <= s, t <= 1); inf where missed."""
    origin, a, b = (np.asarray(q, float) for q in (origin, a, b))
    normal = np.cross(a, b)
    slope = DIRS @ normal
    z = ((origin - CAM) @ normal) / np.where(np.abs(slope) < 1e-12, np.nan, slope)
    q = CAM + z[..., None] * DIRS - origin
    s, t = q @ np.linalg.pinv(np.column_stack([a, b])).T[:, 0], q @ np.linalg.pinv(np.column_stack([a, b])).T[:, 1]
    return np.where((z > 0) & (s >= 0) & (s <= 1) & (t >= 0) & (t <= 1), z, np.inf)


def scene(near=.96, yaw_deg=0., y=0., extra=(), top=TOP, table=True):
    """Depth image of a floor, the table (its near edge crosses y = 0 at `near`) and extra rectangles."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    forward, left = np.array([c, s, 0]), np.array([-s, c, 0])
    corner = np.array([near, 0, top]) + left * (y - .30)
    parts = [rectangle([-5, -10, FLOOR], [20, 0, 0], [0, 20, 0]), *(rectangle(*e) for e in extra)]
    if table:
        parts += [rectangle(corner, forward * .5, left * .6),
                  rectangle(corner - [0, 0, THICKNESS], left * .6, [0, 0, THICKNESS])]
    depth = np.min(parts, axis=0)
    return np.where(np.isfinite(depth), depth, 0.)


def hanging_cloth(x, top, bottom=-.35):
    return ([x, -.28, bottom], [0, .56, 0], [0, 0, top - bottom])


def noisy(depth, ratio, missing=0., seed=0):
    rng = np.random.default_rng(seed)
    out = depth * (1 + ratio * rng.standard_normal(depth.shape))
    out[rng.random(depth.shape) < missing] = 0.
    return out


def estimate(depth, **kw):
    return estimate_table_edges(depth, K, T, TABLE, **kw)


def trapezoid(near, y, yaw_deg, extra=()):
    """The real table shape (0.60 m in front, 0.70 m behind), its near-edge midpoint at (near, y)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    forward, left, middle = np.array([c, s, 0]), np.array([-s, c, 0]), np.array([near, y, TOP])
    widths = [.60 + .10 * (i + .5) / 10 for i in range(10)]
    parts = [rectangle([-5, -10, FLOOR], [20, 0, 0], [0, 20, 0]), *(rectangle(*e) for e in extra),
             *(rectangle(middle + forward * .05 * i - left * w / 2, forward * .05, left * w) for i, w in enumerate(widths))]
    depth = np.min(parts, axis=0)
    return np.where(np.isfinite(depth), depth, 0.)


class SidewaysTests(unittest.TestCase):
    def test_middle_of_the_near_edge_however_the_table_stands(self):
        for y, yaw in ((0., 0.), (.12, 10.), (-.20, -12.), (.30, 0.), (-.30, 15.)):
            r = estimate(noisy(trapezoid(.96, y, yaw), .004, .05))
            self.assertLess(abs(r['centre_y_m'] - y), .005, (y, yaw))
            self.assertLess(abs(math.degrees(r['yaw_rad']) - yaw), .8)

    def test_no_middle_when_a_side_is_hidden_or_the_width_is_wrong(self):
        box = ([.80, .20, -.8], [0, .3, 0], [0, 0, .95])          # stands in front of the left side
        self.assertIsNone(estimate(trapezoid(.96, 0., 0., [box]))['centre_y_m'])
        wide = {**TABLE, 'table_front_width_m': .90, 'table_rear_width_m': 1.0}
        self.assertIsNone(estimate_table_edges(trapezoid(.96, 0., 0.), K, T, wide)['centre_y_m'])


class TableEdgeTests(unittest.TestCase):
    def assert_edge(self, value, truth, tol=.006):
        self.assertIsNotNone(value)
        self.assertLess(abs(value - truth), tol)

    def test_open_table_both_edges(self):
        for near in (.7, .8, .96, 1.1):
            r = estimate(scene(near))
            self.assertTrue(r['near_valid'] and r['far_valid'], r)
            self.assert_edge(r['near_m'], near, .003)
            self.assert_edge(r['far_m'], near + .5)
            self.assert_edge(r['near_from_far_m'], near)
            self.assert_edge(r['plane_height_m'], TOP, .001)
            self.assertEqual(r['reason'], '')

    def test_depth_noise_does_not_bias_the_edges(self):
        for seed in range(3):
            r = estimate(noisy(scene(), .02, .05, seed))
            self.assert_edge(r['near_m'], .96)
            self.assert_edge(r['near_from_far_m'], .96)

    def test_table_yaw_and_sideways_shift(self):
        for yaw in (-5, 5):
            r = estimate(noisy(scene(yaw_deg=yaw), .01))
            self.assert_edge(r['near_m'], .96)
            self.assert_edge(r['near_from_far_m'], .96)
            self.assertLess(abs(math.degrees(r['yaw_rad']) - yaw), 1.)
        for y in (-.05, .05):
            self.assert_edge(estimate(scene(y=y))['near_m'], .96)

    def test_height_comes_from_the_plane_not_from_the_configuration(self):
        r = estimate(scene(top=TOP + .05))
        self.assert_edge(r['plane_height_m'], TOP + .05, .001)
        self.assert_edge(r['near_m'], .96)

    def test_hanging_cloth_hides_the_near_edge(self):
        for noise in (0., .02):
            r = estimate(noisy(scene(.8, extra=[hanging_cloth(.45, .25)]), noise))
            self.assertFalse(r['near_valid'])
            self.assertIsNone(r['near_m'])
            self.assertGreater(r['near_bins_occluded'], 12)
            self.assertIn('near edge occluded', r['reason'])
            self.assert_edge(r['near_from_far_m'], .8)

    def test_cloth_hiding_both_edges(self):
        r = estimate(scene(.4, extra=[hanging_cloth(.38, .30)]))
        self.assertFalse(r['near_valid'] or r['far_valid'], r)

    def test_flat_cloth_on_the_table_is_not_the_table(self):
        # Slightly tilted cloth 3 cm above the table, larger than the visible part of the table.
        cloth = ([.05, -.28, TOP + .035], [.38, 0, -.01], [0, .56, 0])
        r = estimate(noisy(scene(.11, extra=[cloth]), .01))
        self.assertFalse(r['near_valid'])
        self.assert_edge(r['near_from_far_m'], .11)
        self.assert_edge(r['plane_height_m'], TOP, .003)

    def test_missing_depth_beyond_an_edge_is_not_evidence_of_an_edge(self):
        depth = scene()
        points = CAM + depth[..., None] * DIRS
        r = estimate(np.where(points[..., 2] < TOP - .001, 0., depth))
        self.assertFalse(r['near_valid'] or r['far_valid'])
        self.assertIn('depth unclear', r['reason'])

    def test_nan_and_inf_count_as_missing(self):
        depth = scene()
        rng = np.random.default_rng(1)
        depth[rng.random(depth.shape) < .05] = np.nan
        depth[rng.random(depth.shape) < .05] = np.inf
        self.assert_edge(estimate(depth)['near_m'], .96)

    def test_no_table_in_view(self):
        for depth in (scene(table=False), scene(near=3.), np.zeros((480, 848)), scene(top=TOP + .2)):
            r = estimate(depth)
            self.assertFalse(r['near_valid'] or r['far_valid'])
            self.assertIsNone(r['near_from_far_m'])
            self.assertEqual(r['reason'], 'no table plane')

    def test_near_edge_below_the_image(self):
        r = estimate(scene(.11))
        self.assertFalse(r['near_valid'])
        self.assertIn('outside image', r['reason'])
        self.assert_edge(r['near_from_far_m'], .11)

    def test_stride_thins_only_the_plane_fit(self):
        self.assert_edge(estimate(scene(), stride=4)['near_m'], .96)


if __name__ == '__main__':
    unittest.main()
