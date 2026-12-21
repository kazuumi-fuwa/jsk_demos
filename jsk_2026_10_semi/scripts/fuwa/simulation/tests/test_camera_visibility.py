import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from camera_visibility import back_project, intrinsics, optical_to_pelvis, project, ros_intrinsics, table_pose


class FrameTests(unittest.TestCase):
    def test_near_edge_line_crosses_the_centre_line_at_near(self):
        for y, yaw in ((0, 0), (.05, 0), (0, .09), (-.05, -.09), (.05, .09)):
            centre, rot = table_pose(.96, .5, y, yaw)
            a, b = (centre + rot @ [-.25, s] for s in (-.3, .3))
            self.assertAlmostEqual(a[0] + (b[0] - a[0]) * (0 - a[1]) / (b[1] - a[1]), .96)
            self.assertAlmostEqual(math.atan2(-(b - a)[0], (b - a)[1]), yaw)

    def test_saved_camera_matches_the_mujoco_projection(self):
        k = intrinsics(848, 480, 430.86)
        p = math.radians(47.6)
        mat = np.column_stack([[0, -1, 0], [math.sin(p), 0, math.cos(p)], [-math.cos(p), 0, math.sin(p)]])
        pos = np.array([.06, .018, 1.264])
        T, K = optical_to_pelvis(pos, mat, .8), ros_intrinsics(k)
        self.assertAlmostEqual(np.linalg.det(T[:3, :3]), 1.)
        point = np.array([.96, .1, .7])
        u, v, depth = project(point, pos, mat, k)
        # Pixel edges in MuJoCo, pixel centres in ROS: half a pixel apart.
        optical = np.array([(u - .5 - K[0, 2]) / K[0, 0], (v - .5 - K[1, 2]) / K[1, 1], 1.]) * depth
        np.testing.assert_allclose(T[:3, :3] @ optical + T[:3, 3], point - [0, 0, .8], atol=1e-9)
        np.testing.assert_allclose(back_project(np.array([u]), np.array([v]), np.array([depth]), pos, mat, k)[0], point)


if __name__ == '__main__':
    unittest.main()
