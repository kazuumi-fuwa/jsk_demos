"""tools/measure_table.py: decisions, and image/TF decoding without any ROS traffic."""
from pathlib import Path
import struct
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import measure_table as mt
import table_edge_reader as reader
from test_table_edge import K, T, TABLE, scene


def frame(near=None, far=None, yaw=0., height=-.10, reason=''):
    return {'near_m': near, 'near_valid': near is not None, 'far_m': far, 'far_valid': far is not None,
            'near_from_far_m': None if far is None else far - .5, 'yaw_rad': yaw, 'plane_height_m': height,
            'reason': reason}


class SummaryTests(unittest.TestCase):
    def test_near_edge_is_preferred_and_median_ignores_one_bad_frame(self):
        s = mt.summarize([frame(.95, 1.46), frame(.951, 1.46), frame(.952, 1.46), frame(1.2, 1.46)], TABLE)
        self.assertEqual(s['source'], 'near edge')
        self.assertAlmostEqual(s['near_m'], .9515)
        self.assertTrue(any('varies' in w for w in s['warnings']))
        self.assertIn('Use: --near-m 0.95', mt.report(s)[-1])

    def test_far_edge_when_the_near_edge_is_hidden(self):
        s = mt.summarize([frame(None, .89, reason='near edge occluded (20/20 bins)')] * 5, TABLE)
        self.assertEqual((s['source'], round(s['near_m'], 3)), ('far edge', .39))
        self.assertEqual(s['reasons'], {'near edge occluded': 5})
        self.assertEqual(s['warnings'], [])

    def test_too_few_valid_frames_give_no_distance(self):
        for good, bad in ((2, 0), (4, 6)):
            s = mt.summarize([frame(.95)] * good + [frame(reason='no table plane')] * bad, TABLE)
            self.assertIsNone(s['near_m'])
            self.assertNotIn('Use:', '\n'.join(mt.report(s)))

    def test_nothing_seen(self):
        s = mt.summarize([dict(frame(reason='no table plane'), yaw_rad=None, plane_height_m=None)] * 5, TABLE)
        self.assertIn('tape measure', mt.report(s)[-1])

    def test_warns_when_edges_or_height_do_not_match_the_configuration(self):
        s = mt.summarize([frame(.95, 1.50, height=-.03)] * 4, TABLE)
        self.assertEqual(len(s['warnings']), 2)

    def test_frames_are_spread_over_the_whole_time(self):
        self.assertEqual(reader.pick_frames(list(range(61)), 4), [0, 20, 40, 60])
        self.assertEqual(reader.pick_frames([1, 2], 4), [1, 2])


class ReaderTests(unittest.TestCase):
    """Callbacks and TF are fed by hand; nothing is published or received."""

    def setUp(self):
        import rclpy
        rclpy.init()
        self.node = mt.make_reader(mt.DEPTH_TOPIC, mt.INFO_TOPIC)
        self.addCleanup(rclpy.try_shutdown)
        self.addCleanup(self.node.destroy_node)

    def feed(self, tf=True):
        from geometry_msgs.msg import TransformStamped
        from scipy.spatial.transform import Rotation
        from sensor_msgs.msg import CameraInfo, CompressedImage
        msg = CompressedImage(format='16UC1; compressedDepth png')
        msg.header.frame_id = 'optical'
        msg.header.stamp.sec = 100
        png = cv2.imencode('.png', np.round(scene() * 1000).astype(np.uint16))[1].tobytes()
        msg.data = struct.pack('=iff', 0, 0., 0.) + png
        self.node.source.info = CameraInfo(height=480, width=848, k=K.ravel().tolist())
        if tf:
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = 'pelvis', 'optical'
            o, r = t.transform.translation, t.transform.rotation
            o.x, o.y, o.z = T[:3, 3]
            r.x, r.y, r.z, r.w = Rotation.from_matrix(T[:3, :3]).as_quat()
            self.node.source.tf_buffer.set_transform_static(t, 'test')
        return msg

    def test_message_to_distance(self):
        depth, k, pose = self.node.source.frame(self.feed(), .001)
        np.testing.assert_allclose(pose, T, atol=1e-9)
        s = mt.summarize(reader.estimate_frames([(depth, k, pose)] * 3, TABLE), TABLE)
        self.assertLess(abs(s['near_m'] - .96), .005)

    def test_missing_tf_and_wrong_image_size_are_reported(self):
        with self.assertRaisesRegex(ValueError, 'no TF'):
            self.node.source.frame(self.feed(tf=False), .001)
        msg = self.feed()
        self.node.source.info.width = 640
        with self.assertRaisesRegex(ValueError, 'camera_info'):
            self.node.source.frame(msg, .001)

    def test_publishes_nothing_of_its_own(self):
        topics = {p.topic_name if hasattr(p, 'topic_name') else p.topic for p in self.node.publishers}
        self.assertLessEqual(topics, {'/parameter_events', '/rosout'})


if __name__ == '__main__':
    unittest.main()
