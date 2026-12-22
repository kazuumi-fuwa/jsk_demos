"""Head-camera depth images -> distance to the spread table, over several frames.

Shared by tools/measure_table.py and motion/table_camera.py. Subscribes only.
ROS is imported when a DepthSource is made, so the decisions can be tested without it.
"""
import collections
import time

import numpy as np

if __package__:
    from .table_edge import estimate_table_edges
else:
    from table_edge import estimate_table_edges

DEPTH_TOPIC = '/head_camera/d435/depth/image_rect_raw/compressedDepth'
INFO_TOPIC = '/head_camera/d435/depth/camera_info'
PELVIS = 'pelvis'
MIN_VALID = 3
MIN_VALID_RATIO = 0.5
MAX_SPREAD_M = 0.01
MAX_EDGE_DISAGREEMENT_M = 0.015
MAX_HEIGHT_OFFSET_M = 0.05


# ------------------------------------------------------------ pure decisions
def summarize_edge(results, key):
    """Median, max - min and count of the frames where `key` was measured."""
    values = [r[key] for r in results if r[key] is not None]
    enough = len(values) >= max(MIN_VALID, MIN_VALID_RATIO * len(results))
    return {'median_m': float(np.median(values)) if values else None,
            'spread_m': float(max(values) - min(values)) if values else None,
            'valid': len(values), 'frames': len(results), 'usable': enough}


def summarize(results, table):
    """Per-frame estimates -> distance to use (near edge first, else far edge), its source and warnings."""
    near, far = summarize_edge(results, 'near_m'), summarize_edge(results, 'far_m')
    from_far = summarize_edge(results, 'near_from_far_m')
    out = {'near': near, 'far': far, 'near_from_far': from_far, 'near_m': None, 'source': None, 'warnings': []}
    for name, part in (('near edge', near), ('far edge', from_far)):
        if part['usable']:
            if out['source'] is None:
                out['near_m'], out['source'] = part['median_m'], name
            if part['spread_m'] > MAX_SPREAD_M:
                out['warnings'].append(f'{name} varies by {part["spread_m"] * 100:.1f} cm between frames; '
                                       'is the robot or the table moving?')
    if near['usable'] and from_far['usable']:
        gap = from_far['median_m'] - near['median_m']
        if abs(gap) > MAX_EDGE_DISAGREEMENT_M:
            out['warnings'].append(f'the two edges disagree by {gap * 100:+.1f} cm; check table_depth_m '
                                   f'({table["table_depth_m"]:.3f}) and that this is the spread table')
    centre = summarize_edge([{'centre_y_m': None, **r} for r in results], 'centre_y_m')
    out['centre_y_m'] = centre['median_m'] if centre['usable'] and centre['spread_m'] <= 2 * MAX_SPREAD_M else None
    # Yaw and height only from frames that measured an edge.
    seen = [r for r in results if r['near_valid'] or r['far_valid']]
    out['yaw_deg'] = float(np.degrees(np.median([r['yaw_rad'] for r in seen]))) if seen else None
    out['table_top_m'] = float(np.median([r['plane_height_m'] for r in seen])) if seen else None
    if seen:
        offset = out['table_top_m'] - (table['table_height_m'] - table['pelvis_height_m'])
        if abs(offset) > MAX_HEIGHT_OFFSET_M:
            out['warnings'].append(f'table top is {offset * 100:+.1f} cm from the configured height; '
                                   'check table_height_m and pelvis_height_m')
    out['reasons'] = dict(collections.Counter(r['reason'].split(' (')[0] for r in results if r['reason']).most_common(3))
    return out


def pick_frames(frames, limit):
    """At most `limit` frames, evenly spaced in time."""
    if len(frames) <= limit:
        return list(frames)
    return [frames[i] for i in np.linspace(0, len(frames) - 1, limit).round().astype(int)]


def to_metres(encoding, depth, scale):
    return depth * scale if encoding == '16UC1' else np.asarray(depth, dtype=float)


# ------------------------------------------------------------ ROS (subscriptions only)
class DepthSource:
    """Buffers depth images on an existing node; decoding happens only when a frame is asked for."""

    def __init__(self, node, depth_topic=DEPTH_TOPIC, info_topic=INFO_TOPIC, maxlen=None):
        from cv_bridge import CvBridge
        from rclpy.duration import Duration
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo
        from tf2_ros import Buffer, TransformListener
        from camera_images import image_type
        self.messages, self.info = collections.deque(maxlen=maxlen), None    # (arrival, message)
        self.bridge = CvBridge()
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = TransformListener(self.tf_buffer, node)
        node.create_subscription(image_type(depth_topic), depth_topic,
                                 lambda m: self.messages.append((time.monotonic(), m)), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, info_topic, lambda m: setattr(self, 'info', m),
                                 qos_profile_sensor_data)

    def frame(self, msg, scale):
        """(depth in metres, K, 4x4 pelvis <- optical at the image time). Raises ValueError."""
        from rclpy.time import Time
        from tf2_ros import TransformException
        from camera_images import decode_depth
        from cloth_corners_3d_node import matrix_of
        encoding, depth = decode_depth(msg, self.bridge)
        if depth.shape != (self.info.height, self.info.width):
            raise ValueError(f'depth {depth.shape} does not match camera_info '
                             f'({self.info.height}, {self.info.width})')
        try:
            tf = self.tf_buffer.lookup_transform(PELVIS, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except TransformException as exc:
            raise ValueError(f'no TF {PELVIS} <- {msg.header.frame_id}: {exc}') from None
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = matrix_of(tf)
        return to_metres(encoding, depth, scale), np.array(self.info.k).reshape(3, 3), T

    def frames(self, messages, limit, scale):
        """Decoded frames of at most `limit` messages, and a Counter of why others were skipped."""
        frames, errors = [], collections.Counter()
        for msg in pick_frames(messages, limit):
            try:
                frames.append(self.frame(msg, scale))
            except ValueError as exc:
                errors[str(exc)] += 1
        return frames, errors


def estimate_frames(frames, table):
    return [estimate_table_edges(*f, table) for f in frames]
