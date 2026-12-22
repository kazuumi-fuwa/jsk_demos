"""Head-camera estimate of the table distance for the spread sequence (hardware execution only).

Only ever proposes a value: it is used after the operator types CAMERA (or confirms the
walk that is based on it). Whatever goes wrong here is printed and answered with "no
estimate", which leaves the sequence with the tape measurement it had before.
"""
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'perception'))

MAX_FRAMES = 10
WINDOW_S = 1.0               # images used for one estimate; also the oldest that CAMERA may accept
REPEAT_TOLERANCE_M = 0.01    # CAMERA measures again and must find the displayed value
EXPECTED_TOLERANCE_M = 0.10  # further from the commanded distance: another surface, or a bad walk
LOWER_TOLERANCE_M = 0.02
DEPTH_SCALE = 0.001
MAX_DELAY_S = 10.            # how late an image may arrive


def side_text(y_m):
    return f'{abs(y_m) * 100:.1f} cm to the {"left" if y_m >= 0 else "right"}'


def choose(summary, table_y_m, expected_m):
    """Summary of several frames -> {'near_m', 'offer', 'text', 'yaw_rad', 'centre_y_m'} for the operator.

    near_m is at the near-edge midpoint, like the tape measurement. offer: it may be used.
    """
    near = summary['near_m']
    if near is None:
        why = ', '.join(summary['reasons']) or 'too few valid frames'
        return {'near_m': None, 'offer': False, 'text': f'no estimate ({why})'}
    # The edges are measured at pelvis y = 0; the entered distance is at the table's middle.
    centre = summary.get('centre_y_m')
    near -= (table_y_m if centre is None else centre) * math.tan(math.radians(summary['yaw_deg']))
    part = summary['near'] if summary['source'] == 'near edge' else summary['near_from_far']
    text = f'near {near:.3f} m ({summary["source"]}, valid {part["valid"]}/{part["frames"]} frames)'
    if centre is not None:
        text += f', middle {side_text(centre)}'
    problem = None
    if abs(near - expected_m) > EXPECTED_TOLERANCE_M:
        problem = f'{near - expected_m:+.3f} m from the expected distance; another surface, or a bad walk?'
    elif part['spread_m'] > REPEAT_TOLERANCE_M:
        problem = f'varies by {part["spread_m"]:.3f} m'
    elif summary['warnings']:
        problem = '; '.join(summary['warnings'])
    if problem:
        text += f' - NOT usable: {problem}'
    return {'near_m': round(near, 4), 'offer': problem is None, 'text': text,
            'yaw_rad': math.radians(summary['yaw_deg']), 'centre_y_m': centre}


class TableEdgeReader:
    """Buffers depth images on the sequence node and estimates on request."""

    def __init__(self, node, table):
        from table_edge_reader import DepthSource
        self.node, self.table = node, table
        self.source = DepthSource(node, maxlen=60)

    def latest(self, expected_m, max_age_s=WINDOW_S):
        """Estimate from the images that arrive during the next max_age_s; never raises."""
        try:
            return self._measure(expected_m, max_age_s)
        except Exception as exc:  # a camera fault must not stop the sequence
            return {'near_m': None, 'offer': False, 'text': f'no estimate ({type(exc).__name__}: {exc})'}

    def _measure(self, expected_m, seconds):
        import rclpy
        from robot_clock import robot_now_ns
        from table_edge_reader import estimate_frames, summarize
        # Only images TAKEN from now on (nothing seen before the robot stopped). They may arrive seconds
        # late over a busy network, so wait for them instead of judging by the time of arrival.
        since = robot_now_ns(self.node)
        taken = lambda m: m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        self.source.messages.clear()
        end = time.monotonic() + seconds + MAX_DELAY_S
        fresh, delay, done = [], 0., None
        while time.monotonic() < (end if done is None else min(end, done)):
            rclpy.spin_once(self.node, timeout_sec=.05)
            messages = [m for _, m in self.source.messages]
            if messages:
                delay = (robot_now_ns(self.node) - taken(messages[-1])) / 1e9
            fresh = [m for m in messages if since <= taken(m) <= since + int(seconds * 1e9)]
            if done is None and messages and taken(messages[-1]) >= since + int(seconds * 1e9):
                done = time.monotonic() + .2      # a little longer for the TF of the last images
        if not self.source.messages or self.source.info is None:
            raise RuntimeError('no depth images')
        if delay > 1.:
            print(f'The camera images arrive {delay:.1f} s late (busy network? close rqt and RViz views of images).',
                  flush=True)
        if not fresh:
            raise RuntimeError(f'depth images have old time stamps ({delay:.1f} s)')
        frames, errors = self.source.frames(fresh, MAX_FRAMES, DEPTH_SCALE)
        if not frames:
            raise RuntimeError(next(iter(errors), 'no usable image'))
        table = {k: self.table[k] for k in ('table_depth_m', 'table_height_m', 'pelvis_height_m',
                                            'table_front_width_m', 'table_rear_width_m')}
        return choose(summarize(estimate_frames(frames, table), table), self.table['table_center_y_m'], expected_m)


def make_table_reader(node, cfg, execute):
    """Reader for an executed hardware (or simulated --fetch or --handover) sequence, else None."""
    seq = cfg.get('sequence') or {}
    simulated = execute == 'simulation' and (seq.get('fetch') or seq.get('align'))  # simulation/mock_world.py
    if not (execute == 'hardware' or simulated) or not cfg.get('sequence') or cfg.get('no_spread_table') or not seq.get('camera', True):
        return None
    try:
        return TableEdgeReader(node, cfg['measured_table'])
    except Exception as exc:
        print(f'Table camera unavailable ({type(exc).__name__}: {exc}); measure with a tape.', flush=True)
        return None


def confirm_repeat(reader, shown, expected_m):
    """CAMERA typed: measure again now. Returns the shown value; raises ValueError if it no longer holds."""
    again = reader.latest(expected_m)
    if not again['offer']:
        raise ValueError(f'CAMERA not accepted: {again["text"]}')
    if abs(again['near_m'] - shown['near_m']) > REPEAT_TOLERANCE_M:
        raise ValueError(f'CAMERA not accepted: now {again["near_m"]:.3f} m, displayed {shown["near_m"]:.3f} m')
    return shown['near_m']


def checkpoint(step, near, nominal):
    """Near-edge distance at which to stop and measure during this walk, or None to walk in one go."""
    value = step.get('camera_checkpoint_near_m')
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('camera_checkpoint_near_m must be a number')
    # Both parts must be real walks; otherwise the stop gains nothing.
    return float(value) if near - value >= .05 and value - nominal >= .05 else None


def rest_distance(at_checkpoint, checkpoint_m, nominal):
    """Distance still to walk after the checkpoint: measured if usable, else as commanded."""
    measured = at_checkpoint['near_m'] if at_checkpoint['offer'] else checkpoint_m
    return round(measured - nominal, 4)


def measure_start(table, topic_timeout_s=40.):
    """--near-m camera: one estimate before the sequence starts, on its own short-lived node."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from robot_clock import clock_of, observe
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('g1_spread_table_camera')
    try:
        reader = TableEdgeReader(node, table)
        # This node has no other use for the joints: they tell how far the robot's clock is off.
        node.create_subscription(JointState, '/joint_states', lambda m: observe(
            node, m.header.stamp.sec * 10**9 + m.header.stamp.nanosec), qos_profile_sensor_data)
        end = time.monotonic() + topic_timeout_s
        while time.monotonic() < end and not (reader.source.messages and reader.source.info is not None
                                                and clock_of(node).ahead_ns is not None):
            rclpy.spin_once(node, timeout_sec=.1)
        # On the robot's network the connection itself can take many seconds.
        waited = [name for name, there in (('depth image', reader.source.messages), ('camera_info', reader.source.info),
                                           ('/joint_states', clock_of(node).ahead_ns is not None)) if not there]
        if waited:
            return {'near_m': None, 'offer': False,
                    'text': f'no estimate (nothing received in {topic_timeout_s:.0f} s: {", ".join(waited)})'}
        return reader.latest(table['initial_near_m'], 2.)
    finally:
        node.destroy_node()
        rclpy.shutdown()
