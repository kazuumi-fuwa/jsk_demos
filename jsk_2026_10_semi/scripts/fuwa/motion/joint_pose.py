"""Shared, ROS-independent format and arm-joint validation."""
import math

SUFFIXES = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
            'wrist_roll', 'wrist_pitch', 'wrist_yaw')
GROUPS = {side + '_arm': tuple(side + '_' + name + '_joint' for name in SUFFIXES)
          for side in ('right', 'left')}
GROUPS['both_arms'] = GROUPS['right_arm'] + GROUPS['left_arm']
WAIST = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')
POSE_GROUPS = {**GROUPS, 'both_arms_with_waist': GROUPS['both_arms'] + WAIST}


def validate_pose(data):
    if not isinstance(data, dict) or data.get('version') != 1:
        raise ValueError('Unsupported pose file format')
    group = data.get('group')
    if group not in POSE_GROUPS:
        raise ValueError('Invalid pose group')
    stamp = data.get('stamp')
    if (not isinstance(stamp, dict) or type(stamp.get('sec')) is not int or
            type(stamp.get('nanosec')) is not int or stamp['sec'] < 0 or
            not 0 <= stamp['nanosec'] < 1000000000 or
            stamp['sec'] * 1000000000 + stamp['nanosec'] <= 0):
        raise ValueError('Invalid observation timestamp')
    positions = data.get('positions')
    if not isinstance(positions, dict) or set(positions) != set(POSE_GROUPS[group]):
        raise ValueError('Pose must contain exactly the selected arm joints')
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in positions.values()):
        raise ValueError('Joint positions must be finite numbers')
    return data
