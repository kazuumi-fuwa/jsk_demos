#!/usr/bin/env python3
"""Return G1 to the safe pose, ported from the reference safety.py
(Nyomonyomo6543/jsk_demos, scripts/wada/refactoring): close both hands, then
send the 17 waist+arm joints of config/safe_pose.yaml as a two-point
FollowJointTrajectory (current pose, then the safe pose) directly to the
controller. No MoveIt planning: the path is a straight line in joint space.

Additions to the reference: the duration grows with the largest joint motion
(>= 3 s), and when MoveIt's /check_state_validity is available the straight
joint path is checked against the current Planning Scene before sending.

  python3 motion/g1_safe_pose.py --mode hardware            # show the motion only
  python3 motion/g1_safe_pose.py --mode hardware --execute  # type SAFE POSE to move
"""
import argparse
import math
from pathlib import Path
import sys
import time

import yaml

JOINTS = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint',
          'left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_shoulder_yaw_joint',
          'left_elbow_joint', 'left_wrist_roll_joint', 'left_wrist_pitch_joint', 'left_wrist_yaw_joint',
          'right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
          'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint')
HAND_JOINTS = {
    'right': ['R_thumb_proximal_yaw_joint', 'R_thumb_proximal_pitch_joint', 'R_index_proximal_joint',
              'R_middle_proximal_joint', 'R_ring_proximal_joint', 'R_pinky_proximal_joint'],
}
HAND_JOINTS['left'] = [n.replace('R_', 'L_', 1) for n in HAND_JOINTS['right']]
URDF = '~/g1_hardware_data/hardware_snapshot/g1.urdf'


def load_safe_pose(path='config/safe_pose.yaml', urdf=URDF):
    cfg = yaml.safe_load(Path(path).read_text())
    pos = cfg.get('positions') or {}
    if set(pos) != set(JOINTS):
        raise ValueError(f'safe pose must list exactly the 17 waist/arm joints; '
                         f'missing {sorted(set(JOINTS) - set(pos))}, extra {sorted(set(pos) - set(JOINTS))}')
    cfg['positions'] = {k: float(pos[k]) for k in JOINTS}
    if not all(math.isfinite(v) for v in cfg['positions'].values()):
        raise ValueError('safe pose has non-finite values')
    for key in ('min_duration_s', 'max_joint_speed_rad_s', 'path_check_step_rad', 'final_joint_tolerance_rad'):
        if not (isinstance(cfg.get(key), (int, float)) and math.isfinite(cfg[key]) and cfg[key] > 0):
            raise ValueError(f'{key} must be positive')
    if cfg['max_joint_speed_rad_s'] > 1.0:
        raise ValueError('max_joint_speed_rad_s above 1.0 rad/s')
    if urdf and Path(urdf).expanduser().is_file():
        from g1_spread_cloth import urdf_limits
        for name, (lo, hi) in urdf_limits(urdf, JOINTS).items():
            if not lo <= cfg['positions'][name] <= hi:
                raise ValueError(f'safe pose {name}={cfg["positions"][name]} outside URDF [{lo}, {hi}]')
    return cfg


def motion_summary(current, cfg):
    """current: name -> position. Returns (deltas, duration_s)."""
    missing = [n for n in JOINTS if n not in current]
    if missing:
        raise ValueError('No current position for ' + ', '.join(missing))
    deltas = {n: cfg['positions'][n] - current[n] for n in JOINTS}
    largest = max(abs(d) for d in deltas.values())
    return deltas, max(cfg['min_duration_s'], largest / cfg['max_joint_speed_rad_s'])


def interpolated(current, cfg):
    """Straight joint-space samples from current to the safe pose (excluding the start)."""
    deltas, _ = motion_summary(current, cfg)
    count = max(1, math.ceil(max(abs(d) for d in deltas.values()) / cfg['path_check_step_rad']))
    return [{n: current[n] + deltas[n] * i / count for n in JOINTS} for i in range(1, count + 1)]


def arm_goal(current, cfg):
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    _, duration = motion_summary(current, cfg)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(JOINTS)
    for seconds, values in ((0.1, current), (duration, cfg['positions'])):
        point = JointTrajectoryPoint()
        point.positions = [float(values[n]) for n in JOINTS]
        point.time_from_start = Duration(sec=int(seconds), nanosec=int(round((seconds % 1) * 1e9)))
        goal.trajectory.points.append(point)
    return goal, duration


class SafePose:
    """Works on any rclpy node. `joints()` must return name -> position (fresh)."""

    def __init__(self, node, cfg, mode, joints):
        from control_msgs.action import FollowJointTrajectory
        from moveit_msgs.srv import GetStateValidity
        from rclpy.action import ActionClient
        self.node, self.cfg, self.mode, self.joints = node, cfg, mode, joints
        self.controller = cfg['controllers'][mode]
        self.arm = ActionClient(node, FollowJointTrajectory, f'/{self.controller}/follow_joint_trajectory')
        hands = cfg['hands']
        self.hands = {s: ActionClient(node, FollowJointTrajectory, hands[f'{s}_action'])
                      for s in ('right', 'left')} if hands.get('close_first') else {}
        self.validity = node.create_client(GetStateValidity, '/check_state_validity')

    def _wait(self, future, timeout, label):
        import rclpy
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)
        if not future.done():
            raise RuntimeError(label + ' timed out')
        return future.result()

    def check_path(self, current, full_state=None, may_touch=()):
        """Returns the number of checked samples, or None when MoveIt is unavailable.
        may_touch: objects whose contacts are only noted (self.touched), not refused."""
        self.touched = set()
        from moveit_msgs.msg import RobotState
        from moveit_msgs.srv import GetStateValidity
        if not self.validity.wait_for_service(timeout_sec=2.0):
            return None
        base = dict(full_state or current)
        samples = interpolated(current, self.cfg)
        for i, sample in enumerate(samples, 1):
            base.update(sample)
            state = RobotState()
            state.joint_state.name = list(base)
            state.joint_state.position = [float(v) for v in base.values()]
            request = GetStateValidity.Request(robot_state=state)
            response = self._wait(self.validity.call_async(request), 5.0, 'State validity')
            if not response.valid:
                pairs = [{c.contact_body_1, c.contact_body_2} for c in response.contacts]
                if pairs and all(pair & set(may_touch) for pair in pairs):
                    self.touched.update(*(pair & set(may_touch) for pair in pairs))
                    continue
                contacts = [(c.contact_body_1, c.contact_body_2) for c in response.contacts if not {c.contact_body_1, c.contact_body_2} & set(may_touch)][:5]
                raise ValueError(f'Straight joint path to the safe pose collides at sample '
                                 f'{i}/{len(samples)}: {contacts}')
        return len(samples)

    def _cancel(self, handle, label):
        """Request cancellation and wait for the server to acknowledge it (the
        request alone may never leave the process if the node is torn down)."""
        try:
            response = self._wait(handle.cancel_goal_async(), 3.0, label + ' cancel')
            if response.goals_canceling:
                print(f'{label}: cancellation acknowledged; verify the robot stopped', flush=True)
                return True
            print(f'{label}: server did not acknowledge cancellation', flush=True)
        except BaseException as exc:  # includes a second Ctrl+C
            print(f'{label}: cancellation not confirmed ({exc})', flush=True)
        print('Cannot confirm the motion stopped: use the physical stop procedure.', flush=True)
        return False

    def _send(self, client, goal, timeout, label):
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'{label}: action server unavailable')
        handle = self._wait(client.send_goal_async(goal), 5.0, label + ' goal')
        if not handle.accepted:
            raise RuntimeError(label + ' goal rejected')
        try:
            result = self._wait(handle.get_result_async(), timeout, label)
        except BaseException:
            self._cancel(handle, label)
            raise
        if result.result.error_code != 0:
            raise RuntimeError(f'{label} failed: error_code {result.result.error_code} '
                               f'{result.result.error_string}')

    def close_hands(self):
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        h = self.cfg['hands']
        for side, client in self.hands.items():
            if self.mode == 'simulation' and not client.wait_for_server(timeout_sec=1.0):
                print(f'simulation: no {side} hand controller; hand close skipped', flush=True)
                continue
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = HAND_JOINTS[side]
            point = JointTrajectoryPoint(positions=[float(v) for v in h['positions']])
            point.time_from_start = Duration(sec=int(h['duration_s']),
                                             nanosec=int(round((h['duration_s'] % 1) * 1e9)))
            goal.trajectory.points = [point]
            self._send(client, goal, h['duration_s'] + 10.0, f'{side} hand close')

    def require_unmoved(self, reference, since, tolerance=.03):
        now = self.joints()
        moved = max(abs(now[n] - reference[n]) for n in JOINTS)
        if moved > tolerance:
            raise RuntimeError(f'Robot moved {moved:.3f} rad since {since}; nothing sent, run again')
        return now

    def run(self, confirm, full_state=None, allow_unchecked=None, operator_clears=()):
        """Show, check, confirm, then close hands and move. confirm(phrase) -> bool.
        operator_clears: the table; the operator confirms that nothing is in the way (safe typed during a run)."""
        current = self.joints()
        deltas, duration = motion_summary(current, self.cfg)
        print(f'SAFE POSE via {self.controller}: {duration:.1f} s, largest change '
              f'{max(abs(d) for d in deltas.values()):.3f} rad', flush=True)
        for name in JOINTS:
            print(f'  {name:28s} {current[name]:+.3f} -> {self.cfg["positions"][name]:+.3f}', flush=True)
        checked = self.check_path(current, full_state, operator_clears)
        if checked is None:
            print('WARNING: /check_state_validity unavailable; the joint path is NOT collision-checked', flush=True)
            if not (allow_unchecked or confirm)('SAFE POSE UNCHECKED'):
                raise RuntimeError('Unchecked safe pose cancelled')
        else:
            print(f'Joint path collision-free in the current Planning Scene ({checked} samples). '
                  'This is only as good as the scene: the table pose there must match reality '
                  '(cloth and unmodelled objects are not checked).', flush=True)
        if confirm is None:
            return False
        if operator_clears:
            if self.touched:
                print('\n!!! 登録してある位置に机があると、腕が机に当たります。机をどけてください（最初から置いていなければそのままで OK）。\n'
                      '    机をどけられないときは safe 以外を打ち、次のメニューで back（来た道を戻る）。', flush=True)
            print('\n=== 両腕の周りに、人・机・障害物がないことを確認したら、もう一度 safe と打ってください。'
                  '両手を閉じて、すぐ動きます。 ===', flush=True)
        if not confirm('SAFE POSE'):
            raise RuntimeError('Safe pose cancelled')
        if operator_clears:
            # Tired arms sink while the operator looks round: check again from the present posture.
            current = self.joints()
            noted = set(self.touched)
            if self.check_path(current, full_state, operator_clears) is None:
                raise RuntimeError('The path could not be checked again')
            if self.touched - noted:
                raise RuntimeError('The arms moved and the path now meets the table; type safe again')
        else:
            self.require_unmoved(current, 'the safe pose was checked')
        self.close_hands()
        # The checked path starts at `current`; refuse if the arms drifted while the hands closed.
        now = self.require_unmoved(current, 'before the hands closed')
        goal, duration = arm_goal(now, self.cfg)
        self._send(self.arm, goal, duration + 10.0, 'safe pose')
        final = self.joints()
        error = max(abs(final[n] - self.cfg['positions'][n]) for n in JOINTS)
        print(f'SAFE POSE reached; max joint error {error:.3f} rad', flush=True)
        if self.mode == 'simulation' and error > self.cfg['final_joint_tolerance_rad']:
            raise RuntimeError(f'Safe pose joint error {error:.3f} rad')
        return True


def main():
    import os
    import select
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--mode', choices=['simulation', 'hardware'], required=True)
    p.add_argument('--execute', action='store_true', help='Move after typing SAFE POSE (default: show only)')
    p.add_argument('--config', default='config/safe_pose.yaml')
    args = p.parse_args()
    from g1_spread_scene import validate_mode
    validate_mode(args.mode, os.environ)
    cfg = load_safe_pose(args.config)

    rclpy.init()
    node = rclpy.create_node('g1_safe_pose')
    latest = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: latest.update(zip(m.name, m.position)), qos_profile_sensor_data)

    def joints():
        latest.clear()
        end = time.monotonic() + 3.0
        while time.monotonic() < end and not all(n in latest for n in JOINTS):
            rclpy.spin_once(node, timeout_sec=.05)
        if not all(n in latest for n in JOINTS):
            raise RuntimeError('No fresh /joint_states with all waist/arm joints')
        return dict(latest)

    def confirm(phrase):
        if not sys.stdin.isatty():
            raise RuntimeError('Execution requires an interactive terminal')
        print(f'Type {phrase!r} to continue, anything else cancels:', flush=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            if select.select([sys.stdin], [], [], 0)[0]:
                return sys.stdin.readline().strip() == phrase
        return False

    try:
        runner = SafePose(node, cfg, args.mode, joints)
        full = joints()
        runner.run(confirm if args.execute else None, full_state=full,
                   allow_unchecked=None if args.execute else (lambda _: True))
        if not args.execute:
            print('PLAN ONLY: nothing sent. Add --execute to move.', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('Interrupted. A cancellation was requested for any active goal (see the message above); '
              'verify the robot stopped.', file=sys.stderr)
        sys.exit(130)
    except (ValueError, RuntimeError, OSError, KeyError, yaml.YAMLError) as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(1)
