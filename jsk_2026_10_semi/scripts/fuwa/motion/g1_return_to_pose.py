#!/usr/bin/env python3
"""Plan a return to a saved arm pose; execution requires explicit opt-in."""
import argparse
import json
import math
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from cloth_reach_checks import check_start_state, check_trajectory
from g1_reach_cloth_corner import CornerReach
from joint_pose import GROUPS, validate_pose


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input', required=True)
    p.add_argument('--group', choices=GROUPS, help='Must match the saved group (default: file group)')
    p.add_argument('--joint-states-topic', default='/joint_states')
    p.add_argument('--execute', choices=['simulation', 'hardware'])
    p.add_argument('--required-objects', nargs='+')
    p.add_argument('--controllers', nargs='+')
    p.add_argument('--timeout', type=float, default=30.0)
    p.add_argument('--execution-timeout', type=float, default=60.0)
    p.add_argument('--velocity-scale', type=float, default=0.05)
    p.add_argument('--acceleration-scale', type=float, default=0.05)
    args = p.parse_args(argv)
    for key in ('timeout', 'execution_timeout'):
        if not math.isfinite(getattr(args, key)) or getattr(args, key) <= 0:
            p.error(key + ' must be finite and positive')
    for key in ('velocity_scale', 'acceleration_scale'):
        if not 0 < getattr(args, key) <= 0.1:
            p.error(key + ' must be in (0, 0.1]')
    args.target_topic = '/cloth/grasp_target'  # inherited subscription is unused
    return args


class PoseReturn(CornerReach):
    def already_at_target(self, group, positions):
        deadline = time.monotonic() + self.args.timeout
        reason = 'No joint state received'
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                current = {name: self.joints[name][0] for name in GROUPS[group]}
                check_start_state(current, self.joints, self.now_ns())
                return all(abs(current[name] - positions[name]) <= 0.001
                           for name in GROUPS[group])
            except KeyError as exc:
                reason = f'Missing current joint: {exc.args[0]}'
            except ValueError as exc:
                reason = str(exc)
        raise RuntimeError('Timed out waiting for fresh current pose: ' + reason)

    def plan_arm(self, group, positions):
        if not self.planner.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/move_action unavailable')
        if self.args.execute or self.args.required_objects:
            self.scene_before = self.scene_snapshot()
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 5
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = self.args.velocity_scale
        req.max_acceleration_scaling_factor = self.args.acceleration_scale
        req.start_state.is_diff = True
        constraint = Constraints()
        for name in GROUPS[group]:
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(positions[name])
            joint.tolerance_above = joint.tolerance_below = 0.001
            joint.weight = 1.0
            constraint.joint_constraints.append(joint)
        req.goal_constraints = [constraint]
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        plan = self.action(self.planner, goal, self.args.timeout)
        traj = plan.planned_trajectory.joint_trajectory
        if plan.planned_trajectory.multi_dof_joint_trajectory.points:
            raise RuntimeError('Floating-base trajectories are unsupported')
        duration = check_trajectory(traj, GROUPS[group])
        if set(traj.joint_names) != set(GROUPS[group]):
            raise RuntimeError('Trajectory does not contain exactly the requested arm joints')
        if any(abs(v - positions[n]) > 0.01 for n, v in zip(traj.joint_names, traj.points[-1].positions)):
            raise RuntimeError('Trajectory endpoint differs from the saved pose')
        if self.args.execute and duration + 5 > self.args.execution_timeout:
            raise RuntimeError('Execution timeout must exceed trajectory duration by 5 seconds')
        return plan

    def revalidate_arm(self, plan, group):
        if not self.execution_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/execute_trajectory unavailable')
        if self.scene_snapshot() != self.scene_before:
            raise RuntimeError('Collision scene changed since planning; discard plan')
        state = plan.trajectory_start.joint_state
        if len(state.name) != len(state.position) or len(set(state.name)) != len(state.name):
            raise RuntimeError('Malformed planned start state')
        check_start_state(dict(zip(state.name, state.position)), self.joints, self.now_ns())
        traj = plan.planned_trajectory.joint_trajectory
        check_trajectory(traj, GROUPS[group])
        check_start_state(dict(zip(traj.joint_names, traj.points[0].positions)), self.joints, self.now_ns())


def main():
    args = parse_args(remove_ros_args(args=sys.argv)[1:])
    with open(args.input, encoding='utf-8') as f:
        pose = validate_pose(json.load(f))
    if pose['group'] not in GROUPS:
        raise ValueError('Use g1_return_bimanual.py for both arms and waist')
    if args.group and args.group != pose['group']:
        raise ValueError('Requested group does not match saved group')
    groups = ('right_arm', 'left_arm') if pose['group'] == 'both_arms' else (pose['group'],)
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    previous = signal.signal(signal.SIGINT, signal.default_int_handler)
    node = None
    try:
        node = PoseReturn(args)
        if args.execute == 'hardware' and node.get_parameter('use_sim_time').value:
            raise ValueError('Hardware requires wall-clock time')
        for group in groups:
            print(f'Planning {group}; no waist, leg or hand joints. Mode: {args.execute or "PLAN ONLY"}', flush=True)
            if node.already_at_target(group, pose['positions']):
                print(f'Already at target pose: {group}', flush=True)
                continue
            plan = node.plan_arm(group, pose['positions'])
            node.display_plan(plan)
            if args.execute == 'hardware':
                print('Confirm unregistered surrounding obstacles, the full path, and emergency stop before execution.', flush=True)
            if args.execute and node.confirm(f'EXECUTE {args.execute.upper()} {group.upper()} RETURN'):
                node.revalidate_arm(plan, group)
                node.execute_plan(plan)
            elif args.execute:
                print('Cancelled; remaining arms will not be planned or executed.')
                break
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGINT, previous)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('Interrupted; inspect cancellation messages and robot state.', file=sys.stderr)
        sys.exit(130)
    except (ValueError, RuntimeError, OSError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
