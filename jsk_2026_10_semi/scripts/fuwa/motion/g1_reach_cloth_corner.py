#!/usr/bin/env python3
"""One-shot right-wrist reach from /cloth/grasp_target; PLAN ONLY by default.

The offset is expressed in pelvis coordinates and locates the WRIST, not fingers.
See ../../../docs/cloth_corner_reach.md before hardware use.
"""
import argparse
from collections import deque
import copy
import json
import math
import select
import signal
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rosidl_runtime_py.convert import message_to_ordereddict
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import DisplayTrajectory, MoveItErrorCodes, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene

from g1_plan_approach import constraints
from cloth_reach_checks import (Observation, check_observation, check_start_state,
                                check_trajectory, execute_reviewed_plan,
                                finite_vector, quaternion, stable_target, wrist_target)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', choices=['topic', 'mock'], default='topic')
    p.add_argument('--mock-point', nargs=3, type=float, default=[0.45, -0.20, -0.10])
    p.add_argument('--target-topic', default='/cloth/grasp_target')
    p.add_argument('--joint-states-topic', default='/joint_states')
    p.add_argument('--group', default='right_arm_with_waist')
    p.add_argument('--wrist-offset', nargs=3, type=float, metavar=('X', 'Y', 'Z'))
    p.add_argument('--quaternion', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'W'))
    p.add_argument('--workspace', nargs=6, type=float,
                   help='Pelvis bounds: xmin xmax ymin ymax zmin zmax; required for hardware')
    p.add_argument('--allowed-joints', nargs='+', help='Exact permitted trajectory joint names')
    p.add_argument('--required-objects', nargs='+',
                   help='Planning-scene collision object IDs (e.g. table floor)')
    p.add_argument('--controllers', nargs='+', help='MoveIt controller names for execution')
    p.add_argument('--execute', choices=['simulation', 'hardware'],
                   help='Omit to plan only. Mode is an operator assertion, not hardware detection.')
    p.add_argument('--max-target-age', type=float, default=2.0)
    p.add_argument('--target-tolerance', type=float, default=0.015)
    p.add_argument('--timeout', type=float, default=30.0)
    p.add_argument('--execution-timeout', type=float, default=60.0)
    p.add_argument('--velocity-scale', type=float, default=0.05)
    p.add_argument('--acceleration-scale', type=float, default=0.05)
    args = p.parse_args(argv)
    for name in ('max_target_age', 'target_tolerance', 'timeout', 'execution_timeout'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            p.error(name + ' must be finite and positive')
    for name in ('velocity_scale', 'acceleration_scale'):
        if not 0 < getattr(args, name) <= 0.1:
            p.error(name + ' must be in (0, 0.1]')
    if args.execute:
        if args.wrist_offset is None or args.quaternion is None or not args.allowed_joints:
            p.error('Execution requires explicit --wrist-offset, --quaternion and --allowed-joints')
    if args.execute == 'hardware':
        if args.source != 'topic':
            p.error('Hardware execution requires a live topic target; mock targets are forbidden')
        if args.workspace is None or not args.required_objects or not args.controllers:
            p.error('Hardware requires --workspace, --required-objects and --controllers')
    try:
        args.mock_point = finite_vector(args.mock_point, 3, 'mock point')
        args.wrist_offset = finite_vector(args.wrist_offset or [0, 0, 0.12], 3, 'offset')
        args.quaternion = quaternion(args.quaternion or [0, 0, 0, 1])
        if args.workspace is not None:
            b = finite_vector(args.workspace, 6, 'workspace')
            if any(b[i] >= b[i+1] for i in (0, 2, 4)):
                raise ValueError('Workspace lower bounds must be less than upper bounds')
    except ValueError as exc:
        p.error(str(exc))
    return args


def without_stamps(value):
    """Ignore publication stamps when comparing scene geometry, not poses."""
    if isinstance(value, dict):
        return {k: without_stamps(v) for k, v in value.items() if k != 'stamp'}
    if isinstance(value, (list, tuple)):
        return [without_stamps(v) for v in value]
    return value


class CornerReach(Node):
    def __init__(self, args):
        super().__init__('g1_reach_cloth_corner')
        self.args = args
        self.samples = deque(maxlen=3)
        self.joints = {}
        self.scene_before = None
        self.create_subscription(PointStamped, args.target_topic, self.on_target, 10)
        self.create_subscription(JointState, args.joint_states_topic,
                                 self.on_joints, qos_profile_sensor_data)
        self.planner = ActionClient(self, MoveGroup, '/move_action')
        self.execution_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.scene_client = self.create_client(GetPlanningScene, '/get_planning_scene')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.display = self.create_publisher(DisplayTrajectory, '/display_planned_path', qos)

    def now_ns(self):
        from robot_clock import robot_now_ns
        return robot_now_ns(self)

    def on_target(self, msg):
        obs = Observation((msg.point.x, msg.point.y, msg.point.z), msg.header.frame_id,
                          msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        try:
            check_observation(obs, self.now_ns(), self.args.max_target_age)
        except ValueError as exc:
            self.samples.clear()
            self.get_logger().warning(str(exc))
            return
        if self.samples and obs.stamp_ns <= self.samples[-1].stamp_ns:
            return  # Repeated publications do not count as independent observations.
        self.samples.append(obs)

    def on_joints(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            self.joints.clear()
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        from robot_clock import observe
        observe(self, stamp)
        for name, position in zip(msg.name, msg.position):
            self.joints[name] = (position, stamp)

    def wait(self, future, timeout, label):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            raise RuntimeError(label + ' timed out')
        value = future.result()
        if value is None:
            raise RuntimeError(label + ' returned no result')
        return value

    def cancel(self, handle):
        try:
            response = self.wait(handle.cancel_goal_async(), 5.0, 'Goal cancellation')
            if not response.goals_canceling:
                raise RuntimeError('Server did not acknowledge cancellation')
            result = self.wait(handle.get_result_async(), 5.0, 'Cancelled goal termination')
            if result.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
                                     GoalStatus.STATUS_SUCCEEDED):
                raise RuntimeError('No terminal action status')
            self.get_logger().warning('Action terminated after cancellation request; verify robot state')
        except Exception as exc:
            self.get_logger().error(f'Cannot confirm motion stopped: {exc}. Use the physical stop procedure.')

    def action(self, client, goal, timeout):
        pending = client.send_goal_async(goal)
        handle = None
        try:
            handle = self.wait(pending, 5.0, 'Action acceptance')
            if not handle.accepted:
                raise RuntimeError('Action goal rejected')
            wrapped = self.wait(handle.get_result_async(), timeout, 'Action result')
        except (Exception, KeyboardInterrupt):
            if handle is None:
                # Acceptance can arrive after a local timeout/interruption. Never retry motion.
                try:
                    handle = self.wait(pending, 5.0, 'Late action acceptance')
                except Exception:
                    self.get_logger().error('Action acceptance unknown. Do not retry; use the physical stop procedure.')
            if handle is not None and handle.accepted:
                self.cancel(handle)
            raise
        if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or
                wrapped.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f'Action failed: status={wrapped.status}, '
                               f'MoveIt code={wrapped.result.error_code.val}')
        return wrapped.result

    def target(self, after_ns=0):
        if self.args.source == 'mock':
            return Observation(self.args.mock_point, 'pelvis', self.now_ns())
        deadline = time.monotonic() + self.args.timeout
        reason = 'No target received'
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                samples = [s for s in self.samples if s.stamp_ns > after_ns]
                return stable_target(samples, self.now_ns(),
                                     self.args.max_target_age, self.args.target_tolerance)
            except ValueError as exc:
                reason = str(exc)
        raise RuntimeError('No fresh stable target: ' + reason)

    def scene_snapshot(self):
        if not self.scene_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('/get_planning_scene unavailable')
        req = GetPlanningScene.Request()
        req.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.OCTOMAP |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
            PlanningSceneComponents.LINK_PADDING_AND_SCALING |
            PlanningSceneComponents.TRANSFORMS)
        scene = self.wait(self.scene_client.call_async(req), 5.0, 'Planning scene').scene
        objects = {obj.id for obj in scene.world.collision_objects
                   if obj.primitives or obj.meshes or obj.planes}
        missing = set(self.args.required_objects or []) - objects
        if missing:
            raise RuntimeError('Missing collision geometry: ' + ', '.join(sorted(missing)))
        # Robot joint positions are checked separately using live /joint_states.
        scene.robot_state.joint_state = JointState()
        scene.robot_state.multi_dof_joint_state.header.stamp.sec = 0
        scene.robot_state.multi_dof_joint_state.header.stamp.nanosec = 0
        return json.dumps(without_stamps(message_to_ordereddict(scene)), sort_keys=True)

    def plan(self, obs):
        if not self.planner.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/move_action unavailable')
        if self.args.execute or self.args.required_objects:
            self.scene_before = self.scene_snapshot()
        if self.args.source == 'topic':
            check_observation(obs, self.now_ns(), self.args.max_target_age)
        xyz = wrist_target(obs.xyz, self.args.wrist_offset, self.args.workspace)
        self.get_logger().info(f'Cloth={obs.xyz}; right wrist={xyz}; pelvis quaternion={self.args.quaternion}')
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.args.group
        req.num_planning_attempts = 5
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = self.args.velocity_scale
        req.max_acceleration_scaling_factor = self.args.acceleration_scale
        req.start_state.is_diff = True
        req.goal_constraints = [constraints(xyz, self.args.quaternion)]
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        result = self.action(self.planner, goal, self.args.timeout)
        if result.planned_trajectory.multi_dof_joint_trajectory.points:
            raise RuntimeError('Floating-base trajectories are unsupported')
        duration = check_trajectory(result.planned_trajectory.joint_trajectory, self.args.allowed_joints)
        if self.args.execute and duration + 5.0 > self.args.execution_timeout:
            raise RuntimeError('Execution timeout must exceed trajectory duration by at least 5 seconds')
        self.get_logger().info(f'Planned joints={list(result.planned_trajectory.joint_trajectory.joint_names)}; duration={duration:.2f}s')
        return result

    def display_plan(self, plan):
        msg = DisplayTrajectory()
        msg.model_id = 'g1'
        msg.trajectory_start = plan.trajectory_start
        msg.trajectory = [plan.planned_trajectory]
        self.display.publish(msg)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def confirm(self, phrase):
        if not sys.stdin.isatty():
            raise RuntimeError('Execution requires an interactive terminal')
        print(f'Inspect the RViz trajectory. Type {phrase!r} to execute, or anything else to cancel:', flush=True)
        # Keep subscriptions current while the operator examines the displayed plan.
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0)[0]:
                return sys.stdin.readline().strip() == phrase
        return False

    def revalidate(self, plan, obs):
        if not self.execution_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/execute_trajectory unavailable')
        # Obtain new samples after confirmation instead of approving an old cached target.
        after_ns = self.now_ns()
        self.samples.clear()
        latest = self.target(after_ns=after_ns)
        if math.dist(latest.xyz, obs.xyz) > self.args.target_tolerance:
            raise RuntimeError('Target moved since planning; discard plan and retry')
        if self.scene_snapshot() != self.scene_before:
            raise RuntimeError('Collision scene changed since planning; discard plan and retry')
        if self.args.source == 'topic':
            # Scene-service waits also spin subscriptions: inspect the newest window again.
            latest = stable_target(list(self.samples), self.now_ns(),
                                   self.args.max_target_age, self.args.target_tolerance)
            check_observation(latest, self.now_ns(), self.args.max_target_age)
            if math.dist(latest.xyz, obs.xyz) > self.args.target_tolerance:
                raise RuntimeError('Target moved during revalidation; discard plan and retry')
        state = plan.trajectory_start.joint_state
        if len(state.name) != len(state.position) or len(set(state.name)) != len(state.name):
            raise RuntimeError('Malformed planned start state')
        check_start_state(dict(zip(state.name, state.position)), self.joints, self.now_ns())
        traj = plan.planned_trajectory.joint_trajectory
        check_trajectory(traj, self.args.allowed_joints)
        check_start_state(dict(zip(traj.joint_names, traj.points[0].positions)),
                          self.joints, self.now_ns())

    def execute_plan(self, plan):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = copy.deepcopy(plan.planned_trajectory)
        goal.trajectory.joint_trajectory.header.stamp.sec = 0
        goal.trajectory.joint_trajectory.header.stamp.nanosec = 0
        if self.args.controllers:
            goal.controller_names = self.args.controllers
        self.action(self.execution_client, goal, self.args.execution_timeout)
        print('MoveIt reported trajectory completion. This does not verify contact or grasp.')


def main():
    args = parse_args(remove_ros_args(args=sys.argv)[1:])
    # Keep ROS alive during Ctrl-C cleanup so an accepted action can be cancelled.
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    previous = signal.signal(signal.SIGINT, signal.default_int_handler)
    node = None
    try:
        node = CornerReach(args)
        if args.execute == 'hardware' and node.get_parameter('use_sim_time').value:
            raise ValueError('Hardware mode requires wall-clock observations, not use_sim_time')
        print('One-shot RIGHT WRIST reach; no finger command or contact approach.')
        print(f'Group: {args.group}. A group containing waist joints may plan waist motion.')
        if args.execute is None:
            print('PLAN ONLY. Default pose values, if used, are demonstration values.')
        obs = node.target()
        plan = node.plan(obs)
        executed = execute_reviewed_plan(node, plan, obs, args.execute, node.confirm)
        if not executed:
            print('No execution requested. Plan displayed or operator cancelled.')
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
    except (ValueError, RuntimeError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
