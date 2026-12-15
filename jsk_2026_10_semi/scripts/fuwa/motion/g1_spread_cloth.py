#!/usr/bin/env python3
"""Plan-only bimanual spread stages; does not execute or command hands."""
import argparse
import copy
import math
import sys
import time
from pathlib import Path

import yaml

STAGES = ('lift', 'stretch', 'reach', 'lower', 'pull')
WAIST = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')
from joint_pose import GROUPS
ARMS = GROUPS['both_arms']
ALLOWED = set(ARMS + WAIST)


def validate_config(cfg, selected=None):
    errors = []
    if not isinstance(cfg, dict):
        raise ValueError('config: expected mapping')
    def mapping(parent, key, path):
        value = parent.get(key)
        if not isinstance(value, dict):
            errors.append(f'{path}: required mapping')
            return {}
        return value
    def scalar(value, path, minimum=None, maximum=None, strict=False):
        if type(value) not in (float, int) or not math.isfinite(value):
            errors.append(f'{path}: required finite number')
            return None
        value = float(value)
        if ((minimum is not None and (value <= minimum if strict else value < minimum)) or
                (maximum is not None and value > maximum)):
            errors.append(f'{path}: out of range')
            return None
        return value
    def vector(value, n, path):
        if not isinstance(value, list) or len(value) != n:
            errors.append(f'{path}: required list of {n} numbers')
            return None
        vals = [scalar(x, f'{path}[{i}]') for i, x in enumerate(value)]
        return vals if all(x is not None for x in vals) else None
    frame = cfg.get('frame_id')
    if frame != 'pelvis': errors.append('frame_id: only pelvis is supported')
    planning = mapping(cfg, 'planning', 'planning')
    for key, required in [('group', 'both_arms_with_waist'),
                          ('left_tip_link', 'left_wrist_yaw_link'),
                          ('right_tip_link', 'right_wrist_yaw_link')]:
        if planning.get(key) != required: errors.append(f'planning.{key}: must be {required}')
    for key in ('velocity_scale', 'acceleration_scale'):
        scalar(planning.get(key), 'planning.' + key, 0, .1, True)
    for key in ('timeout', 'position_tolerance', 'orientation_tolerance', 'waist_tolerance'):
        scalar(planning.get(key), 'planning.' + key, 0,
               .01 if key == 'waist_tolerance' else None, True)
    work = mapping(cfg, 'workspace', 'workspace')
    lo = vector(work.get('min'), 3, 'workspace.min')
    hi = vector(work.get('max'), 3, 'workspace.max')
    if lo and hi and any(a >= b for a, b in zip(lo, hi)):
        errors.append('workspace: each min must be less than max')
    objects = cfg.get('required_objects')
    if not isinstance(objects, list) or not objects or any(not isinstance(x, str) or not x.strip() for x in objects):
        errors.append('required_objects: required nonempty list of collision object IDs')
    hands = mapping(cfg, 'hands', 'hands')
    dmin = scalar(hands.get('min_distance'), 'hands.min_distance', 0, None, True)
    dmax = scalar(hands.get('max_distance'), 'hands.max_distance', 0, None, True)
    dzmax = scalar(hands.get('max_height_difference'), 'hands.max_height_difference', 0)
    if dmin is not None and dmax is not None and dmin > dmax:
        errors.append('hands: min_distance exceeds max_distance')
    stage_map = mapping(cfg, 'stages', 'stages')
    targets = {}
    for stage in ([selected] if selected else STAGES):
        section = mapping(stage_map, stage, 'stages.' + stage)
        targets[stage] = {}
        for side in ('left', 'right'):
            path = f'stages.{stage}.{side}'
            pose = mapping(section, side, path)
            xyz = vector(pose.get('position'), 3, path + '.position')
            q = vector(pose.get('orientation'), 4, path + '.orientation')
            if q:
                norm = math.hypot(*q)
                if abs(norm - 1.0) > 0.001: errors.append(path + '.orientation: quaternion must be unit length')
            if xyz and lo and hi and any(not a <= x <= b for x, a, b in zip(xyz, lo, hi)):
                errors.append(path + '.position: outside workspace')
            targets[stage][side] = (xyz, q)
        left, right = targets[stage]['left'][0], targets[stage]['right'][0]
        if left and right:
            distance = math.dist(left, right)
            if dmin is not None and dmax is not None and not dmin <= distance <= dmax:
                errors.append(f'stages.{stage}: hand distance outside bounds')
            if dzmax is not None and abs(left[2] - right[2]) > dzmax:
                errors.append(f'stages.{stage}: hand height difference outside bounds')
    if errors:
        raise ValueError('Invalid configuration:\n  ' + '\n  '.join(errors))
    return targets


def validate_trajectory(traj, waist_start, waist_tolerance):
    from cloth_reach_checks import check_trajectory
    check_trajectory(traj, ALLOWED)
    names = list(traj.joint_names)
    if not set(ARMS) <= set(names):
        raise ValueError('Trajectory must contain all arm joints')
    for point in traj.points:
        for joint in WAIST:
            if joint in names and abs(point.positions[names.index(joint)] - waist_start[joint]) > waist_tolerance:
                raise ValueError(f'Waist joint {joint} moved beyond tolerance')


def build_goal(cfg, target, start_state, waist):
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, JointConstraint
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    p = cfg['planning']
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = p['group']
    req.start_state = copy.deepcopy(start_state)
    req.allowed_planning_time = float(p['timeout'])
    req.num_planning_attempts = 5
    req.max_velocity_scaling_factor = float(p['velocity_scale'])
    req.max_acceleration_scaling_factor = float(p['acceleration_scale'])
    constraints = Constraints()
    for side in ('left', 'right'):
        xyz, q = target[side]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        pos = PositionConstraint()
        pos.header.frame_id = cfg['frame_id']
        pos.link_name = p[side + '_tip_link']
        pos.weight = 1.0
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [float(p['position_tolerance'])]
        pos.constraint_region.primitives = [sphere]
        pos.constraint_region.primitive_poses = [pose]
        orient = OrientationConstraint()
        orient.header.frame_id = cfg['frame_id']
        orient.link_name = pos.link_name
        orient.orientation = pose.orientation
        orient.absolute_x_axis_tolerance = orient.absolute_y_axis_tolerance = orient.absolute_z_axis_tolerance = float(p['orientation_tolerance'])
        orient.weight = 1.0
        constraints.position_constraints.append(pos)
        constraints.orientation_constraints.append(orient)
    req.goal_constraints = [constraints]
    for name in WAIST:
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = waist[name]
        jc.tolerance_above = jc.tolerance_below = float(p['waist_tolerance'])
        jc.weight = 1.0
        req.path_constraints.joint_constraints.append(jc)
    goal.planning_options.plan_only = True
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


def plan_stages(cfg, targets, initial_state, scene_waist, plan_one, publish):
    from g1_plan_approach import chained_start
    start = copy.deepcopy(initial_state)
    plans = []
    for name, target in targets.items():
        goal = build_goal(cfg, target, start, scene_waist)
        result = plan_one(name, goal)
        traj = result.planned_trajectory.joint_trajectory
        if result.planned_trajectory.multi_dof_joint_trajectory.points:
            raise ValueError('Multi-DOF trajectory is not supported')
        validate_trajectory(traj, scene_waist, cfg['planning']['waist_tolerance'])
        state = dict(zip(start.joint_state.name, start.joint_state.position))
        result_state = result.trajectory_start.joint_state
        actual = dict(zip(result_state.name, result_state.position))
        if (len(actual) != len(result_state.name) or len(result_state.name) != len(result_state.position) or
            any(n not in actual or n not in state or abs(actual[n] - state[n]) > .01 for n in ARMS + WAIST)):
            raise ValueError(f'{name}: planned start differs from requested start')
        if any(abs(pos - state[n]) > .01 for n, pos in zip(traj.joint_names, traj.points[0].positions)):
            raise ValueError(f'{name}: trajectory start differs from requested start')
        plans.append(result)
        publish(name, plans)
        start = chained_start(result)
    return plans


def run_ros(cfg, targets):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.srv import GetPlanningScene
    from moveit_msgs.msg import DisplayTrajectory, PlanningSceneComponents
    from sensor_msgs.msg import JointState
    from g1_reach_cloth_corner import CornerReach
    from cloth_reach_checks import check_start_state

    class SpreadPlanner(Node):
        wait = CornerReach.wait
        cancel = CornerReach.cancel
        action = CornerReach.action
        def __init__(self):
            super().__init__('g1_spread_cloth')
            self.joints = {}
            self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
            self.planner = ActionClient(self, MoveGroup, '/move_action')
            self.scene = self.create_client(GetPlanningScene, '/get_planning_scene')
            self.display = self.create_publisher(DisplayTrajectory, '/display_planned_path',
                                                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        on_joints = CornerReach.on_joints
        def initial(self):
            if not self.scene.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('/get_planning_scene unavailable')
            req = GetPlanningScene.Request()
            req.components.components = (PlanningSceneComponents.ROBOT_STATE |
                                         PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
            scene = self.wait(self.scene.call_async(req), 5.0, 'Planning scene').scene
            objects = {o.id for o in scene.world.collision_objects if o.primitives or o.meshes or o.planes}
            missing = set(cfg['required_objects']) - objects
            if missing: raise RuntimeError('Missing collision objects: ' + ', '.join(sorted(missing)))
            state = scene.robot_state
            names, values = state.joint_state.name, state.joint_state.position
            if len(names) != len(values) or len(set(names)) != len(names):
                raise RuntimeError('Invalid scene robot state')
            joints = dict(zip(names, values))
            if not set(ARMS + WAIST) <= joints.keys():
                raise RuntimeError('Planning scene missing arm or waist joints')
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.05)
                try:
                    check_start_state({n: joints[n] for n in ARMS + WAIST}, self.joints,
                                      self.get_clock().now().nanoseconds)
                    break
                except ValueError:
                    continue
            else: raise RuntimeError('No fresh /joint_states matching the planning scene')
            state.is_diff = False
            return state, {n: joints[n] for n in WAIST}
        def plan_one(self, name, goal):
            self.get_logger().info(f'Planning {name} (PLAN ONLY)')
            return self.action(self.planner, goal, cfg['planning']['timeout'] + 5.0)
        def publish(self, name, plans):
            msg = DisplayTrajectory()
            msg.model_id = 'g1'
            msg.trajectory_start = plans[0].trajectory_start
            msg.trajectory = [x.planned_trajectory for x in plans]
            self.display.publish(msg)
            self.get_logger().info(f'{name}: published {len(plans)} chained stages; inspect RViz')
            for _ in range(10): rclpy.spin_once(self, timeout_sec=.05)
    rclpy.init()
    node = SpreadPlanner()
    try:
        if not node.planner.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/move_action unavailable')
        start, waist = node.initial()
        plan_stages(cfg, targets, start, waist, node.plan_one, node.publish)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline: rclpy.spin_once(node, timeout_sec=.05)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--stage', choices=STAGES)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    with open(args.config, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    targets = validate_config(cfg, args.stage)
    print('PLAN ONLY; no motion or hand commands. Target limits apply only to configured endpoints.', flush=True)
    print('Single stage starts from current robot state.' if args.stage else 'Stages use previous planned end state.', flush=True)
    if args.dry_run:
        print('Configuration valid; ROS/MoveIt not contacted.')
    else:
        run_ros(cfg, targets)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, yaml.YAMLError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print('Interrupted; no execution requested.', file=sys.stderr)
        sys.exit(130)
