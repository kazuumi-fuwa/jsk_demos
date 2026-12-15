"""ROS message-level tests; no running MoveIt server or robot is required."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'motion'))
from g1_return_to_pose import PoseReturn, parse_args
from joint_pose import GROUPS
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class FakePlanner:
    def wait_for_server(self, timeout_sec):
        return True


class ReturnPlanTests(unittest.TestCase):
    def setUp(self):
        self.names = GROUPS['right_arm']
        self.positions = {name: 0.2 for name in self.names}
        self.args = parse_args(['--input', 'unused.json'])
        self.result = SimpleNamespace(planned_trajectory=RobotTrajectory())
        trajectory = self.result.planned_trajectory.joint_trajectory
        trajectory.joint_names = list(self.names)
        point = JointTrajectoryPoint()
        point.positions = [0.2] * len(self.names)
        point.time_from_start.sec = 1
        trajectory.points = [point]
        self.goals = []
        self.fake = SimpleNamespace(args=self.args, planner=FakePlanner(), action=self.action)

    def action(self, client, goal, timeout):
        self.goals.append(goal)
        return self.result

    def test_goal_is_plan_only_and_targets_only_right_arm(self):
        PoseReturn.plan_arm(self.fake, 'right_arm', self.positions)
        goal = self.goals[0]
        self.assertTrue(goal.planning_options.plan_only)
        self.assertEqual(goal.request.group_name, 'right_arm')
        self.assertEqual([x.joint_name for x in goal.request.goal_constraints[0].joint_constraints],
                         list(self.names))

    def test_rejects_waist_in_trajectory(self):
        traj = self.result.planned_trajectory.joint_trajectory
        traj.joint_names.append('waist_yaw_joint')
        traj.points[0].positions.append(0.0)
        with self.assertRaises(ValueError):
            PoseReturn.plan_arm(self.fake, 'right_arm', self.positions)

    def test_rejects_wrong_endpoint(self):
        self.result.planned_trajectory.joint_trajectory.points[0].positions[0] = 0.7
        with self.assertRaises(RuntimeError):
            PoseReturn.plan_arm(self.fake, 'right_arm', self.positions)

    def test_hardware_defaults_and_override(self):
        args = parse_args(['--input', 'unused.json', '--execute', 'hardware'])
        self.assertIsNone(args.controllers)
        self.assertIsNone(args.required_objects)
        self.assertEqual((args.velocity_scale, args.acceleration_scale), (0.05, 0.05))
        args = parse_args(['--input', 'unused.json', '--controllers', 'custom'])
        self.assertEqual(args.controllers, ['custom'])

    def test_zero_duration_rejected_when_planning(self):
        self.result.planned_trajectory.joint_trajectory.points[0].time_from_start.sec = 0
        with self.assertRaises(ValueError):
            PoseReturn.plan_arm(self.fake, 'right_arm', self.positions)

    @patch('g1_return_to_pose.rclpy.spin_once')
    @patch('g1_return_to_pose.rclpy.ok', return_value=True)
    def test_already_at_target_requires_fresh_state(self, _ok, _spin):
        fake = SimpleNamespace(args=self.args, joints={n: (0.2, 10_000_000_000) for n in self.names},
                               now_ns=lambda: 10_000_000_000)
        self.assertTrue(PoseReturn.already_at_target(fake, 'right_arm', self.positions))
        fake.joints[self.names[0]] = (0.202, 10_000_000_000)
        self.assertFalse(PoseReturn.already_at_target(fake, 'right_arm', self.positions))

    @patch('g1_return_to_pose.rclpy.spin_once')
    @patch('g1_return_to_pose.rclpy.ok', side_effect=[True, False])
    def test_stale_matching_pose_is_not_accepted(self, _ok, _spin):
        fake = SimpleNamespace(args=self.args, joints={n: (0.2, 1) for n in self.names},
                               now_ns=lambda: 10_000_000_000)
        with self.assertRaisesRegex(RuntimeError, 'Stale joint state'):
            PoseReturn.already_at_target(fake, 'right_arm', self.positions)


if __name__ == '__main__':
    unittest.main()
