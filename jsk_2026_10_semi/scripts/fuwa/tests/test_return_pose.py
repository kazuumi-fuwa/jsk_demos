"""ROS message-level tests; no running MoveIt server or robot is required."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest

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

    def test_hardware_requires_scene_and_controller(self):
        with self.assertRaises(SystemExit):
            parse_args(['--input', 'unused.json', '--execute', 'hardware'])


if __name__ == '__main__':
    unittest.main()
