import copy
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'motion'))
import yaml
from moveit_msgs.msg import RobotState, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from g1_spread_cloth import (ARMS, WAIST, STAGES, validate_config, validate_trajectory,
                             plan_stages)


def config():
    path = Path(__file__).resolve().parents[1] / 'config/spread_motion.yaml'
    cfg = yaml.safe_load(path.read_text())
    cfg['workspace'] = {'min': [-1., -1., -1.], 'max': [1., 1., 1.]}
    cfg['required_objects'] = ['table']
    cfg['hands'] = {'min_distance': .1, 'max_distance': .8, 'max_height_difference': .1}
    for stage in STAGES:
        for side, y in [('left', .2), ('right', -.2)]:
            cfg['stages'][stage][side] = {'position': [.3, y, .4], 'orientation': [0., 0., 0., 1.]}
    return cfg


def state():
    s = RobotState()
    s.joint_state.name = list(ARMS + WAIST)
    s.joint_state.position = [0.] * len(s.joint_state.name)
    return s


def result(start, delta=.1):
    t = RobotTrajectory()
    t.joint_trajectory.joint_names = list(ARMS + WAIST)
    a, b = JointTrajectoryPoint(), JointTrajectoryPoint()
    a.positions = list(start.joint_state.position)
    b.positions = [v + delta if n in ARMS else v for n, v in zip(ARMS + WAIST, a.positions)]
    b.time_from_start.sec = 1
    t.joint_trajectory.points = [a, b]
    return SimpleNamespace(trajectory_start=copy.deepcopy(start), planned_trajectory=t)


class SpreadTests(unittest.TestCase):
    def test_template_reports_missing_and_single_stage(self):
        cfg = config()
        cfg['stages']['lift']['left']['position'] = None
        with self.assertRaisesRegex(ValueError, 'stages.lift.left.position'):
            validate_config(cfg)
        self.assertEqual(list(validate_config(cfg, 'pull')), ['pull'])

    def test_bad_pose_distance_workspace_and_tolerance(self):
        for field in ('quaternion', 'distance', 'height', 'workspace', 'nan', 'waist'):
            c = config()
            if field == 'quaternion': c['stages']['lift']['left']['orientation'] = [0, 0, 0, 0]
            if field == 'distance': c['hands']['max_distance'] = .2
            if field == 'height': c['hands']['max_height_difference'] = .01; c['stages']['lift']['left']['position'][2] = .45
            if field == 'workspace': c['stages']['lift']['left']['position'][0] = 2.
            if field == 'nan': c['stages']['lift']['left']['position'][0] = float('nan')
            if field == 'waist': c['planning']['waist_tolerance'] = .1
            with self.subTest(field=field), self.assertRaises(ValueError): validate_config(c)

    def test_continuity_plan_only_and_bimanual_goal(self):
        cfg = config(); targets = validate_config(cfg); initial = state(); calls = []; published = []
        def plan(name, goal):
            self.assertTrue(goal.planning_options.plan_only)
            self.assertEqual(len(goal.request.goal_constraints[0].position_constraints), 2)
            self.assertEqual(len(goal.request.goal_constraints[0].orientation_constraints), 2)
            self.assertEqual(len(goal.request.path_constraints.joint_constraints), 3)
            calls.append(goal.request.start_state.joint_state.position[0])
            return result(goal.request.start_state)
        plan_stages(cfg, targets, initial, dict.fromkeys(WAIST, 0.), plan,
                    lambda name, plans: published.append(name))
        for a, b in zip(calls, [0., .1, .2, .3, .4]): self.assertAlmostEqual(a, b)
        self.assertEqual(published, list(STAGES))

    def test_failure_stops_later_stages(self):
        cfg = config(); calls = []; published = []
        def plan(name, goal):
            calls.append(name)
            if name == 'reach': raise RuntimeError('planning failed')
            return result(goal.request.start_state)
        with self.assertRaises(RuntimeError):
            plan_stages(cfg, validate_config(cfg), state(), dict.fromkeys(WAIST, 0.), plan,
                        lambda n, p: published.append(n))
        self.assertEqual(calls, ['lift', 'stretch', 'reach'])
        self.assertEqual(published, ['lift', 'stretch'])

    def test_waist_and_forbidden_joints(self):
        for mode in ('waist', 'finger'):
            traj = result(state()).planned_trajectory.joint_trajectory
            if mode == 'waist': traj.points[-1].positions[-1] = .1
            else:
                traj.joint_names.append('R_index_proximal_joint')
                for pt in traj.points: pt.positions.append(0.)
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                validate_trajectory(traj, dict.fromkeys(WAIST, 0.), .001)


if __name__ == '__main__': unittest.main()
