"""Offline regression tests: no ROS, model downloads, or hardware connections."""
import importlib.util
import math
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

MOTION = Path(__file__).resolve().parents[1] / 'motion'
sys.path.insert(0, str(MOTION))
from cloth_reach_checks import (Observation, check_observation, check_start_state,
                                check_trajectory, execute_reviewed_plan, quaternion,
                                stable_target, wrist_target)


def trajectory():
    def point(t, p):
        return NS(positions=p, velocities=[], accelerations=[], effort=[],
                  time_from_start=NS(sec=t, nanosec=0))
    return NS(joint_names=['right_a', 'right_b'],
              points=[point(0, [0, 0]), point(2, [0.1, 0.2])])


class GeometryAndInputTests(unittest.TestCase):
    def test_offset_is_in_pelvis_and_quaternion_normalized(self):
        self.assertEqual(wrist_target((.4, -.2, -.1), (0, 0, .12)), (.4, -.2, .01999999999999999))
        self.assertEqual(quaternion([0, 0, 0, 2]), (0, 0, 0, 1))

    def test_invalid_quaternions(self):
        for q in ([0]*4, [0, 0, 0, math.nan], [0, 0, 0, math.inf], [0, 1]):
            with self.subTest(q=q), self.assertRaises(ValueError):
                quaternion(q)

    def test_workspace_checks_cloth_and_wrist(self):
        bounds = [0, 1, -1, 1, 0, 1]
        self.assertEqual(wrist_target([.5, 0, .5], [0, 0, .1], bounds), (.5, 0, .6))
        for target, offset in (([.5, 0, -.1], [0, 0, .2]), ([.5, 0, .9], [0, 0, .2])):
            with self.assertRaises(ValueError):
                wrist_target(target, offset, bounds)

    def test_nonfinite_target_and_offset(self):
        for target, offset in (([math.nan, 0, 0], [0]*3), ([0]*3, [math.inf, 0, 0])):
            with self.assertRaises(ValueError):
                wrist_target(target, offset)

    def test_observation_frame_timestamp_and_units_contract(self):
        for frame, stamp in [('camera', 9_000_000_000), ('pelvis', 0),
                             ('pelvis', 7_000_000_000), ('pelvis', 11_000_000_000)]:
            with self.subTest(frame=frame, stamp=stamp), self.assertRaises(ValueError):
                check_observation(Observation((.4, -.2, 0), frame, stamp), 10_000_000_000, 2)

    def test_three_distinct_stable_observations(self):
        samples = [Observation((.4 + i*.001, -.2, 0), 'pelvis', (8+i)*1_000_000_000)
                   for i in range(3)]
        self.assertEqual(stable_target(samples, 10_000_000_000, 2, .015), samples[-1])
        with self.assertRaises(ValueError):
            stable_target([samples[0]]*3, 10_000_000_000, 2, .015)
        samples[-1] = Observation((.5, -.2, 0), 'pelvis', 10_000_000_000)
        with self.assertRaises(ValueError):
            stable_target(samples, 10_000_000_000, 2, .015)

    def test_stale_sample_in_window_rejected(self):
        samples = [Observation((.4, 0, 0), 'pelvis', i*1_000_000_000) for i in [7, 9, 10]]
        with self.assertRaises(ValueError):
            stable_target(samples, 10_000_000_000, 2, .015)


class TrajectoryTests(unittest.TestCase):
    def test_valid_trajectory(self):
        self.assertEqual(check_trajectory(trajectory(), ['right_a', 'right_b']), 2)

    def test_unapproved_joint_rejected_even_if_stationary(self):
        t = trajectory()
        t.joint_names[0] = 'waist_yaw'
        with self.assertRaises(ValueError):
            check_trajectory(t, ['right_a', 'right_b'])

    def test_empty_duplicate_nan_and_malformed_positions(self):
        for mutate in (lambda t: t.points.clear(),
                       lambda t: t.joint_names.__setitem__(1, 'right_a'),
                       lambda t: t.points[0].positions.__setitem__(0, math.nan),
                       lambda t: t.points[0].positions.pop()):
            t = trajectory()
            mutate(t)
            with self.assertRaises(ValueError):
                check_trajectory(t)

    def test_bad_times_and_velocities(self):
        for mutate in (lambda t: setattr(t.points[1].time_from_start, 'sec', 0),
                       lambda t: setattr(t.points[0].time_from_start, 'sec', -1),
                       lambda t: setattr(t.points[1], 'velocities', [math.inf, 0])):
            t = trajectory()
            mutate(t)
            with self.assertRaises(ValueError):
                check_trajectory(t)

    def test_current_state_missing_stale_moved_or_nan(self):
        check_start_state({'a': .1}, {'a': (.11, 10_000_000_000)}, 10_000_000_000)
        for current in ({}, {'a': (.1, 8_000_000_000)}, {'a': (.2, 10_000_000_000)},
                        {'a': (math.nan, 10_000_000_000)}):
            with self.assertRaises(ValueError):
                check_start_state({'a': .1}, current, 10_000_000_000)


class ExecutionGateTests(unittest.TestCase):
    def test_default_never_executes_or_prompts(self):
        io, confirm = Mock(), Mock()
        self.assertFalse(execute_reviewed_plan(io, 'plan', 'target', None, confirm))
        confirm.assert_not_called()
        io.execute_plan.assert_not_called()

    def test_declining_never_executes(self):
        io = Mock()
        self.assertFalse(execute_reviewed_plan(io, 'plan', 'target', 'hardware', lambda _: False))
        io.revalidate.assert_not_called()
        io.execute_plan.assert_not_called()

    def test_failed_revalidation_never_executes(self):
        io = Mock()
        io.revalidate.side_effect = ValueError('target moved')
        with self.assertRaises(ValueError):
            execute_reviewed_plan(io, 'plan', 'target', 'hardware', lambda _: True)
        io.execute_plan.assert_not_called()

    def test_order_is_display_confirm_revalidate_execute(self):
        events = []
        io = NS(display_plan=lambda _: events.append('display'),
                revalidate=lambda *_: events.append('revalidate'),
                execute_plan=lambda _: events.append('execute'))
        def confirm(phrase):
            self.assertEqual(phrase, 'EXECUTE SIMULATION REACH')
            events.append('confirm')
            return True
        self.assertTrue(execute_reviewed_plan(io, 'plan', 'target', 'simulation', confirm))
        self.assertEqual(events, ['display', 'confirm', 'revalidate', 'execute'])


def load_client_without_ros():
    """Import CLI/action logic against inert types; these are NOT ROS integration tests."""
    attributes = {
        'rclpy': {}, 'rclpy.action': {'ActionClient': object}, 'rclpy.node': {'Node': object},
        'rclpy.qos': {'QoSProfile': object, 'DurabilityPolicy': object, 'qos_profile_sensor_data': None},
        'rclpy.signals': {'SignalHandlerOptions': object},
        'rclpy.utilities': {'remove_ros_args': lambda args: args},
        'rosidl_runtime_py.convert': {'message_to_ordereddict': lambda x: x},
        'action_msgs.msg': {'GoalStatus': NS(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)},
        'geometry_msgs.msg': {'PointStamped': object}, 'sensor_msgs.msg': {'JointState': object},
        'moveit_msgs.action': {'ExecuteTrajectory': object, 'MoveGroup': object},
        'moveit_msgs.msg': {'DisplayTrajectory': object, 'MoveItErrorCodes': NS(SUCCESS=1),
                            'PlanningSceneComponents': object},
        'moveit_msgs.srv': {'GetPlanningScene': object},
        'g1_plan_approach': {'constraints': object},
    }
    modules = {}
    for name, attrs in attributes.items():
        modules[name] = ModuleType(name)
        modules[name].__dict__.update(attrs)
    spec = importlib.util.spec_from_file_location('reach_client_test', MOTION / 'g1_reach_cloth_corner.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


CLIENT = load_client_without_ros()


class ClientTests(unittest.TestCase):
    def test_cli_default_is_plan_only(self):
        self.assertIsNone(CLIENT.parse_args([]).execute)

    def test_movegroup_request_is_always_plan_only(self):
        for execution in (None, 'simulation', 'hardware'):
            args = CLIENT.parse_args(['--source', 'mock'])
            args.execute = execution
            node = Mock(args=args)
            result = NS(planned_trajectory=NS(joint_trajectory=trajectory(),
                                             multi_dof_joint_trajectory=NS(points=[])))
            node.action.return_value = result
            goal = NS(request=NS(start_state=NS()),
                      planning_options=NS(planning_scene_diff=NS(robot_state=NS())))
            with patch.object(CLIENT, 'MoveGroup', NS(Goal=lambda: goal)), \
                    patch.object(CLIENT, 'constraints', return_value='pose constraints'):
                CLIENT.CornerReach.plan(node, Observation((.4, -.2, -.1), 'pelvis', 1))
            self.assertTrue(goal.planning_options.plan_only)
            node.executor.send_goal_async.assert_not_called()

    def test_successful_action_returns_result_without_cancellation(self):
        node = Mock()
        result = NS(error_code=NS(val=1))
        node.wait.side_effect = [Mock(accepted=True), NS(status=4, result=result)]
        self.assertIs(CLIENT.CornerReach.action(node, Mock(), 'goal', 30), result)
        node.cancel.assert_not_called()

    def test_execution_requires_explicit_geometry_and_joints(self):
        with patch('sys.stderr'), self.assertRaises(SystemExit):
            CLIENT.parse_args(['--execute', 'simulation'])

    def test_mock_cannot_execute_on_hardware(self):
        with patch('sys.stderr'), self.assertRaises(SystemExit):
            CLIENT.parse_args(['--source', 'mock', '--execute', 'hardware',
                               '--wrist-offset', '0', '0', '.12', '--quaternion', '0', '0', '0', '1',
                               '--allowed-joints', 'right_a'])

    def test_nan_timeout_rejected(self):
        with patch('sys.stderr'), self.assertRaises(SystemExit):
            CLIENT.parse_args(['--timeout', 'nan'])

    def test_action_timeout_cancels_accepted_goal(self):
        handle = NS(accepted=True)
        node = Mock()
        node.wait.side_effect = [handle, RuntimeError('timeout')]
        handle.get_result_async = Mock()
        with self.assertRaises(RuntimeError):
            CLIENT.CornerReach.action(node, Mock(), 'goal', 30)
        node.cancel.assert_called_once_with(handle)

    def test_late_acceptance_is_cancelled_not_retried(self):
        handle = NS(accepted=True)
        node, client = Mock(), Mock()
        node.wait.side_effect = [RuntimeError('acceptance timeout'), handle]
        with self.assertRaises(RuntimeError):
            CLIENT.CornerReach.action(node, client, 'goal', 30)
        node.cancel.assert_called_once_with(handle)
        client.send_goal_async.assert_called_once_with('goal')

    def test_ctrl_c_cancels_accepted_goal(self):
        handle = Mock(accepted=True)
        node = Mock()
        node.wait.side_effect = [handle, KeyboardInterrupt()]
        with self.assertRaises(KeyboardInterrupt):
            CLIENT.CornerReach.action(node, Mock(), 'goal', 30)
        node.cancel.assert_called_once_with(handle)

    def test_goal_rejection_does_not_cancel_or_retry(self):
        node, client = Mock(), Mock()
        node.wait.return_value = NS(accepted=False)
        with self.assertRaises(RuntimeError):
            CLIENT.CornerReach.action(node, client, 'goal', 30)
        node.cancel.assert_not_called()
        client.send_goal_async.assert_called_once()

    def test_both_action_status_and_moveit_code_required(self):
        for status, code in [(6, 1), (4, -1)]:
            node = Mock()
            node.wait.side_effect = [Mock(accepted=True), NS(status=status, result=NS(error_code=NS(val=code)))]
            with self.assertRaises(RuntimeError):
                CLIENT.CornerReach.action(node, Mock(), 'goal', 30)
            node.cancel.assert_not_called()  # Already terminal; no motion retry/cancel.

    def test_revalidation_rejects_moved_target(self):
        node = Mock()
        node.args.target_tolerance = .015
        node.target.return_value = Observation((.6, 0, 0), 'pelvis', 10_000_000_000)
        original = Observation((.4, 0, 0), 'pelvis', 9_000_000_000)
        with self.assertRaisesRegex(RuntimeError, 'Target moved'):
            CLIENT.CornerReach.revalidate(node, Mock(), original)

    def test_revalidation_rejects_changed_scene(self):
        node = Mock()
        node.args.target_tolerance = .015
        original = Observation((.4, 0, 0), 'pelvis', 9_000_000_000)
        node.target.return_value = original
        node.scene_before = 'old geometry'
        node.scene_snapshot.return_value = 'new geometry'
        with self.assertRaisesRegex(RuntimeError, 'Collision scene changed'):
            CLIENT.CornerReach.revalidate(node, Mock(), original)

    def test_scene_publication_stamps_are_ignored_but_pose_changes_are_not(self):
        scene_a = {'header': {'stamp': {'sec': 1}, 'frame_id': 'pelvis'}, 'x': .1}
        scene_b = {'header': {'stamp': {'sec': 2}, 'frame_id': 'pelvis'}, 'x': .1}
        self.assertEqual(CLIENT.without_stamps(scene_a), CLIENT.without_stamps(scene_b))
        scene_b['x'] = .2
        self.assertNotEqual(CLIENT.without_stamps(scene_a), CLIENT.without_stamps(scene_b))


if __name__ == '__main__':
    unittest.main()
