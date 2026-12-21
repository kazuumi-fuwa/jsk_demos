"""Camera distance in the spread sequence: decisions and prompts with a fake robot and reader; no ROS traffic."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
sys.path.insert(0, str(ROOT / 'perception'))
import g1_measured_spread as spread
import table_camera as tc
from table_edge_reader import summarize

OPT = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
TABLE = yaml.safe_load((ROOT / 'config/spread_measured.yaml').read_text())['measured']
STEPS = {s['name']: s for s in OPT['sequence']}


def seen(near, offer=True):
    return {'near_m': near, 'offer': offer and near is not None, 'text': f'near {near}'}


class FakeReader:
    def __init__(self, *estimates):
        self.estimates, self.expected = list(estimates), []

    def latest(self, expected_m, max_age_s=1.):
        self.expected.append(round(expected_m, 4))
        return self.estimates.pop(0)


class FakeRobot(spread.WalkSession):
    """WalkSession without MoveIt: records walks, prompts, scene updates and records."""

    def __init__(self, reader=None, answers=(), near=.96, execute='hardware', walk='script'):
        self.cfg = {'measured_table': {**TABLE, 'near_edge_distance_m': near, 'yaw_rad': 0.},
                    'sequence': {'walk': walk},
                    'planning': {'pelvis_height': {'tolerance': 1e-6}, 'position_tolerance': .01}}
        self.opt, self.execute, self.check = OPT, execute, spread.execution_check(OPT)
        self.table_reader, self.answers, self.table_estimated = reader, list(answers), False
        self.walks, self.prompts, self.rows, self.sweeps, self.confirmed = [], [], [], [], []
        hands = {'left': [0., 0., 0.], 'right': [0., 0., 0.]}
        self.node = SimpleNamespace(fk=lambda s: hands, scene_snapshot=lambda: '{}', confirm=self.confirm)

    def confirm(self, phrase):
        self.confirmed.append(phrase)
        return self.answers.pop(0) == phrase

    def script_walk(self, label, distance):
        self.walks.append((label, round(distance, 4)))

    def sweep(self, state, start, end):
        self.sweeps.append((round(start, 4), round(end, 4)))

    def set_table(self, near, y, yaw, confirm=None):
        spread.set_table_pose(self.cfg, near, y, yaw)

    def fresh(self):
        return STATE, {}

    def valid(self, state):
        pass

    def record(self, **row):
        self.rows.append(row)

    def answer(self, node, prompt):
        self.prompts.append(prompt)
        return self.answers.pop(0)

    def run(self, name='APPROACH', step=None, **kw):
        with patch.object(spread, 'ask', self.answer):
            self.walk(step or STEPS[name], STATE, {}, **kw)
        return self.rows[-1]


from g1_spread_cloth import PELVIS  # noqa: E402
STATE = SimpleNamespace(joint_state=SimpleNamespace(name=[PELVIS], position=[0.]))


class ApproachTests(unittest.TestCase):
    def test_rest_of_the_walk_uses_the_checkpoint_measurement(self):
        robot = FakeRobot(FakeReader(seen(.632), seen(None)), ['0.392'])
        row = robot.run()
        self.assertEqual(robot.walks, [('APPROACH', .36), ('APPROACH REST', .242)])
        self.assertEqual(robot.sweeps, [(.96, .36)])       # whole walk checked before moving, as without a camera
        self.assertEqual((row['near_m'], row['near_source'], row['camera_near_m']), (.392, 'operator', None))
        self.assertNotIn('CAMERA', robot.prompts[-1])

    def test_without_an_estimate_the_commanded_rest_is_walked(self):
        robot = FakeRobot(FakeReader(seen(None), seen(None)), ['0.39'])
        robot.run()
        self.assertEqual(robot.walks, [('APPROACH', .36), ('APPROACH REST', .21)])
        self.assertEqual(len(robot.prompts), 1)

    def test_estimate_after_a_measured_checkpoint(self):
        robot = FakeRobot(FakeReader(seen(.632), seen(None)), ['ESTIMATE'])
        row = robot.run()
        self.assertIn('ESTIMATE to use 0.390', robot.prompts[-1])
        self.assertEqual((row['near_m'], row['near_source'], robot.table_estimated), (.39, 'estimate', True))

    def test_no_estimate_without_a_measured_checkpoint(self):
        for estimates in ((seen(None), seen(None), seen(None)),       # nothing measured on the way
                          (seen(.6), seen(.45, False), seen(None))):  # camera contradicts the estimate
            robot = FakeRobot(FakeReader(*estimates), ['ESTIMATE', '0.39'])
            self.assertEqual(robot.run()['near_source'], 'operator')
            self.assertNotIn('ESTIMATE', robot.prompts[0])
            self.assertFalse(robot.table_estimated)

    def test_unusable_checkpoint_distance_asks_the_operator(self):
        for answer, rest in (('0.65', .26), ('', .21)):
            robot = FakeRobot(FakeReader(seen(.75, False), seen(None)), ['9', answer, '0.39'])
            robot.run()
            self.assertEqual(robot.walks[-1], ('APPROACH REST', rest))

    def test_one_walk_without_a_reader_or_with_an_operator_walk(self):
        robot = FakeRobot(None, ['0.39'])
        self.assertEqual(robot.run()['near_source'], 'operator')
        self.assertEqual(robot.walks, [('APPROACH', .57)])
        self.assertNotIn('CAMERA', robot.prompts[0])
        robot = FakeRobot(FakeReader(), ['0.39'], walk='operator')
        robot.run()
        self.assertEqual(robot.walks, [])

    def test_simulation_is_unchanged(self):
        robot = FakeRobot(None, [''], execute='simulation')
        self.assertEqual(robot.run()['near_source'], 'nominal')
        self.assertEqual(robot.walks, [('APPROACH', .57)])

    def test_checkpoint_only_inside_the_walk(self):
        step = STEPS['APPROACH']
        self.assertEqual(tc.checkpoint(step, .96, .39), .60)
        self.assertIsNone(tc.checkpoint(step, .62, .39))
        self.assertIsNone(tc.checkpoint(step, .39, .96))
        self.assertIsNone(tc.checkpoint(STEPS['DRAW'], .39, .11))
        with self.assertRaises(ValueError):
            tc.checkpoint({'camera_checkpoint_near_m': 'x'}, .96, .39)


class PromptTests(unittest.TestCase):
    def draw(self, reader, answers):
        robot = FakeRobot(reader, answers, near=.39)
        return robot, robot.run('DRAW')

    def test_camera_is_accepted_after_measuring_again(self):
        robot, row = self.draw(FakeReader(seen(.105), seen(.108)), ['CAMERA'])
        self.assertIn('CAMERA to use 0.105', robot.prompts[0])
        self.assertEqual((row['near_m'], row['near_source'], row['camera_near_m'], row['dead_reckoned_near_m']),
                         (.105, 'camera', .105, .11))

    def test_camera_is_refused_when_it_no_longer_holds(self):
        for again in (seen(None), seen(.105, False), seen(.120)):
            robot, row = self.draw(FakeReader(seen(.105), again, seen(None)), ['CAMERA', '0.11'])
            self.assertEqual((row['near_m'], row['near_source']), (.11, 'operator'))

    def test_camera_typed_without_an_offer_is_rejected(self):
        for first in (seen(None), seen(.10, False)):
            robot, row = self.draw(FakeReader(first, seen(None)), ['CAMERA', '0.11'])
            self.assertEqual(row['near_source'], 'operator')

    def test_camera_outside_the_window_leads_to_a_correction_walk(self):
        robot, row = self.draw(FakeReader(seen(.15), seen(.15), seen(.11), seen(.11)), ['CAMERA', 'CAMERA'])
        self.assertEqual(robot.walks, [('DRAW', .28), ('DRAW CORRECTION', .04)])
        self.assertEqual((row['near_m'], row['near_source']), (.11, 'camera'))

    def test_enter_alone_is_never_enough_on_hardware(self):
        robot, row = self.draw(FakeReader(seen(.105), seen(.105)), ['', '0.10'])
        self.assertEqual((len(robot.prompts), row['near_m']), (2, .10))

    def test_walking_back_offers_the_camera_but_never_an_estimate(self):
        step = OPT['return']['walk_back']
        robot = FakeRobot(FakeReader(seen(.79), seen(.79)), ['CAMERA'], near=.11)
        self.assertEqual(robot.run(step=step, nominal=.80)['near_source'], 'camera')
        self.assertEqual(robot.walks, [('WALK_BACK', -.69)])
        robot = FakeRobot(FakeReader(seen(None), seen(None)), ['ESTIMATE', '0.80'], near=.11)
        self.assertEqual(robot.run(step=step, nominal=.80)['near_source'], 'operator')


class AfterLowerTests(unittest.TestCase):
    def check(self, reader, answers=(), estimated=False):
        robot = FakeRobot(reader, answers, near=.39)
        robot.table_estimated = estimated
        with patch.object(spread, 'ask', robot.answer):
            robot.check_after_lower(STATE)
        return robot, robot.cfg['measured_table']['near_edge_distance_m']

    def test_entered_value_that_agrees_or_cannot_be_checked_is_kept(self):
        for reader in (FakeReader(seen(None)), FakeReader(seen(.409)), FakeReader(seen(.371)), None):
            robot, near = self.check(reader)
            self.assertEqual((robot.prompts, near), ([], .39))

    def test_disagreement_is_resolved_by_the_operator(self):
        for answers, near in ((['CONTINUE DRAW'], .39), (['CAMERA'], .415), (['0.41'], .41), (['x', '0.41'], .41)):
            self.assertEqual(self.check(FakeReader(seen(.415), seen(.415)), answers)[1], near)
        for value in (seen(.415), seen(.60, False)):
            with self.assertRaisesRegex(RuntimeError, 'before DRAW'):
                self.check(FakeReader(value), [''])

    def test_estimate_is_always_replaced_by_a_measurement(self):
        robot, near = self.check(FakeReader(seen(.40), seen(.40)), ['CAMERA'], True)
        self.assertEqual((near, robot.table_estimated), (.40, False))
        robot, near = self.check(FakeReader(seen(None)), ['CAMERA', 'CONTINUE DRAW', '0.38'], True)
        self.assertEqual((near, len(robot.prompts)), (.38, 3))
        with self.assertRaisesRegex(RuntimeError, 'before DRAW'):
            self.check(FakeReader(seen(.39)), [''], True)


class AfterClothApproachTests(unittest.TestCase):
    def remeasure(self, reader, answers):
        robot = FakeRobot(reader, answers, near=.70)
        with patch.object(spread, 'ask', robot.answer):
            robot.remeasure_table(STATE)
        return robot, robot.cfg['measured_table']['near_edge_distance_m']

    def test_operator_chooses(self):
        for answers, near in ((['CAMERA'], .74), ([''], .70), (['0.72'], .72), (['nonsense', '0.72'], .72)):
            self.assertEqual(self.remeasure(FakeReader(seen(.74), seen(.74)), answers)[1], near)

    def test_no_question_without_a_usable_estimate(self):
        for reader in (None, FakeReader(seen(None)), FakeReader(seen(.9, False))):
            robot, near = self.remeasure(reader, [])
            self.assertEqual((robot.prompts, near), ([], .70))


class EstimateTests(unittest.TestCase):
    def frames(self, near, yaw=0., n=5, height=-.10):
        return summarize([{'near_m': None, 'near_valid': False, 'far_m': near + .5, 'far_valid': True,
                           'near_from_far_m': near, 'yaw_rad': yaw, 'plane_height_m': height, 'reason': ''}] * n, TABLE)

    def test_distance_is_given_at_the_middle_of_the_table(self):
        got = tc.choose(self.frames(.60, math.radians(5)), .10, .60)
        self.assertAlmostEqual(got['near_m'], .60 - .10 * math.tan(math.radians(5)), 4)
        self.assertTrue(got['offer'])

    def test_implausible_estimates_are_shown_but_not_offered(self):
        for summary, expected in ((self.frames(.75), .60), (self.frames(.60, height=-.03), .60)):
            got = tc.choose(summary, 0., expected)
            self.assertFalse(got['offer'])
            self.assertIn('NOT usable', got['text'])

    def test_nothing_seen(self):
        self.assertEqual(tc.choose(summarize([], TABLE), 0., .6)['near_m'], None)

    def test_a_camera_fault_is_an_answer_not_an_exception(self):
        reader = tc.TableEdgeReader.__new__(tc.TableEdgeReader)     # no source, no node: everything fails
        self.assertFalse(reader.latest(.6)['offer'])

    def test_reader_only_for_an_executed_hardware_sequence(self):
        with patch.object(tc, 'TableEdgeReader', lambda *a: 'reader'):
            cfg = {'sequence': {'x': 1}, 'measured_table': TABLE}
            self.assertEqual(tc.make_table_reader(None, cfg, 'hardware'), 'reader')
            for other, execute in ((cfg, 'simulation'), (cfg, None), ({'measured_table': TABLE}, 'hardware'),
                                   ({**cfg, 'no_spread_table': True}, 'hardware')):
                self.assertIsNone(tc.make_table_reader(None, other, execute))

    def test_reader_that_cannot_start_means_no_camera(self):
        def broken(*_):
            raise RuntimeError('no cv_bridge')
        with patch.object(tc, 'TableEdgeReader', broken):
            self.assertIsNone(tc.make_table_reader(None, {'sequence': {'x': 1}, 'measured_table': TABLE}, 'hardware'))


if __name__ == '__main__':
    unittest.main()
