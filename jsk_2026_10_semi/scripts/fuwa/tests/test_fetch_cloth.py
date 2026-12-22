"""Offline: --fetch geometry, short words, turning, the pretend room and the monitor. No ROS graph."""
from argparse import Namespace
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / d) for d in ('motion', 'perception', 'simulation', 'tools')]

import fetch_cloth as fetch  # noqa: E402
import mock_world  # noqa: E402
import perception_monitor as monitor  # noqa: E402
import short_words as words  # noqa: E402
from cloth_pick_stages import load_pick_config  # noqa: E402
from g1_base_walk import turn_plan  # noqa: E402
from g1_spread_sequence import argument_errors  # noqa: E402
from table_edge import estimate_table_edges  # noqa: E402

OPT = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
TABLE = yaml.safe_load((ROOT / 'config/spread_measured.yaml').read_text())['measured']
CFG, SURFACE = fetch.load_fetch(OPT), load_pick_config(OPT)['surface']
PICK = load_pick_config(OPT)


class GeometryTests(unittest.TestCase):
    def assertPose(self, a, b):
        np.testing.assert_allclose(a, b, atol=1e-9)

    def test_turning_right_moves_the_table_to_the_left(self):
        self.assertPose(fetch.after_motion((.96, 0., 0.), 0., -math.pi / 2), (0., .96, math.pi / 2))

    def test_there_and_back_restores_the_table(self):
        pose = start = (.96, .03, .05)
        for forward, turn in ((0., -1.5), (.2, 0.), (.27, 0.), (-.47, 0.), (0., 1.5)):
            pose = fetch.after_motion(pose, forward, turn)
        self.assertPose(pose, start)

    def test_stand_is_right_of_the_start_and_ahead_after_the_turn(self):
        box = fetch.assumed_stand(CFG, PICK, TABLE)
        self.assertAlmostEqual(box['center'][0], 0., places=4)
        self.assertLess(box['center'][1], -CFG['cloth_near_m'])
        x, y, yaw = fetch.after_motion((*box['center'][:2], box['yaw']), 0., CFG['turn_to_cloth_rad'])
        self.assertPose((y, yaw), (0., 0.))
        self.assertAlmostEqual(x - box['size'][0] / 2, CFG['cloth_near_m'] - SURFACE['margin_near_m'])

    def test_stand_keeps_its_place_relative_to_the_table(self):
        old, box = (.96, 0., .1), fetch.assumed_stand(CFG, PICK, TABLE)
        new = fetch.after_motion(old, .3, -.7)
        moved = fetch.carried(box, old, new)
        self.assertPose((*moved['center'][:2], moved['yaw']),
                        fetch.after_motion((*box['center'][:2], box['yaw']), .3, -.7))

    def test_edge_yaw_is_the_turn_that_squares_up(self):
        half = .28
        for yaw in (-.1, .1):
            e = -math.sin(yaw) * half, math.cos(yaw) * half
            corners = {'left': [.6 + e[0], e[1], -.1], 'right': [.6 - e[0], -e[1], -.1]}
            self.assertAlmostEqual(fetch.edge_yaw(corners), yaw)

    def test_typed_turn(self):
        self.assertEqual(fetch.parse_turn(''), 0.)
        self.assertAlmostEqual(fetch.parse_turn('-7'), math.radians(-7))
        for bad in ('left', '25', 'nan'):
            with self.assertRaises(ValueError):
                fetch.parse_turn(bad)

    def test_turn_plan(self):
        self.assertEqual(turn_plan(-1.5, .3), (-.3, 5.))
        for bad in ((1., .6), (1., 0.), (4., .3), (float('nan'), .3)):
            with self.assertRaises(ValueError):
                turn_plan(*bad)


class AlignTests(unittest.TestCase):
    """align_to_table with a pretend robot that turns and steps imperfectly."""

    def align(self, pose, scale=1., reader=True, blind=False, side=True, answers=None):
        world, commands, looks = {'pose': pose}, [], []

        class Reader:
            def latest(self, expected, window=1.):
                looks.append(window)
                x, y, yaw = world['pose']
                if len(looks) <= blind:
                    return {'near_m': None, 'offer': False, 'text': 'no estimate'}
                return {'near_m': x, 'offer': True, 'text': '', 'yaw_rad': yaw, 'centre_y_m': y if side else None}

        def move(session, state, waist, label, forward=0., turn=0., side=0.):
            commands.append((label, turn or side))
            predicted = fetch.after_motion(fetch.table_pose(session.cfg['measured_table']), 0., turn, side)
            world['pose'] = fetch.after_motion(world['pose'], 0., turn * scale, side * scale)
            place(session, predicted)
            return state, waist

        def place(session, pose):
            t = session.cfg['measured_table']
            t['near_edge_distance_m'], t['table_center_y_m'], t['yaw_rad'] = pose
        table = {**TABLE, 'near_edge_distance_m': .96, 'table_center_y_m': 0., 'yaw_rad': 0.}
        session = Namespace(cfg={'measured_table': table, 'sequence': {'align': CFG}},
                            table_reader=Reader() if reader else None, node=None)
        with (patch.object(fetch, 'move', move), patch.object(fetch, 'place', place),
              patch('g1_measured_spread.ask', lambda node, prompt: answers.pop(0))):
            moved = fetch.align_to_table(session, 's', 'w', 'ALIGN_TURN', 'ALIGN_SIDE', answers is not None)[2]
        return world['pose'], commands, moved

    def test_direction_first_then_sideways_until_both_fit(self):
        for start in ((.96, .12, .17), (1.0, -.15, -.14), (.90, 0., .2), (.96, .3, 0.)):
            for scale in (.8, 1., 1.2):
                (x, y, yaw), commands, moved = self.align(start, scale)
                self.assertTrue(moved)
                self.assertLessEqual(abs(y), CFG['side_tolerance_m'] + 1e-9, (start, scale))
                self.assertLessEqual(abs(yaw), CFG['turn_tolerance_rad'] + 1e-9)
        self.assertEqual(self.align((.96, .12, .17))[1][0][0], 'ALIGN_TURN')
        self.assertEqual(self.align((.96, .12, 0.))[1], [('ALIGN_SIDE', .12)])     # table left: step left

    def test_stays_still_when_square_or_when_nothing_is_seen(self):
        for kw in ({}, {'blind': 99}, {'reader': False}):
            pose = (.96, .01, .02) if not kw else (.96, .2, .2)
            self.assertEqual(self.align(pose, **kw)[1:], ([], False))
        self.assertEqual(self.align((.96, .2, .0), side=False)[1:], ([], False))   # sides hidden: no guessing

    def test_missing_pictures_are_waited_for_then_the_operator_decides(self):
        start = (.96, .12, .0)
        self.assertEqual(len(self.align(start, blind=2)[1]), 1)                               # no question needed
        self.assertEqual(len(self.align(start, blind=4, answers=['', 'again'])[1]), 1)        # Enter is no answer
        self.assertEqual(self.align(start, blind=99, answers=['skip'])[1], [])
        with self.assertRaises(RuntimeError):
            self.align(start, blind=99, answers=['stop'])

    def test_far_off_is_refused_and_a_robot_that_does_not_move_is_not_pushed_forever(self):
        with self.assertRaises(ValueError):
            self.align((.96, .5, 0.))
        self.assertEqual(len(self.align((.96, .2, 0.), scale=0.)[1]), 2 * CFG['max_corrections'])


class ArgumentTests(unittest.TestCase):
    def test_fetch_picks_the_cloth_itself(self):
        base = dict(near_m=.96, mode='hardware', execute=True, return_from=None, pick_from='live', approach=True,
                    walk_mode='script', nominal_walk=False, reach_only=False, stop_after=None, handover=False, fetch=True)
        self.assertEqual(argument_errors(Namespace(**base), OPT), [])
        self.assertTrue(argument_errors(Namespace(**{**base, 'handover': True}), OPT))
        self.assertTrue(argument_errors(Namespace(**{**base, 'near_m': None}), OPT))


class WordTests(unittest.TestCase):
    def test_each_kind_of_step_has_its_own_word(self):
        for phrase, word in (('EXECUTE HARDWARE LIFT 1/1', 'go'), ('WALK DRAW 0.280 m', 'walk'),
                             ('TURN TURN_TO_CLOTH -90 deg', 'turn'), ('SIDESTEP ALIGN_SIDE left 0.080 m', 'side'), ('SAFE POSE', 'safe'), ('HANDS OPEN', 'open')):
            self.assertEqual(words.short(phrase), word)
            for text in (word, word.upper() + '\n', phrase):
                self.assertTrue(words.accepted(text, phrase))
            for text in ('', '\n', 'y', 'cam', 'walk' if word != 'walk' else 'go'):
                self.assertFalse(words.accepted(text, phrase))

    def test_skipping_a_check_needs_the_full_phrase(self):
        for phrase in ('DESCEND UNCHECKED', 'SAFE POSE UNCHECKED'):
            self.assertEqual(words.short(phrase), phrase)
            self.assertFalse(words.accepted('safe', phrase))
            self.assertFalse(words.accepted(phrase.lower(), phrase))

    def test_answers_and_descriptions(self):
        self.assertEqual([words.expand(t) for t in ('cam', 'EST', 'keep', '0.39', '')],
                         ['CAMERA', 'ESTIMATE', 'CONTINUE DRAW', '0.39', ''])
        for step in OPT['sequence']:
            self.assertTrue(words.describe(step['name']), step['name'])
        self.assertEqual(words.describe('PICK_APPROACH_2'), words.STAGES['PICK_APPROACH'])
        self.assertEqual(words.describe('TURN_TO_TABLE_FIX'), words.STAGES['TURN_TO_TABLE_FIX'])
        self.assertEqual(words.describe('SOMETHING'), '')


class PretendRoomTests(unittest.TestCase):
    def test_drive(self):
        np.testing.assert_allclose(mock_world.drive((0., 0., -math.pi / 2), .1, 0., 5.), (0., -.5, -math.pi / 2), atol=1e-9)

    def test_real_estimator_reads_the_rendered_table(self):
        pitch = math.radians(47.6)
        link = np.array([[math.cos(pitch), 0., math.sin(pitch)], [0., 1., 0.], [-math.sin(pitch), 0., math.cos(pitch)]])
        T = mock_world.pose(link @ mock_world.R_LINK_OPTICAL, [.054, .018, .8 + .474])
        boxes = mock_world.furniture((.80, 0.), 0., .5, .6, .7, (60, 110, 160))
        _, depth = mock_world.render(boxes, T, mock_world.K_DEPTH)
        T = T.copy()
        T[2, 3] -= .8
        table = {'table_depth_m': .5, 'table_height_m': .7, 'pelvis_height_m': .8}
        self.assertAlmostEqual(estimate_table_edges(depth, mock_world.K_DEPTH, T, table)['near_m'], .80, delta=.01)


class CameraRangeTests(unittest.TestCase):
    def test_whole_cloth_is_in_the_colour_image_from_view_to_target(self):
        pitch = math.radians(47.6)
        link = np.array([[math.cos(pitch), 0., math.sin(pitch)], [0., 1., 0.], [-math.sin(pitch), 0., math.cos(pitch)]])
        T, half = mock_world.pose(link @ mock_world.R_LINK_OPTICAL, [.054, .018, .474]), TABLE['cloth_width_m'] / 2
        seen = lambda near: mock_world.project([[near + d, y, -.1] for d in (0., TABLE['cloth_length_m'])
                                                for y in (half, -half)], T)[1].all()
        self.assertTrue(seen(CFG['view_near_m']))
        self.assertTrue(seen(OPT['pick']['approach']['target_x_m'] + OPT['pick']['approach']['tolerance_m']))
        self.assertFalse(seen(CFG['cloth_near_m']))      # why WALK_TO_VIEW exists


class MonitorTests(unittest.TestCase):
    LIMITS = {'spacing_m': (.48, .64), 'max_height_difference_m': .03,
              'workspace_min': np.array([-.5, -.6, -.3]), 'workspace_max': np.array([1., .6, .8])}
    CORNERS = [(1.16, .28, -.1), (.6, .28, -.1), (.6, -.28, -.1), (1.16, -.28, -.1)]

    def test_cloth_line(self):
        self.assertTrue(monitor.cloth_line(self.CORNERS, .1, self.LIMITS)[1])
        for corners, age in ((None, float('inf')), (self.CORNERS, 5.), ([(x, y / 2, z) for x, y, z in self.CORNERS], .1)):
            self.assertFalse(monitor.cloth_line(corners, age, self.LIMITS)[1])

    def test_missing_images_still_give_a_picture(self):
        image = monitor.compose([(None, 'MASK', float('inf')), (np.zeros((480, 848, 3), np.uint8), 'CORNERS', .1),
                                 (None, 'DEPTH', float('inf'))], [('STEP 右', monitor.GREY)])
        self.assertEqual(image.shape[1:], (3 * monitor.PANEL[0], 3))


if __name__ == '__main__':
    unittest.main()
