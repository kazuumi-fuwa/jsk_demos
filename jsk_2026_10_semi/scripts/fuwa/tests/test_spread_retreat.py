"""Offline tests for the post-SPREAD retreat (no ROS graph, MoveIt or robot)."""
import copy
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

import yaml
from moveit_msgs.msg import RobotState

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
from g1_measured_spread import run_retreat  # noqa: E402

WALK = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())


def session(opt, execute=None, confirm=True):
    calls = []
    node = SimpleNamespace(
        confirm=lambda phrase: calls.append(('confirm', phrase)) or confirm,
        fk=lambda state: {'left': [0.61, 0.27, 0.18], 'right': [0.61, -0.27, 0.18]})
    s = SimpleNamespace(node=node, opt=opt, execute=execute, calls=calls,
                        cfg={'measured_table': {'near_edge_distance_m': 0.11}, 'sequence': {'nominal_walk': True}})
    s.solve = lambda seed, target: (calls.append(('solve', target)) or {}, {})
    s.stage = lambda name, state, waist, **kw: (calls.append(('stage', name)) or state, waist)
    s.walk = lambda step, state, waist, nominal_input, nominal=None: (
        calls.append(('walk', step['name'], nominal)) or state, waist)
    return s


class RetreatTest(unittest.TestCase):
    def test_raise_then_walk_back(self):
        s = session(copy.deepcopy(WALK))
        run_retreat(s, RobotState(), None)
        spread = next(x['target'] for x in WALK['sequence'] if x['name'] == 'SPREAD')
        self.assertEqual(s.calls[0][0], 'solve')
        self.assertAlmostEqual(s.calls[0][1][1], spread[1] + WALK['return']['raise_m'])
        self.assertEqual(s.calls[0][1][2], spread[2])  # waist pitch kept
        self.assertEqual(s.calls[1:], [('stage', 'RAISE'), ('walk', 'WALK_BACK', 0.80)])

    def test_execute_requires_open_hands(self):
        s = session(copy.deepcopy(WALK), execute='hardware', confirm=False)
        with self.assertRaises(RuntimeError):
            run_retreat(s, RobotState(), None)
        self.assertEqual(s.calls, [('confirm', 'HANDS OPEN')])

    def test_rejects_hands_over_table(self):
        opt = copy.deepcopy(WALK)
        opt['return']['walk_back']['back_to_m'] = 0.65
        s = session(opt)
        with self.assertRaises(ValueError):
            run_retreat(s, RobotState(), None)
        self.assertNotIn('walk', [c[0] for c in s.calls])

    def test_rejects_large_raise(self):
        opt = copy.deepcopy(WALK)
        opt['return']['raise_m'] = 0.4
        with self.assertRaises(ValueError):
            run_retreat(session(opt), RobotState(), None)


if __name__ == '__main__':
    unittest.main()
