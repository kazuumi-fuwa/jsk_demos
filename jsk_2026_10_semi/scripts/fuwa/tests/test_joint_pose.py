import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'motion'))
from joint_pose import GROUPS, validate_pose


class PoseFormatTests(unittest.TestCase):
    def pose(self, group='right_arm'):
        return {'version': 1, 'group': group, 'stamp': {'sec': 1, 'nanosec': 5},
                'positions': dict.fromkeys(GROUPS[group], 0.0)}

    def test_each_group_has_only_arm_joints(self):
        for group in GROUPS:
            self.assertIs(validate_pose(self.pose(group))['group'], group)
            self.assertTrue(all(name.startswith(('right_', 'left_')) for name in GROUPS[group]))
            self.assertFalse(any('hand' in n or 'waist' in n for n in GROUPS[group]))

    def test_rejects_missing_extra_nonfinite_and_bad_timestamp(self):
        for change in ('missing', 'extra', 'nan', 'stamp'):
            pose = self.pose()
            if change == 'missing': pose['positions'].pop(next(iter(pose['positions'])))
            if change == 'extra': pose['positions']['waist_yaw_joint'] = 0.0
            if change == 'nan': pose['positions'][GROUPS['right_arm'][0]] = math.nan
            if change == 'stamp': pose['stamp']['sec'] = 0; pose['stamp']['nanosec'] = 0
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_pose(pose)


if __name__ == '__main__':
    unittest.main()
