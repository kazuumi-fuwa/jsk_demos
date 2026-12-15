import copy
import hashlib
import json
from pathlib import Path
import sys
import unittest
import yaml
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_cloth import load_config
from manual_cloth import check_recording
from waypoint_trajectory import generate
ROOT=Path(__file__).resolve().parents[1]

class WaypointTests(unittest.TestCase):
    def test_generation_respects_speed_release_and_waits(self):
        cfg=load_config(ROOT/'config/cloth_simulation.yaml')
        plan=yaml.safe_load((ROOT/'config/near_edge_candidate.yaml').read_text())
        record,points=generate(cfg,plan); check_recording(record)
        self.assertEqual(len(points),4)
        self.assertEqual(record['samples'][-1]['gripped'],[False,False])
        self.assertEqual(len({tuple(x['left'][1:2]) for x in record['samples']}),1)
        self.assertTrue(all(abs(row['separation_m']-.6)<1e-10 for row in points))
        self.assertAlmostEqual(points[-1]['left'][0],.21)
        self.assertAlmostEqual(points[-1]['left'][2],.9)
        self.assertGreater(points[2]['hold_s'],4.)

    def test_changed_physics_is_rejected(self):
        cfg=load_config(ROOT/'config/cloth_simulation.yaml')
        plan=yaml.safe_load((ROOT/'config/near_edge_candidate.yaml').read_text())
        cfg['cloth']['mass']*=2
        with self.assertRaisesRegex(ValueError,'Configuration differs'):
            generate(cfg,plan)

if __name__=='__main__': unittest.main()
