import copy
from pathlib import Path
import sys
import unittest
import numpy as np
import mujoco

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_cloth import load_config, build, run, validate
from evaluate_cloth import evaluate
CFG=Path(__file__).resolve().parents[1]/'config/cloth_simulation.yaml'

class ClothTests(unittest.TestCase):
    def test_compile_and_corners(self):
        cfg=load_config(CFG); model,data,attachments=build(cfg)
        self.assertEqual(model.nflexvert,cfg['cloth']['grid_x']*cfg['cloth']['grid_y'])
        self.assertEqual(len(attachments),2)
        self.assertEqual(model.neq,2)
        self.assertTrue(np.all(data.eq_active==1))
        self.assertAlmostEqual(attachments[0][2][0],attachments[1][2][0])
        self.assertGreater(attachments[0][2][1],attachments[1][2][1])

    def test_coverage_rejects_air_and_unions_overlap(self):
        table={'position':[0,0],'depth':1.,'width':1.,'height':1.}
        v=np.array([[-.5,-.5,1.],[.5,-.5,1.],[.5,.5,1.],[-.5,.5,1.]])
        triangles=np.array([[0,1,2],[0,2,3],[0,1,2]])
        self.assertAlmostEqual(evaluate(v,triangles,table,.004)['coverage_fraction'],1.)
        v[:,2]+=1
        self.assertEqual(evaluate(v,triangles,table,.004)['coverage_fraction'],0.)

    def test_full_physics(self):
        metrics=run(load_config(CFG),quiet=True)
        self.assertTrue(metrics['completed'],metrics)
        self.assertTrue(metrics['table_contact'])
        self.assertTrue(metrics['released'])
        self.assertLess(max(metrics['released_corner_z_change_m']),-.005)
        self.assertLess(metrics['max_grip_error_m'],.03)
        self.assertGreater(metrics['coverage_fraction'],0.)
        self.assertFalse(metrics['floor_contact'])
        self.assertTrue(metrics['stretch_warning'])

    def test_bad_separation_rejected(self):
        cfg=load_config(CFG); cfg['motion']['hand_separation']=2
        with self.assertRaises(ValueError): validate(cfg)

if __name__=='__main__': unittest.main()
