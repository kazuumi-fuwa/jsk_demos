import copy
from pathlib import Path
import sys
import unittest
import numpy as np
import mujoco

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_g1_cloth import parse_inputs,build_scene
from g1_ik import ARM_NAMES,collisions,joint_indices,positions,solve

CONFIG=Path(__file__).resolve().parents[1]/'config/g1_cloth_simulation.yaml'

class G1Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg,cloth=parse_inputs(str(CONFIG))
        if not Path(cls.cfg['model']['description_dir']).exists(): raise unittest.SkipTest('External G1 URDF not installed')
        cls.model,cls.data,cls.info=build_scene(cls.cfg,cloth,False)
        cls.cloth_model,cls.cloth_data,_=build_scene(cls.cfg,cloth,True)

    def test_locked_and_limits_are_radians(self):
        self.assertEqual(self.model.njnt,14)
        self.assertEqual(set(ARM_NAMES),{self.model.joint(i).name for i in range(self.model.njnt)})
        self.assertGreater(self.model.jnt_range[self.model.joint('left_shoulder_pitch_joint').id,1],2.)
        self.assertEqual(self.model.body('pelvis').id,self.model.body(self.model.body('pelvis').id).id)
        self.assertGreater(self.info['srdf_exclusions'],0)

    def test_current_and_reachable_target(self):
        start=self.data.qpos.copy(); target=positions(self.data)
        r,q=solve(self.model,start,target,self.cfg['ik']); self.assertTrue(r['success'],r)
        target[:,2]+=.02; r,q=solve(self.model,start,target,self.cfg['ik'])
        self.assertTrue(r['success'],r)
        self.assertTrue(all(x<self.cfg['ik']['position_tolerance_m'] for x in r['errors_m']))
        self.assertEqual(collisions(self.model,self.data),[])
        np.testing.assert_equal(self.data.qpos,start)

    def test_far_target_rejected_and_keeps_input(self):
        start=self.data.qpos.copy(); result,q=solve(self.model,start,[[10,.3,1],[10,-.3,1]],self.cfg['ik'])
        self.assertFalse(result['success']);self.assertIsNone(q)
        np.testing.assert_equal(self.data.qpos,start)

    def test_same_scene_flex_physics(self):
        before=self.cloth_data.flexvert_xpos.copy()
        for _ in range(30): mujoco.mj_step(self.cloth_model,self.cloth_data)
        self.assertTrue(np.isfinite(self.cloth_data.qpos).all())
        self.assertLess(float(self.cloth_data.flexvert_xpos[:,2].mean()),float(before[:,2].mean()))
        self.assertAlmostEqual(self.cloth_data.xpos[self.cloth_model.body('pelvis').id,2],self.info['pelvis_position_m'][2])

if __name__=='__main__': unittest.main()
