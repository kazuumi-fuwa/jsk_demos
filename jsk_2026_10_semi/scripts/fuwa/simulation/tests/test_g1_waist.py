from pathlib import Path
import sys
import unittest
import numpy as np
import mujoco
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_g1_cloth import parse_inputs, build_scene
from g1_ik import ARM_NAMES, WAIST_NAMES, solve_wrist
from g1_waist_analysis import orientation_matrix, world_target, seeds

class WaistTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg,cloth=parse_inputs('simulation/config/g1_measured.yaml')
        if not Path(cls.cfg['model']['description_dir']).expanduser().exists(): raise unittest.SkipTest('G1 model unavailable')
        cls.model,cls.data,_=build_scene(cls.cfg,cloth,False,include_waist=True)

    def test_fixed_base_limits_and_frames(self):
        m,d=self.model,self.data
        self.assertEqual(m.njnt,17)
        self.assertEqual({m.joint(i).name for i in range(m.njnt)},set(ARM_NAMES+WAIST_NAMES))
        self.assertAlmostEqual(d.body('pelvis').xpos[2],.8)
        np.testing.assert_allclose(world_target(d,[.2,.28,.05]),d.body('pelvis').xpos+[.2,.28,.05])
        r=orientation_matrix([.230,.512,-.145,.815]);np.testing.assert_allclose(r.T@r,np.eye(3),atol=1e-7)
        for n in WAIST_NAMES: self.assertTrue(m.jnt_limited[m.joint(n).id])

    def test_ik_modes_keep_fixed_variables_and_limits(self):
        m,d=self.model,self.data;initial=d.qpos.copy()
        target=np.array([d.site(s+'_wrist').xpos.copy() for s in ('left','right')]);target[0,2]+=.02
        ori=np.array([d.site(s+'_wrist').xmat.reshape(3,3).copy() for s in ('left','right')])
        for mode in ('arm_only','arm_with_waist_pitch','arm_with_waist'):
            result,q=solve_wrist(m,initial,initial,target,self.cfg['ik'],(0,),mode,ori)
            self.assertTrue(result['success'],result)
            for n in ARM_NAMES[7:]: self.assertEqual(q[m.jnt_qposadr[m.joint(n).id]],initial[m.jnt_qposadr[m.joint(n).id]])
            if mode != 'arm_with_waist':
                for n in (WAIST_NAMES if mode=='arm_only' else WAIST_NAMES[:2]): self.assertEqual(q[m.jnt_qposadr[m.joint(n).id]],initial[m.jnt_qposadr[m.joint(n).id]])
            for j in range(m.njnt): self.assertTrue(m.jnt_range[j,0]<=q[m.jnt_qposadr[j]]<=m.jnt_range[j,1])
        self.assertEqual(len(seeds(m,initial,(0,),'arm_with_waist',3,42)),3)

    def test_shared_waist_simultaneous_ik(self):
        m,d=self.model,self.data;target=np.array([d.site(s+'_wrist').xpos.copy() for s in ('left','right')]);target[:,2]+=.01
        result,q=solve_wrist(m,d.qpos.copy(),d.qpos.copy(),target,self.cfg['ik'],(0,1),'arm_with_waist')
        self.assertTrue(result['success'],result)
        self.assertIsNotNone(q)

if __name__=='__main__': unittest.main()
