from pathlib import Path
import sys,tempfile,unittest
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_g1_cloth import parse_inputs
from g1_physical_cloth import PhysicalSession,JOINTS
from evaluate_cloth import evaluate

class PhysicalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg,cls.cloth=parse_inputs('simulation/config/g1_measured.yaml');cls.cfg['robot']['near_edge_distance_m']=.4
        if not Path(cls.cfg['model']['description_dir']).expanduser().exists(): raise unittest.SkipTest('G1 model unavailable')
        cls.settings=yaml.safe_load(Path('simulation/config/g1_physical.yaml').read_text())
    def make(self):return PhysicalSession(self.cfg,self.cloth,self.settings)
    def test_trapezoid_coverage(self):
        table={'position':[0,0],'depth':.5,'width':.7,'front_width':.6,'rear_width':.7,'height':.7}
        # Rectangle covering the whole table: trapezoid mask gives complete coverage.
        vertices=np.array([[-.25,-.35,.7],[-.25,.35,.7],[.25,-.35,.7],[.25,.35,.7]])
        self.assertAlmostEqual(evaluate(vertices,np.array([[0,1,2],[1,2,3]]),table,.004)['coverage_fraction'],1.)
    def test_hold_move_waist_contact_release_and_replay(self):
        s=self.make();initial=s.metrics();self.assertLess(max(initial['grip_error_m']),1e-6);self.assertLess(initial['stretch_ratio'],1.001)
        for _ in range(1000):s.step()
        held=s.metrics();self.assertTrue(all(held['gripped']));self.assertEqual(held['robot_collisions'],[]);self.assertGreater(held['table_cloth_contacts'],0);self.assertLess(held['stretch_ratio'],1.2)
        hands=np.array([s.data.site(n+'_grasp').xpos.copy() for n in ('left','right')]);corners=s.data.flexvert_xpos[s.corner_indices].copy();goal=hands.copy();goal[:,0]+=.01
        self.assertTrue(s.ik(goal,True)['success'])
        for _ in range(700):s.step()
        after=np.array([s.data.site(n+'_grasp').xpos.copy() for n in ('left','right')]);corners_after=s.data.flexvert_xpos[s.corner_indices].copy()
        self.assertTrue(np.all(after[:,0]-hands[:,0]>.003));self.assertTrue(np.all(corners_after[:,0]-corners[:,0]>.003))
        before=s.data.flexvert_xpos.copy();waist=s.goal.copy();waist[JOINTS.index('waist_pitch_joint')]+=.03;s.set_joint_goal(waist)
        for _ in range(400):s.step()
        self.assertGreater(np.max(np.linalg.norm(s.data.flexvert_xpos-before,axis=1)),.003)
        s.grip('left',False);self.assertEqual([bool(x) for x in s.data.eq_active[s.eqids]],[False,True]);s.grip('right',False)
        z=np.mean(s.data.flexvert_xpos[:,2])
        for _ in range(500):s.step()
        self.assertLess(np.mean(s.data.flexvert_xpos[:,2]),z-.005);self.assertLess(s.metrics()['stretch_ratio'],1.2)
        expected=s.data.qpos.copy();vertices=s.data.flexvert_xpos.copy()
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'record.json';s.save(path);s.load(path)
            while s.step():pass
            np.testing.assert_allclose(s.data.qpos,expected,atol=1e-10);np.testing.assert_allclose(s.data.flexvert_xpos,vertices,atol=1e-10)
    def test_rejected_target_keeps_goal(self):
        s=self.make();before=s.goal.copy();bad=before.copy();bad[-1]=4.
        with self.assertRaises(ValueError):s.set_joint_goal(bad)
        np.testing.assert_equal(s.goal,before)

if __name__=='__main__':unittest.main()
