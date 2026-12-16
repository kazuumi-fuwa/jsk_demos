from pathlib import Path
import sys,tempfile,unittest
import numpy as np
import mujoco,yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_g1_cloth import parse_inputs
from g1_physical_cloth import PhysicalSession

class HandGraspTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg,cls.cloth=parse_inputs('simulation/config/g1_measured.yaml');cls.cfg['robot']['near_edge_distance_m']=.4
        if not Path(cls.cfg['model']['description_dir']).expanduser().exists():raise unittest.SkipTest('External G1 model unavailable')
        cls.settings=yaml.safe_load(Path('simulation/config/g1_hand_grasp.yaml').read_text())
    def make(self):return PhysicalSession(self.cfg,self.cloth,self.settings)

    def test_initial_pinch_fk_clearance_and_mimic(self):
        s=self.make();m,d=s.model,s.data;self.assertEqual((len(s.finger_primary),len(s.finger_mimic)),(12,12));self.assertEqual(s.hand_intersections(),[])
        self.assertLess(max(s.grip_errors()),1e-6);self.assertAlmostEqual(np.linalg.norm(d.site('left_grasp').xpos-d.site('right_grasp').xpos),.56,places=3)
        self.assertTrue(all(a.dist > -.0002 for a in d.contact[:d.ncon] if -1 in (a.geom1,a.geom2)))
        for side in 'LR':
            def geom(name):
                b=m.body(side+'_'+name).id;return next(g for g in range(m.body_geomadr[b],m.body_geomadr[b]+m.body_geomnum[b]) if m.geom_contype[g])
            segment=np.zeros(6);gap=mujoco.mj_geomDistance(m,d,geom('thumb_distal'),geom('index_intermediate'),.1,segment)
            self.assertGreater(gap,.008);self.assertLess(gap,.03)
            site=d.site(('left' if side=='L' else 'right')+'_grasp').xpos
            np.testing.assert_allclose(site,(segment[:3]+segment[3:])/2,atol=1e-8)
        for name,(parent,mult,offset) in s.finger_mimic.items():
            pos=lambda n:d.qpos[m.jnt_qposadr[m.joint(n).id]]
            self.assertAlmostEqual(pos(name),mult*pos(parent)+offset,places=10)

    def test_pose_ik_and_physical_follow(self):
        s=self.make()
        for _ in range(1000):s.step()
        start=np.array([s.data.site(side+'_grasp').xpos.copy() for side in ('left','right')]);corners=s.data.flexvert_xpos[s.corner_indices].copy();goal=start.copy();goal[:,0]+=.02
        orientation=np.array([s.data.site(side+'_grasp').xmat.reshape(3,3).copy() for side in ('left','right')])
        r=s.ik(goal,True,orientation);self.assertTrue(r['success'],r);self.assertLess(max(r['orientation_errors_rad']),.1)
        for _ in range(500):s.step()
        hands=np.array([s.data.site(side+'_grasp').xpos.copy() for side in ('left','right')]);after=s.data.flexvert_xpos[s.corner_indices]
        self.assertTrue(np.all(hands[:,0]-start[:,0]>.001));self.assertTrue(np.all(after[:,0]-corners[:,0]>.001))
        self.assertLess(s.metrics()['stretch_ratio'],1.2);self.assertLess(max(s.grip_errors()),.03)

    def test_open_close_and_record_replay(self):
        s=self.make();before=s.data.qpos[s.finger_qadr].copy()
        for side in ('left','right'):s.set_hand_closure(side,0.)
        for _ in range(800):s.step()
        self.assertGreater(float(np.linalg.norm(s.data.qpos[s.finger_qadr]-before)),.1);self.assertEqual(s.hand_intersections(),[])
        for side in ('left','right'):s.set_hand_closure(side,1.)
        for _ in range(400):s.step()
        expected=s.data.qpos.copy()
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'hands.json';s.save(path);s.load(path)
            while s.step():pass
            np.testing.assert_allclose(s.data.qpos,expected,atol=1e-10)

if __name__=='__main__':unittest.main()
