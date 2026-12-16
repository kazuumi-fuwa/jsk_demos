import copy
from pathlib import Path
import sys
import unittest
import numpy as np
import mujoco
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_ik import ARM_NAMES,WAIST_NAMES,solve_wrist
from g1_trajectory_replay import transform_points,make_report
from simulate_cloth import load_config
from simulate_g1_cloth import parse_inputs,build_scene

class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg,cls.cloth=parse_inputs('simulation/config/g1_measured.yaml')
        if not Path(cls.cfg['model']['description_dir']).expanduser().exists(): raise unittest.SkipTest('G1 model unavailable')
        cls.old=load_config('simulation/config/cloth_simulation.yaml')
        cls.plan=yaml.safe_load(Path('simulation/config/near_edge_candidate.yaml').read_text())

    def test_transform_near_edge_and_dimensions(self):
        points=np.array([[-.73,.30,1.10],[-.20,-.30,.75],[.20,.30,.90]])
        actual=transform_points(points,self.old,self.cloth)
        expected=[[-.8436,.28,1.05],[-.25,-.28,.70],[.25,.28,.85]]
        np.testing.assert_allclose(actual,expected,atol=1e-12)
        np.testing.assert_allclose(points[0],[-.73,.30,1.10])

    def test_simultaneous_grasp_fk_and_offset(self):
        m,d,_=build_scene(self.cfg,self.cloth,False,True);q=d.qpos.copy()
        targets=np.array([d.site(s+'_grasp').xpos.copy() for s in ('left','right')])
        for side in ('left','right'):
            self.assertGreater(np.linalg.norm(d.site(side+'_grasp').xpos-d.site(side+'_wrist').xpos),.01)
        result,next_q=solve_wrist(m,q,q,targets,self.cfg['ik'],(0,1),'arm_with_waist',site_suffix='grasp')
        self.assertTrue(result['success'],result);np.testing.assert_allclose(next_q,q)

    def test_report_stops_after_failure_and_respects_joint_limits(self):
        report=make_report(self.cfg,self.cloth,self.old,self.plan,.5,20)
        statuses=[p['success'] for p in report['points']]
        if False in statuses:
            i=statuses.index(False);self.assertTrue(all(x is None for x in statuses[i+1:]))
        m,d,_=build_scene(self.cfg,self.cloth,False,True)
        self.assertEqual(report['success_count'],sum(x is True for x in statuses))
        for row in report['points']:
            if row['success'] is not True: continue
            self.assertEqual(row['contacts'],[])
            for n in ARM_NAMES+WAIST_NAMES:
                j=m.joint(n).id;v=row['joint_positions'][n]
                self.assertTrue(m.jnt_range[j,0]<=v<=m.jnt_range[j,1])
            self.assertLessEqual(max(row['position_errors_m']),self.cfg['ik']['position_tolerance_m'])

if __name__=='__main__': unittest.main()
