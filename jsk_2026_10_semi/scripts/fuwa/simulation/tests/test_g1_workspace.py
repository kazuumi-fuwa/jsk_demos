from pathlib import Path
import sys
import unittest
import numpy as np
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_g1_cloth import parse_inputs,build_scene
from g1_ik import positions,site_orientations,solve_configured,joint_indices,rotation_error
from g1_workspace import config_workspace,alternative_report,targets,target_orientations

ROOT=Path(__file__).resolve().parents[1]

class WorkspaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg,cls.cloth=parse_inputs(str(ROOT/'config/g1_cloth_simulation.yaml'))
        if not Path(cls.cfg['model']['description_dir']).exists():raise unittest.SkipTest('External G1 URDF not installed')
        cls.model,cls.data,_=build_scene(cls.cfg,cls.cloth,False)
        cls.ws=config_workspace(str(ROOT/'config/g1_workspace.yaml'))

    def test_pose_ik_and_individual_arm_stays_fixed(self):
        q=self.data.qpos.copy();goal=positions(self.data);goal[0,2]+=.02
        ref=site_orientations(self.data)
        result,new=solve_configured(self.model,q,goal,self.cfg['ik'],active=(0,),orientations=ref)
        self.assertTrue(result['success'],result)
        self.assertLess(result['errors_m'][0],.01)
        self.assertLess(result['orientation_errors_rad'][0],.1)
        qa,_,_=joint_indices(self.model);np.testing.assert_allclose(new[qa[7:]],q[qa[7:]])
        np.testing.assert_allclose(self.data.qpos,q)

    def test_rotation_error_and_invalid_target(self):
        c=np.cos(.2);s=np.sin(.2);R=np.array([[c,-s,0],[s,c,0],[0,0,1]])
        np.testing.assert_allclose(rotation_error(R,np.eye(3)),[0,0,.2],atol=1e-8)
        with self.assertRaises(ValueError):
            solve_configured(self.model,self.data.qpos.copy(),positions(self.data),self.cfg['ik'],orientations=np.zeros((2,3,3)))

    def test_specified_world_palm_orientation(self):
        ws=dict(self.ws);ws['left_orientation_wxyz']=[1.,0.,0.,0.]
        refs=target_orientations(self.data,ws)
        np.testing.assert_allclose(refs[0],np.eye(3),atol=1e-12)
        np.testing.assert_allclose(refs[1],site_orientations(self.data)[1],atol=1e-12)

    def test_alternative_chain_uses_sequential_solutions(self):
        with open(ROOT/'config/g1_alternative_path.yaml') as f:plan=yaml.safe_load(f)
        result=alternative_report(self.cfg,self.cloth,self.ws,plan)
        self.assertTrue(result['all_success'],result)
        self.assertEqual(len(result['steps']),4)
        self.assertTrue(all(x['success'] and not x['contacts'] for x in result['steps']))

if __name__=='__main__': unittest.main()
