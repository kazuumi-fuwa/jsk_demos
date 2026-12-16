import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_ik import ARM_NAMES, WAIST_NAMES, rotation_error, solve_wrist
from g1_interactive import Session, rpy_matrix, matrix_rpy
from g1_waist_analysis import orientation_matrix, world_target
from simulate_g1_cloth import parse_inputs

class InteractiveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cfg,cloth=parse_inputs('simulation/config/g1_measured.yaml')
        if not Path(cfg['model']['description_dir']).expanduser().exists(): raise unittest.SkipTest('G1 model unavailable')
        cls.session=Session(cfg,cloth)

    def setUp(self):
        self.session.reset();self.session.waypoints=[]

    def test_fk_pose_ik_restoration_both_sides(self):
        s=self.session
        for side in ('left','right'):
            xyz,rpy=s.wrist_pose(side)
            for mode in ('arm_only','arm_with_waist_pitch','arm_with_waist'):
                result=s.solve(side,mode,'pose',xyz,rpy)
                self.assertTrue(result['success'],result)
                self.assertLess(result['position_error_m'],1e-8)
                self.assertLess(result['orientation_error_rad'],1e-8)

    def test_failed_ik_preserves_pose(self):
        s=self.session;before=s.data.qpos.copy();xyz,rpy=s.wrist_pose('left');xyz[0]=10
        result=s.solve('left','arm_with_waist','pose',xyz,rpy)
        self.assertFalse(result['success']);np.testing.assert_array_equal(before,s.data.qpos)

    def test_waypoint_round_trip_and_reject_bad(self):
        s=self.session;xyz,rpy=s.wrist_pose('left');w=s.waypoint('left','arm_only','pose',xyz,rpy);s.waypoints=[w]
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'waypoints.json';s.save(p);s.waypoints=[];s.load(p)
            self.assertEqual(s.waypoints,[w]);a,b=s.checked_path(w);np.testing.assert_array_equal(a,b)
            before=s.data.qpos.copy();bad=copy.deepcopy(w);bad['joint_positions'][ARM_NAMES[0]]=100
            p.write_text(json.dumps({'version':1,'waypoints':[bad]}))
            with self.assertRaises(ValueError): s.load(p)
            np.testing.assert_array_equal(before,s.data.qpos);self.assertEqual(s.waypoints,[w])

    def test_replay_rejects_interpolated_table_collision(self):
        # Candidate from a prior analysis: endpoint is approached through the table.
        s=self.session;xyz,rpy=s.wrist_pose('left');w=s.waypoint('left','arm_only','position',xyz,rpy)
        values=[-.10949058742304664,.408335148436073,.13457161657679995,.5567772685504492,-.020987358591990093,-.004947767459643985,.006615292280912399]
        w['joint_positions'].update(dict(zip(ARM_NAMES[:7],values)))
        before=s.data.qpos.copy()
        with self.assertRaisesRegex(ValueError, 'Collision along waypoint path'): s.checked_path(w)
        np.testing.assert_array_equal(before,s.data.qpos)

    def test_frames_quaternion_and_jacobian(self):
        s=self.session;m,d=s.model,s.data
        for side in ('left','right'):
            site=d.site(side+'_wrist');body=d.body(side+'_wrist_yaw_link')
            np.testing.assert_allclose(site.xpos,body.xpos,atol=1e-12);np.testing.assert_allclose(site.xmat,body.xmat,atol=1e-12)
            xyz,rpy=s.wrist_pose(side);np.testing.assert_allclose(world_target(d,xyz),site.xpos,atol=1e-12)
            R=site.xmat.reshape(3,3).copy();np.testing.assert_allclose(d.body('pelvis').xmat.reshape(3,3)@rpy_matrix(rpy),R,atol=1e-12)
            jp=np.zeros((3,m.nv));jr=np.zeros((3,m.nv));mujoco.mj_jacSite(m,d,jp,jr,m.site(side+'_wrist').id)
            probe=mujoco.MjData(m);probe.qpos[:]=d.qpos;eps=1e-6
            for name in (side+'_shoulder_pitch_joint','waist_pitch_joint'):
                j=m.joint(name).id;adr=m.jnt_qposadr[j];dof=m.jnt_dofadr[j];probe.qpos[:]=d.qpos;probe.qpos[adr]+=eps;mujoco.mj_forward(m,probe)
                np.testing.assert_allclose((probe.site(side+'_wrist').xpos-site.xpos)/eps,jp[:,dof],atol=1e-6)
                dR=probe.site(side+'_wrist').xmat.reshape(3,3);np.testing.assert_allclose(rotation_error(dR,R)/eps,jr[:,dof],atol=1e-6)
        angle=.4;np.testing.assert_allclose(orientation_matrix([0,0,np.sin(angle/2),np.cos(angle/2)]),rpy_matrix([0,0,angle]),atol=1e-12)
        np.testing.assert_allclose(rotation_error(rpy_matrix([0,0,angle]),np.eye(3)),[0,0,angle],atol=1e-12)

    def test_recorded_urdf_joint_origins(self):
        hardware=Path.home()/'g1_hardware_data/hardware_snapshot/g1.urdf'
        if not hardware.exists(): self.skipTest('Hardware URDF unavailable')
        s=self.session;model=Path(s.config['model']['description_dir']).expanduser()/s.config['model']['urdf_name']
        a,b=ET.parse(model).getroot(),ET.parse(hardware).getroot()
        for name in ('left_wrist_yaw_joint','left_shoulder_pitch_joint','waist_pitch_joint'):
            x=a.find("joint[@name='%s']/origin"%name);y=b.find("joint[@name='%s']/origin"%name)
            for key in ('xyz','rpy'): np.testing.assert_allclose([float(v) for v in x.get(key).split()],[float(v) for v in y.get(key).split()])

if __name__=='__main__': unittest.main()
