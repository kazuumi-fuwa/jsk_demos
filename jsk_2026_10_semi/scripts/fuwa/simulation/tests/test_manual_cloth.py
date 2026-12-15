import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
import mujoco

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_cloth import load_config, build, motion_stages
from manual_cloth import approach, ids, sample, save_recording, replay, check_recording
from cloth_visualization import corner_indices, write_plots
CFG=Path(__file__).resolve().parents[1]/'config/cloth_simulation.yaml'

class ManualTests(unittest.TestCase):
    def test_speed_bound(self):
        current=np.zeros((2,3)); target=np.array([[3.,4.,0.],[0.,-1.,0.]])
        out=approach(current,target,.05,.01)
        self.assertTrue(np.all(np.linalg.norm(out-current,axis=1)<=.0005+1e-12))
        self.assertTrue(np.allclose(out[0],[.0003,.0004,0]))

    def test_replay_reproduces_physics_and_release(self):
        cfg=load_config(CFG); model,data,_=build(cfg); mids,eqids=ids(model)
        records=[sample(data,mids,eqids)]; pos=data.mocap_pos[mids].copy(); target=pos.copy(); target[:,0]+=.02
        for i in range(150):
            pos=approach(pos,target,.05,model.opt.timestep); data.mocap_pos[mids]=pos
            if i==50: data.eq_active[eqids]=0
            mujoco.mj_step(model,data); records.append(sample(data,mids,eqids))
        mujoco.mj_forward(model,data); expected=data.flexvert_xpos.copy()
        with tempfile.TemporaryDirectory() as tmp:
            path=save_recording(tmp,cfg,records,.05)
            record=json.loads(path.read_text()); actual,_=replay(record)
            np.testing.assert_allclose(actual,expected,atol=1e-12)
            self.assertFalse(any(record['samples'][-1]['gripped']))
            self.assertTrue(record['config']['cloth'])
            bad=copy.deepcopy(record); bad['samples'][2]['left'][0]+=1
            with self.assertRaises(ValueError): check_recording(bad)

    def test_corner_colors_and_exports(self):
        cfg=load_config(CFG); model,data,_=build(cfg); verts=data.flexvert_xpos
        corners=corner_indices(verts)
        self.assertEqual(len(set(corners)),4)
        self.assertLess(verts[corners[0],0],verts[corners[2],0])
        mids,_=ids(model); initial=data.mocap_pos[mids].copy()
        with tempfile.TemporaryDirectory() as tmp:
            write_plots(cfg,initial,motion_stages(cfg,initial),tmp)
            for name in ('stage_coordinates.csv','trajectory_top.svg','trajectory_side.svg'):
                self.assertTrue((Path(tmp)/name).is_file())

if __name__=='__main__': unittest.main()
