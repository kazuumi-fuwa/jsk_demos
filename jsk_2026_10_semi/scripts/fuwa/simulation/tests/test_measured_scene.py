from pathlib import Path
import sys
import unittest
import numpy as np
import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulate_g1_cloth import parse_inputs, build_scene

CONFIG = Path(__file__).resolve().parents[1] / 'config/g1_measured.yaml'

class MeasuredSceneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, cls.cloth = parse_inputs(CONFIG)
        if not Path(cls.cfg['model']['description_dir']).expanduser().exists():
            raise unittest.SkipTest('Transferred G1 model unavailable')
        cls.model, cls.data, cls.info = build_scene(cls.cfg, cls.cloth, True)

    def test_actual_table_collision_mesh_dimensions(self):
        model, data = self.model, self.data
        geom = model.geom('table').id
        self.assertEqual(model.geom_type[geom], mujoco.mjtGeom.mjGEOM_MESH)
        self.assertNotEqual(model.geom_contype[geom], 0)
        mesh = model.geom_dataid[geom]
        start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        vertices = model.mesh_vert[start:start+count] @ data.geom_xmat[geom].reshape(3,3).T + data.geom_xpos[geom]
        self.assertAlmostEqual(np.ptp(vertices[:,0]), .50, places=6)
        self.assertAlmostEqual(np.max(vertices[:,2]), .70, places=6)
        for x, width in ((vertices[:,0].min(), .60), (vertices[:,0].max(), .70)):
            self.assertAlmostEqual(np.ptp(vertices[np.isclose(vertices[:,0], x),1]), width, places=6)

    def test_cloth_pelvis_and_joint(self):
        verts = self.data.flexvert_xpos
        self.assertAlmostEqual(np.ptp(verts[:,0]), .56, places=6)
        self.assertAlmostEqual(np.ptp(verts[:,1]), .56, places=6)
        self.assertAlmostEqual(self.data.xpos[self.model.body('pelvis').id,2], .80)
        joint = self.model.joint('left_elbow_joint').id
        self.assertAlmostEqual(self.data.qpos[self.model.jnt_qposadr[joint]], .7535081505775452)

    def test_no_initial_contacts(self):
        self.assertEqual(self.data.ncon, 0)

    def test_distance_configurable(self):
        from copy import deepcopy
        cfg = deepcopy(self.cfg)
        cfg['robot']['near_edge_distance_m'] = .15
        model, data, info = build_scene(cfg, self.cloth, False)
        self.assertAlmostEqual(info['pelvis_position_m'][0], -.40)

if __name__ == '__main__': unittest.main()
