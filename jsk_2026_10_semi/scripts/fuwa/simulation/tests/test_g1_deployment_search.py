from pathlib import Path
import copy,sys,unittest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from simulate_g1_cloth import parse_inputs
from g1_deployment_search import evaluate_candidate

class DeploymentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg,cls.cloth=parse_inputs('simulation/config/g1_measured.yaml')
        if not Path(cls.cfg['model']['description_dir']).expanduser().exists():raise unittest.SkipTest('G1 model unavailable')
        cls.settings=yaml.safe_load(Path('simulation/config/g1_hand_grasp.yaml').read_text())
        cls.plan=yaml.safe_load(Path('simulation/config/g1_deployment_search.yaml').read_text())

    def test_baseline_stretch_warning_stops_before_release(self):
        candidate=copy.deepcopy(self.plan['candidates'][0]);r,s=evaluate_candidate(self.cfg,self.cloth,self.settings,candidate,self.plan['criteria'])
        self.assertFalse(r['success']);self.assertEqual(r['failure']['stage'],'initial_hold')
        self.assertIn('Stretch limit exceeded',r['failure']['reason']);self.assertNotIn('release_time_s',r)
        self.assertTrue(all(s.data.eq_active[s.eqids]));self.assertGreaterEqual(r['metrics']['max_stretch_ratio'],1.10)

    def test_unreachable_goal_stops_without_release(self):
        cfg,cloth=parse_inputs('simulation/config/g1_measured_stiffness_100k.yaml')
        candidate=copy.deepcopy(self.plan['candidates'][0]);candidate['advance_m']=3.0
        r,s=evaluate_candidate(cfg,cloth,self.settings,candidate,self.plan['criteria'])
        self.assertFalse(r['success']);self.assertIsNotNone(r['failure']);self.assertNotIn('release_time_s',r)
        self.assertTrue(all(s.data.eq_active[s.eqids]));self.assertNotIn('release_settle',[stage['name'] for stage in r['stages']])

if __name__=='__main__':unittest.main()
