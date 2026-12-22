"""Offline ROS-message tests only; no MoveIt server or physical robot."""
import copy
import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'motion'))
from g1_measured_spread import make_config,rotate_xyzw,STAGE_MAP
from g1_spread_cloth import ARMS,WAIST,PELVIS,table_mesh,plan_stages,plan_return,validate_trajectory,urdf_limits,independent_robot_joints,scene_joint_values,check_grasp_path,point_segment_distance,sampled_states,plan_checked_segment,execute_reviewed_segments,verify_controller_coverage,validate_simulation_environment,validate_mock_components,check_plan_result,FIXED_GROUP
from joint_pose import POSE_GROUPS,validate_pose
from moveit_msgs.msg import RobotState,RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


def setup_config():
    spec=yaml.safe_load((ROOT/'config/spread_measured.yaml').read_text())
    plan=yaml.safe_load((ROOT/spec['source']['waypoint_file']).read_text())
    return spec,plan,*make_config(spec,plan)


def state():
    s=RobotState();s.joint_state.name=list(independent_robot_joints('~/g1_hardware_data/hardware_snapshot/g1.urdf'));s.joint_state.position=[0.]*len(s.joint_state.name);return s


def result(start,end=None):
    t=RobotTrajectory();traj=t.joint_trajectory;traj.joint_names=list(ARMS+WAIST+(PELVIS,))
    initial=dict(zip(start.joint_state.name,start.joint_state.position));p=JointTrajectoryPoint();p.positions=[initial[n] for n in traj.joint_names]
    q=JointTrajectoryPoint();q.positions=list(end if end is not None else p.positions);q.time_from_start.sec=1
    traj.points=[p,q]
    return SimpleNamespace(trajectory_start=copy.deepcopy(start),planned_trajectory=t)

class MeasuredTests(unittest.TestCase):
    def test_transform_table_and_offsets(self):
        spec,plan,cfg,targets,c=setup_config()
        self.assertEqual(list(targets),list(STAGE_MAP))
        for name,expected in [('lift',(-.2936,.28)),('approach',(.2888,.28)),('lower',(.2888,.05)),('forward',(.7375,.05)),('spread',(.8125,.05))]:
            self.assertAlmostEqual(c[name]['left']['grasp_pelvis_m'][0],expected[0]);self.assertAlmostEqual(c[name]['left']['grasp_pelvis_m'][2],expected[1])
            self.assertAlmostEqual(c[name]['left']['grasp_pelvis_m'][1],.28);self.assertAlmostEqual(c[name]['right']['grasp_pelvis_m'][1],-.28)
        self.assertEqual(rotate_xyzw([0,0,0,1],[.1,.2,.3]),[.1,.2,.3])
        q=[0,0,math.sqrt(.5),math.sqrt(.5)];p=rotate_xyzw(q,[.1,0,0]);self.assertAlmostEqual(p[0],0,places=7);self.assertAlmostEqual(p[1],.1)
        spec['hands']['left']['wrist_orientation_xyzw']=q;spec['hands']['left']['wrist_to_grasp_m']=[.1,0,0]
        _,_,m=make_config(spec,plan);self.assertAlmostEqual(m['forward']['left']['wrist_pelvis_m'][1],.18)
        spec['motion']['stage_offset_m']['forward']=[.02,0,0];spec['motion']['stage_side_offset_m']['forward']['left']=[0,.01,0];_,_,m=make_config(spec,plan);self.assertAlmostEqual(m['forward']['left']['grasp_pelvis_m'][0],.7575);self.assertAlmostEqual(m['forward']['left']['grasp_pelvis_m'][1],.29);self.assertAlmostEqual(m['forward']['right']['grasp_pelvis_m'][1],-.28)

    def test_grasp_spacing(self):
        spec,plan,*_=setup_config()
        spec['measured']['grasp_spacing_m']=.40
        _,_,coordinates=make_config(spec,plan)
        self.assertAlmostEqual(coordinates['forward']['left']['grasp_pelvis_m'][1], .20)
        self.assertAlmostEqual(coordinates['forward']['right']['grasp_pelvis_m'][1], -.20)
        spec['measured']['grasp_spacing_m']=.57
        with self.assertRaisesRegex(ValueError, 'exceeds cloth width'):
            make_config(spec,plan)

    def test_fk_checks_interpolated_path_not_just_endpoints(self):
        st=state(); plan=result(st); traj=plan.planned_trajectory.joint_trajectory
        traj.points[-1].positions[0]=1.0
        endpoints={'left':([0,0,0],[1,0,0]), 'right':([0,0,0],[1,0,0])}
        def fk(robot):
            x=robot.joint_state.position[robot.joint_state.name.index(traj.joint_names[0])]
            return {side:[x, 0.2*math.sin(math.pi*x), 0] for side in endpoints}
        self.assertAlmostEqual(point_segment_distance([.5,.2,0],[0,0,0],[1,0,0]), .2)
        self.assertGreaterEqual(len(list(sampled_states(plan,.25))),5)
        self.assertAlmostEqual(check_grasp_path(plan,endpoints,fk,.25,.03),.2)

    def test_deviation_subdivides_and_replans(self):
        spec,plan,cfg,targets,_=setup_config()
        start=state(); calls=[]
        def planner(name,goal):
            calls.append(name)
            return result(goal.request.start_state)
        def deviation(result,ends,fk,step,tolerance):
            return .1 if len(calls)==1 else 0.
        with patch('g1_spread_cloth.check_grasp_path',side_effect=deviation):
            pieces=plan_checked_segment(cfg,'approach',start,dict.fromkeys(WAIST+(PELVIS,),0.),
                                        cfg['initial_target'],targets['approach'],planner,lambda state: {})
        self.assertEqual(calls,['approach','approach/1','approach/2'])
        self.assertEqual(len(pieces),2)

    def test_execution_review_order_and_cancellation(self):
        events=[]; plans=[object(),object()]
        def display(label, items): events.append(('display',label,items[0]))
        def confirm(prompt): events.append(('confirm',prompt)); return '1/2' in prompt
        def revalidate(plan): events.append(('validate',plan))
        def execute(plan): events.append(('execute',plan))
        with self.assertRaisesRegex(RuntimeError,'cancelled'):
            execute_reviewed_segments('lift',plans,display,confirm,revalidate,execute)
        self.assertEqual([e[0] for e in events], ['display','confirm','validate','execute','display','confirm'])
        self.assertIs(events[3][1], plans[0])

    def test_simulation_requires_local_domain_and_active_mock(self):
        validate_simulation_environment({'ROS_DOMAIN_ID':'165','ROS_LOCALHOST_ONLY':'1'})
        for env in ({'ROS_DOMAIN_ID':'164','ROS_LOCALHOST_ONLY':'1'},
                    {'ROS_DOMAIN_ID':'165','ROS_LOCALHOST_ONLY':'0'},
                    {'ROS_DOMAIN_ID':'165','ROS_LOCALHOST_ONLY':'1','ROS_STATIC_PEERS':'remote'}):
            with self.subTest(env=env), self.assertRaises(ValueError): validate_simulation_environment(env)
        mock=SimpleNamespace(plugin_name='mock_components/GenericSystem',state=SimpleNamespace(label='active'))
        validate_mock_components([mock])
        for items in ([], [SimpleNamespace(plugin_name='g1_hardware/G1HardwareInterface',state=mock.state)]):
            with self.assertRaises(RuntimeError): validate_mock_components(items)

    def test_controller_coverage_includes_virtual_joint(self):
        traj=result(state()).planned_trajectory.joint_trajectory
        verify_controller_coverage(traj,['gear'],{'gear':list(traj.joint_names)})
        with self.assertRaisesRegex(ValueError,'pelvis_height_joint'):
            verify_controller_coverage(traj,['gear'],{'gear':list(ARMS+WAIST)})
        with self.assertRaisesRegex(ValueError,'Missing MoveIt controller'):
            verify_controller_coverage(traj,['gear'],{})

    def test_execution_uses_unmodified_planned_trajectory(self):
        from g1_reach_cloth_corner import CornerReach
        plan=result(state()); trajectory=plan.planned_trajectory.joint_trajectory
        trajectory.points[0].velocities=[.1]*len(trajectory.joint_names)
        trajectory.points[1].velocities=[.2]*len(trajectory.joint_names)
        captured=[]
        io=SimpleNamespace(args=SimpleNamespace(controllers=['gear'],execution_timeout=60.),
                           execution_client=object(),action=lambda client,goal,timeout:captured.append(goal))
        CornerReach.execute_plan(io,plan)
        sent=captured[0].trajectory.joint_trajectory
        self.assertEqual(list(sent.joint_names),list(trajectory.joint_names))
        self.assertEqual([list(p.velocities) for p in sent.points],[list(p.velocities) for p in trajectory.points])
        self.assertEqual([p.time_from_start.sec for p in sent.points],[p.time_from_start.sec for p in trajectory.points])
        self.assertEqual([list(p.positions) for p in sent.points],[list(p.positions) for p in trajectory.points])

    def test_path_check_config_rejects_invalid_values(self):
        spec,plan,*_=setup_config()
        for key,value in [('max_deviation_m',0),('max_joint_step_rad',float('nan')),('max_subdivisions',6)]:
            bad=copy.deepcopy(spec);bad['path_check'][key]=value
            with self.subTest(key=key), self.assertRaises(ValueError): make_config(bad,plan)

    def test_source_integrity_invalid_quaternion(self):
        spec,plan,*_=setup_config();plan['reference_config_sha256']='bad'
        with self.assertRaisesRegex(ValueError,'hash'):make_config(spec,plan)
        spec,plan,*_=setup_config();spec['hands']['left']['wrist_orientation_xyzw']=[0,0,0,0]
        with self.assertRaises(ValueError):make_config(spec,plan)

    def test_measured_table_mesh(self):
        _,_,cfg,_,_=setup_config();obj=table_mesh(cfg);self.assertEqual(obj.header.frame_id,'pelvis');self.assertEqual(len(obj.meshes[0].triangles),12)
        v=obj.meshes[0].vertices;self.assertAlmostEqual(v[0].x,.30);self.assertAlmostEqual(v[2].x,.80)
        self.assertAlmostEqual(v[1].y-v[0].y,.60);self.assertAlmostEqual(v[3].y-v[2].y,.70);self.assertAlmostEqual(v[4].z,-.10)

    def test_plan_only_constrains_pelvis_and_waist(self):
        _,_,cfg,targets,_=setup_config();calls=[];publish=[]
        def planner(name,goal):
            calls.append(name);self.assertTrue(goal.planning_options.plan_only)
            path={j.joint_name:j for j in goal.request.path_constraints.joint_constraints};self.assertEqual(set(path),set(WAIST+(PELVIS,)))
            self.assertAlmostEqual(path[PELVIS].position,0);self.assertLessEqual(path[PELVIS].tolerance_above,.00001)
            self.assertEqual(len(goal.planning_options.planning_scene_diff.world.collision_objects),1)
            return result(goal.request.start_state)
        plan_stages(cfg,targets,state(),dict.fromkeys(WAIST+(PELVIS,),0.),planner,lambda n,p:publish.append(n))
        self.assertEqual(calls,list(STAGE_MAP));self.assertEqual(publish,calls)

    def test_single_stage_uses_current_start_only(self):
        _,_,cfg,targets,_=setup_config();start=state();calls=[]
        def planner(name,goal):
            calls.append(name);self.assertEqual(goal.request.start_state.joint_state.name,start.joint_state.name)
            return result(goal.request.start_state)
        plan_stages(cfg,{'forward':targets['forward']},start,dict.fromkeys(WAIST+(PELVIS,),0.),planner,lambda n,p:None)
        self.assertEqual(calls,['forward'])

    def test_local_fixed_group_excludes_pelvis_from_plan(self):
        _,_,cfg,_,_=setup_config(); cfg['planning']['group']=FIXED_GROUP
        start=state(); plan=result(start); traj=plan.planned_trajectory.joint_trajectory
        index=traj.joint_names.index(PELVIS); traj.joint_names.pop(index)
        for point in traj.points: point.positions.pop(index)
        check_plan_result(cfg,start,dict.fromkeys(WAIST+(PELVIS,),0.),plan)
        traj.joint_names.append(PELVIS)
        for point in traj.points: point.positions.append(0.)
        with self.assertRaisesRegex(ValueError,'must exclude pelvis'):
            check_plan_result(cfg,start,dict.fromkeys(WAIST+(PELVIS,),0.),plan)

    def test_forbidden_pelvis_and_joint_limit(self):
        _,_,cfg,_,_=setup_config();p=cfg['planning'];limits=urdf_limits(p['joint_limits_urdf'],ARMS+WAIST+(PELVIS,));initial=dict.fromkeys(WAIST,0.)
        for change in ('pelvis','pelvis_velocity','waist','range','missing'):
            t=result(state()).planned_trajectory.joint_trajectory
            if change=='pelvis':t.points[-1].positions[t.joint_names.index(PELVIS)]=.0001
            if change=='pelvis_velocity':
                t.points[-1].velocities=[0.]*len(t.joint_names);t.points[-1].velocities[t.joint_names.index(PELVIS)]=.01
            if change=='waist':t.points[-1].positions[t.joint_names.index('waist_pitch_joint')]=.3
            if change=='range':t.points[-1].positions[t.joint_names.index(ARMS[0])]=100.
            if change=='missing':
                i=t.joint_names.index(PELVIS);t.joint_names.pop(i)
                for pt in t.points:pt.positions.pop(i)
            with self.subTest(change=change),self.assertRaises(ValueError):validate_trajectory(t,initial,.001,p['waist_limits'],0.,1e-6,limits)

    def test_scene_requires_all_fresh_joint_sources(self):
        from cloth_reach_checks import check_start_state
        _,_,cfg,_,_=setup_config();st=state();values,required=scene_joint_values(cfg,st)
        self.assertEqual(len(required),42);observed={n:(values[n],1_000_000_000) for n in required}
        check_start_state({n:values[n] for n in required},observed,1_000_000_000)
        observed.pop('right_ankle_pitch_joint')
        with self.assertRaisesRegex(ValueError,'Missing current joint'):check_start_state({n:values[n] for n in required},observed,1_000_000_000)
        i=st.joint_state.name.index('R_index_proximal_joint');st.joint_state.name.pop(i);st.joint_state.position.pop(i)
        with self.assertRaisesRegex(ValueError,'missing required joints'):scene_joint_values(cfg,st)

    def test_pelvis_drift_and_missing_scene_stop_chained_plan(self):
        _,_,cfg,targets,_=setup_config();attempted=[];published=[]
        def planner(name,goal):
            attempted.append(name);res=result(goal.request.start_state)
            if name=='approach':
                i=res.planned_trajectory.joint_trajectory.joint_names.index(PELVIS)
                res.planned_trajectory.joint_trajectory.points[-1].positions[i]=-.001
            return res
        with self.assertRaisesRegex(ValueError,'Stage approach failed: pelvis_height_joint moved'):
            plan_stages(cfg,targets,state(),dict.fromkeys(WAIST+(PELVIS,),0.),planner,lambda n,p:published.append(n))
        self.assertEqual(attempted,['lift','approach']);self.assertEqual(published,['lift'])
        def missing(name,goal):
            res=result(goal.request.start_state);joint=res.trajectory_start.joint_state
            i=joint.name.index('left_knee_joint');joint.name.pop(i);joint.position.pop(i);return res
        with self.assertRaisesRegex(ValueError,'Planned start differs'):
            plan_stages(cfg,{'lift':targets['lift']},state(),dict.fromkeys(WAIST+(PELVIS,),0.),missing,lambda n,p:None)

    def test_save_format_and_return_plan(self):
        _,_,cfg,targets,_=setup_config();names=POSE_GROUPS['both_arms_with_waist'];positions=dict.fromkeys(names,0.);positions[ARMS[0]]=.1
        pose={'version':1,'group':'both_arms_with_waist','stamp':{'sec':1,'nanosec':1},'positions':positions};validate_pose(pose)
        def planner(name,goal):
            self.assertEqual(name,'return');self.assertTrue(goal.planning_options.plan_only)
            self.assertEqual(set(j.joint_name for j in goal.request.goal_constraints[0].joint_constraints),set(ARMS+WAIST))
            values=[positions.get(n,0.) for n in ARMS+WAIST+(PELVIS,)]
            return result(goal.request.start_state,values)
        received=[];plan_return(cfg,targets['lift'],state(),dict.fromkeys(WAIST+(PELVIS,),0.),positions,planner,lambda n,p:received.append(n))
        self.assertEqual(received,['return'])


class WalkTests(unittest.TestCase):
    def test_fixed_waist_and_offset_ik(self):
        from g1_measured_spread import walk_solver
        opt = yaml.safe_load((ROOT/'config/spread_walk.yaml').read_text())
        _, _, cfg, _, _ = setup_config()
        solve = walk_solver(cfg, opt)
        seed = dict.fromkeys(ARMS+WAIST, 0.)
        near = opt['initial_near_m']
        for row in opt['sequence']:
            if 'advance_m' in row:
                near -= row['advance_m']
                continue
            seed, goals = solve(seed, row['target'])
            self.assertEqual(set(seed), set(ARMS+WAIST))
            self.assertEqual([seed[k] for k in WAIST], [0.,0.,row['target'][2]])
            self.assertAlmostEqual(math.dist(*goals.values()), opt['spacing_m'])
        self.assertAlmostEqual(goals['left'][0]-near, .50)
        with self.assertRaises(ValueError):
            solve(seed, [.95,.86,.195])

    def test_cloth_limit_and_whole_state_check(self):
        from g1_measured_spread import verify_walk_path
        _, _, cfg, _, _ = setup_config()
        plan = result(state())
        points = dict(left=[.4,.281,.1],right=[.4,-.281,.1])
        node = SimpleNamespace(fk=lambda sample:points)
        seen = []
        with self.assertRaisesRegex(ValueError, 'Cloth geometry'):
            verify_walk_path(cfg,node,plan,points,points,seen.append)
        self.assertEqual(len(seen), 1)

    def test_table_with_legs(self):
        sys.path.insert(0,str(ROOT/'tools'))
        from setup_local_scene import walk_objects
        _, _, cfg, _, _ = setup_config()
        opt = yaml.safe_load((ROOT/'config/spread_walk.yaml').read_text())
        cfg['measured_table']['near_edge_distance_m'] = .11
        table, legs = walk_objects(cfg,opt)
        self.assertEqual(len(legs.primitives),4)
        self.assertAlmostEqual(legs.primitive_poses[0].position.x,.165)
        self.assertAlmostEqual(max(v.x for v in table.meshes[0].vertices),.61)


if __name__=='__main__':unittest.main()


class SequenceHelperTests(unittest.TestCase):
    """Pure helpers of motion/g1_spread_sequence.py (no ROS server)."""
    def setUp(self):
        self.opt = yaml.safe_load((ROOT/'config/spread_walk.yaml').read_text())

    def test_hands_reach_every_spread_target_with_the_table_a_little_off(self):
        # What the align step may leave: 3 cm to one side and 3 deg, where DRAW aims to stop.
        import math
        from g1_measured_spread import load_walk, planned_near, set_table_pose, stationary_target, walk_solver
        from g1_spread_cloth import ARMS
        if not Path('~/g1_hardware_data/hardware_snapshot/g1.urdf').expanduser().is_file():
            self.skipTest('robot URDF not on this PC')
        cfg, opt, _ = load_walk('config/spread_measured.yaml', None, .96, 0., 0., None, None)
        nominal, solve = planned_near(opt, 'DRAW'), walk_solver(cfg, opt)
        for y, yaw in ((-.03, 3.), (.03, -3.)):
            set_table_pose(cfg, nominal, y, math.radians(yaw))
            seed = {k: 0. for k in ARMS}
            for name in ('SPREAD_1', 'SPREAD_2', 'SPREAD_3', 'SPREAD'):
                seed, _ = solve(seed, stationary_target(opt, name, nominal))      # raises when out of reach

    def test_planned_near_is_absolute(self):
        from g1_measured_spread import planned_near
        self.assertAlmostEqual(planned_near(self.opt, 'APPROACH'), .39)
        self.assertAlmostEqual(planned_near(self.opt, 'DRAW'), .10)
        with self.assertRaises(ValueError):
            planned_near(self.opt, 'LOWER')

    def test_stop_window_rejects_and_accepts(self):
        from g1_measured_spread import parse_table_input, stop_window
        draw = next(s for s in self.opt['sequence'] if s['name'] == 'DRAW')
        window = stop_window(draw)
        self.assertEqual(parse_table_input('0.105', .11, 0., 0., False, window), (.105, 0., 0.))
        self.assertEqual(parse_table_input('0.11 0.02 0.05', .11, 0., 0., False, window), (.11, .02, .05))
        self.assertEqual(parse_table_input('', .11, 0., 0., True, window), (.11, 0., 0.))
        for text, allow in (('', False), ('0.13', True), ('0.05', True), ('abc', True),
                            ('0.11 0 0.5', True), ('1 2 3 4', True)):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_table_input(text, .11, 0., 0., allow, window)
        with self.assertRaises(ValueError):
            stop_window({'stop_window_m': [.01, .02]})

    def test_execution_check_required_and_bounded(self):
        from g1_measured_spread import execution_check
        self.assertLessEqual(execution_check(self.opt)['position_tolerance_m'], .05)
        bad = copy.deepcopy(self.opt); bad['execution_check']['position_tolerance_m'] = .2
        with self.assertRaises(ValueError):
            execution_check(bad)
        bad = copy.deepcopy(self.opt); del bad['execution_check']
        with self.assertRaises(ValueError):
            execution_check(bad)
