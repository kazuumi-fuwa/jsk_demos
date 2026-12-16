import sys,copy,math,json,base64,time,yaml
from types import SimpleNamespace
sys.path.insert(0,'motion')
from g1_measured_spread import make_config,rotate_xyzw
from g1_spread_cloth import build_goal,check_plan_result,plan_checked_segment,check_grasp_path,midpoint_target,FIXED_GROUP,WAIST,PELVIS,ARMS,validate_simulation_environment,validate_mock_components,table_mesh
from g1_plan_approach import chained_start
import os
validate_simulation_environment(os.environ)
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.serialization import serialize_message
from moveit_msgs.srv import GetPlanningScene,GetPositionIK,GetPositionFK,GetStateValidity,ApplyPlanningScene
from moveit_msgs.msg import PlanningSceneComponents,JointConstraint,Constraints,DisplayTrajectory
from moveit_msgs.action import MoveGroup
from controller_manager_msgs.srv import ListHardwareComponents
# The walking sequence uses the same checked MoveGroup and execution clients
# as the measured planner. No locomotion messages are published.
def walking_candidate():
    import argparse
    from pathlib import Path
    import xml.etree.ElementTree as ET
    from setup_local_scene import walk_objects
    from g1_spread_cloth import run_ros, plan_return, stretch_trajectory
    from cloth_reach_checks import check_trajectory

    parser = argparse.ArgumentParser()
    parser.add_argument('--walk', required=True)
    parser.add_argument('--output', type=Path, required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--execute-mock', action='store_true')
    mode.add_argument('--full-group', action='store_true', help='Plan only with the snapshot pelvis joint')
    parser.add_argument('--mock-cloth-removed', action='store_true',
                        help='Simulate removal after FINISH and plan the return')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Choose an unused output directory')
    opt = yaml.safe_load(Path(args.walk).read_text())
    spec = yaml.safe_load(Path(opt['base']).read_text())
    cfg, _, _ = make_config(spec, yaml.safe_load(Path(spec['source']['waypoint_file']).read_text()))
    cfg = copy.deepcopy(cfg)
    if not args.full_group:
        cfg['planning']['group'] = FIXED_GROUP
    cfg['grasp_offsets'] = opt['offsets']
    t = cfg['measured_table']
    t['near_edge_distance_m'] = opt['initial_near_m']
    from g1_measured_spread import walk_solver, verify_walk_path
    solve = walk_solver(cfg, opt)
    root = ET.parse(Path(cfg['planning']['joint_limits_urdf']).expanduser())

    def sequence(node):
        def service(typ, topic):
            client = node.create_client(typ, topic)
            if not client.wait_for_service(timeout_sec=5.):
                raise RuntimeError(topic)
            return lambda req: node.wait(client.call_async(req), 5., topic)

        hardware = service(ListHardwareComponents, '/controller_manager/list_hardware_components')
        validate_mock_components(hardware(ListHardwareComponents.Request()).component)
        apply_scene = service(ApplyPlanningScene, '/apply_planning_scene')
        validity = service(GetStateValidity, '/check_state_validity')

        def update(near):
            if not math.isfinite(near) or near <= 0:
                raise ValueError('Invalid base movement')
            t['near_edge_distance_m'] = round(near, 9)
            req = ApplyPlanningScene.Request()
            req.scene.is_diff = req.scene.robot_state.is_diff = True
            req.scene.world.collision_objects = walk_objects(cfg, opt)
            if not apply_scene(req).success:
                raise RuntimeError('Scene update failed')

        def valid(state):
            req = GetStateValidity.Request()
            req.robot_state = state  # empty group checks the whole robot
            result = validity(req)
            if not result.valid:
                raise ValueError((t['near_edge_distance_m'], [(c.contact_body_1, c.contact_body_2) for c in result.contacts[:6]]))

        def values(state):
            return dict(zip(state.joint_state.name, state.joint_state.position))

        update(opt['initial_near_m'])
        cfg['required_objects'].extend([t['id'], 'spread_assumed_legs'])
        state, waist = node.initial()
        initial = values(state)
        valid(state)
        msg = DisplayTrajectory(model_id=root.getroot().get('name'), trajectory_start=state)
        report = []
        def record(name, **data):
            pos, rot = node.fk(state, True)
            row = dict(name=name, near_m=t['near_edge_distance_m'], grasp_pelvis_m=pos,
                       wrist_xyzw=rot, waist_rad=[values(state)[k] for k in WAIST], **data)
            report.append(row)
            print(name, row['near_m'], pos['left'], data, flush=True)

        record('START')
        if max(abs(initial[k]) for k in ARMS+WAIST+(PELVIS,)) > .002:
            raise ValueError('Start with a fresh mock controller at its neutral pose')
        history = [(initial, node.fk(state))]
        steps = list(opt['sequence']) + [dict(name='FINISH')]
        for step in steps:
            name = step['name']
            if name == 'FINISH':
                if args.execute_mock:
                    from time import monotonic
                    until = monotonic() + opt['finish_s']
                    while monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=.05)
                    held, _ = node.initial()
                    if max(abs(values(held)[k]-values(state)[k]) for k in ARMS+WAIST) > .001:
                        raise ValueError('FINISH hold failed')
                record(name, duration_s=opt['finish_s'])
                if args.mock_cloth_removed:
                    for i, saved in enumerate(reversed(history[:-1])):
                        steps.append(dict(name=f'RETURN_{i+1}', saved=saved))
                continue
            if 'advance_m' in step:
                near = t['near_edge_distance_m']
                length = step['advance_m']
                count = math.ceil(length / opt['walk_sample_m'])
                if count <= 0:
                    raise ValueError('Expected forward motion')
                for i in range(1, count+1):
                    update(near - length*i/count)
                    valid(state)
                current, _ = node.initial()  # read back the registered mesh
                if args.execute_mock and max(abs(values(current)[k]-values(state)[k]) for k in ARMS+WAIST+(PELVIS,)) > .001:
                    raise ValueError('Post-walk posture changed')
                record(name, advance_m=length, samples=count, duration_s=length/opt['display_walk_speed_m_s'])
                continue
            start_xyz = node.fk(state)
            if 'saved' in step:
                saved, goals = step['saved']
                joints = {k:saved[k] for k in ARMS+WAIST}
            else:
                joints, goals = solve(values(state), step['target'])
            node.scene_before = node.scene_snapshot()
            result = plan_return(cfg, cfg['initial_target'], state, waist, joints,
                                 node.plan_one, node.publish, stage=name)
            stretch_trajectory(result, opt['time_stretch'])
            check_plan_result(cfg, state, waist, result)
            end = chained_start(result)
            deviation, spacing = verify_walk_path(cfg, node, result, start_xyz, goals, valid)
            data = dict(index=len(msg.trajectory), samples=len(spacing), max_deviation_m=deviation,
                        spacing_m=[min(spacing),max(spacing)], duration_s=check_trajectory(result.planned_trajectory.joint_trajectory))
            if node.scene_before != node.scene_snapshot():
                raise RuntimeError('Planning scene changed')
            if args.execute_mock:
                node.revalidate(result)
                node.execute_plan(result)
                current, _ = node.initial()
                delta = max(abs(values(current)[k]-values(end)[k]) for k in ARMS+WAIST+(PELVIS,))
                if delta > .001:
                    raise ValueError(f'Mock tracking error {delta}')
                data['mock_end_error_rad'] = delta
            state = end
            msg.trajectory.append(result.planned_trajectory)
            record(name, **data)
            history.append((values(end), node.fk(end)))
        args.output.mkdir(parents=True, exist_ok=False)
        (args.output/'run.json').write_text(json.dumps(dict(group=cfg['planning']['group'],
            execute_mock=args.execute_mock, mock_cloth_removed=args.mock_cloth_removed), indent=2))
        (args.output/'trajectory.cdr').write_bytes(serialize_message(msg))
        (args.output/'sequence.json').write_text(json.dumps(report, indent=2))
        (args.output/'config.yaml').write_text(yaml.safe_dump(opt, sort_keys=False))
        (args.output/'measured.yaml').write_text(yaml.safe_dump(spec, sort_keys=False))

    run_ros(cfg, {}, execute='simulation' if args.execute_mock else None,
            controllers=['upper_body_controller'], local_sequence=sequence)


if '--walk' in sys.argv:
    walking_candidate()
    sys.exit(0)

rclpy.init();n=rclpy.create_node('fuwa_candidate_planner')
def cli(typ,name):
 c=n.create_client(typ,name)
 if not c.wait_for_service(timeout_sec=5):raise RuntimeError(name+' unavailable')
 return c
def call(c,req,timeout=8):
 f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout)
 if not f.done() or f.result() is None:raise RuntimeError('service timeout')
 return f.result()
scene=cli(GetPlanningScene,'/get_planning_scene');ik=cli(GetPositionIK,'/compute_ik');valid=cli(GetStateValidity,'/check_state_validity');fkcli=cli(GetPositionFK,'/compute_fk');apply=cli(ApplyPlanningScene,'/apply_planning_scene');hw=cli(ListHardwareComponents,'/controller_manager/list_hardware_components');validate_mock_components(call(hw,ListHardwareComponents.Request()).component)
planner=ActionClient(n,MoveGroup,'/move_action');assert planner.wait_for_server(timeout_sec=5)
display=n.create_publisher(DisplayTrajectory,'/display_planned_path',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
s=yaml.safe_load(open(sys.argv[1]));spec=copy.deepcopy(s);plan=yaml.safe_load(open(s['source']['waypoint_file']));cfg,targets,_=make_config(s,plan);cfg['planning']['group']=FIXED_GROUP
if any(abs(x)>1e-12 for side in ('left','right') for x in cfg['grasp_offsets'][side]):raise ValueError('Position-priority sampling requires zero wrist-to-grasp offsets; calibrate and implement offset-aware IK before use')
r=ApplyPlanningScene.Request();r.scene.is_diff=True;r.scene.world.collision_objects=[table_mesh(cfg)];assert call(apply,r).success
r=GetPlanningScene.Request();r.components.components=PlanningSceneComponents.ROBOT_STATE;start=call(scene,r).scene.robot_state
waist=dict(zip(start.joint_state.name,start.joint_state.position));waist={k:waist[k] for k in WAIST+(PELVIS,)}
def fk(state):
 r=GetPositionFK.Request();r.header.frame_id='pelvis';r.robot_state=state;r.fk_link_names=[cfg['planning'][x+'_tip_link'] for x in ['left','right']];z=call(fkcli,r)
 if z.error_code.val!=1:raise RuntimeError('FK error')
 out={}
 for side,st in zip(['left','right'],z.pose_stamped):
  p=st.pose.position;q=st.pose.orientation;v=rotate_xyzw([q.x,q.y,q.z,q.w],cfg['grasp_offsets'][side]);out[side]=[p.x+v[0],p.y+v[1],p.z+v[2]]
 return out
def solve(goal):
 last='no solution'
 for attempt in range(25):
  state=copy.deepcopy(goal.request.start_state);idx={x:i for i,x in enumerate(state.joint_state.name)}
  for side,poscon,ori in zip(['left','right'],goal.request.goal_constraints[0].position_constraints,goal.request.goal_constraints[0].orientation_constraints):
   req=GetPositionIK.Request();v=req.ik_request;v.group_name=side+'_arm';v.robot_state=state;v.ik_link_name=cfg['planning'][side+'_tip_link'];v.avoid_collisions=False;v.timeout.nanosec=400000000
   v.pose_stamped.header.frame_id='pelvis';v.pose_stamped.pose=copy.deepcopy(poscon.constraint_region.primitive_poses[0]);v.pose_stamped.pose.orientation=ori.orientation
   if attempt:
    delta=[-.8,-.4,.4,.8,1.2,-1.2][(attempt-1)%6]
    q=ori.orientation;candidate=(Rotation.from_quat([q.x,q.y,q.z,q.w])*Rotation.from_euler('y',delta)).as_quat()
    v.pose_stamped.pose.orientation.x,v.pose_stamped.pose.orientation.y,v.pose_stamped.pose.orientation.z,v.pose_stamped.pose.orientation.w=candidate.tolist()
   out=call(ik,req)
   if out.error_code.val!=1:last=side+' IK no solution '+str(out.error_code.val);break
   for name,value in zip(out.solution.joint_state.name,out.solution.joint_state.position):
    if name.startswith(side+'_') and name in ARMS:state.joint_state.position[idx[name]]=value
  else:
   r=GetStateValidity.Request();r.robot_state=state;r.group_name=FIXED_GROUP;out=call(valid,r)
   if out.valid:return state
   last='Shared-waist IK collision: '+str([(x.contact_body_1,x.contact_body_2) for x in out.contacts[:3]])
 raise RuntimeError(last+' after 25 tries')
def plan_one(name,goal):
 print('Planning',name,flush=True);state=solve(goal);index=dict(zip(state.joint_state.name,state.joint_state.position));constraints=Constraints()
 for joint in ARMS+WAIST:
  c=JointConstraint();c.joint_name=joint;c.position=index[joint];c.tolerance_above=c.tolerance_below=.001;c.weight=1.;constraints.joint_constraints.append(c)
 goal.request.goal_constraints=[constraints]
 f=planner.send_goal_async(goal);rclpy.spin_until_future_complete(n,f,timeout_sec=5)
 if not f.done() or not f.result().accepted:raise RuntimeError('plan goal rejected')
 f=f.result().get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=40)
 if not f.done() or f.result().result.error_code.val!=1:raise RuntimeError('MoveIt planning failed')
 return f.result().result
results=[];names=[]
def save():
 if not results:return
 msg=DisplayTrajectory();msg.model_id='g1';msg.trajectory_start=results[0].trajectory_start;msg.trajectory=[p.planned_trajectory for p in results];display.publish(msg)
 with open('/tmp/fuwa_validated_prefix.cdr','wb') as f:f.write(serialize_message(msg))
 print('SAVED',names,flush=True)
 for _ in range(15):rclpy.spin_once(n,timeout_sec=.05)
def partial_segment(name,start,reference,target,depth=0):
 out=plan_one(name,build_goal(cfg,target,start,waist));check_plan_result(cfg,start,waist,out)
 def grasp(t,side):
  xyz,q=t[side];return [a+b for a,b in zip(xyz,rotate_xyzw(q,cfg['grasp_offsets'][side]))]
 ends={side:(grasp(reference,side),grasp(target,side)) for side in ('left','right')}
 dev=check_grasp_path(out,ends,fk,cfg['path_check']['max_joint_step_rad'],cfg['path_check']['max_deviation_m'])
 print(name,'FK deviation',dev,flush=True)
 if dev<=cfg['path_check']['max_deviation_m']:
  results.append(out);names.append(name);save();return [out]
 if depth>=cfg['path_check']['max_subdivisions']:raise ValueError(name+' deviation '+str(dev))
 middle=midpoint_target(reference,target)
 first=partial_segment(name+'/1',start,reference,middle,depth+1)
 second=partial_segment(name+'/2',chained_start(first[-1]),middle,target,depth+1)
 return first+second

try:
 goal=build_goal(cfg,cfg['initial_target'],start,waist);out=plan_one('PREPARE',goal);check_plan_result(cfg,start,waist,out);end=chained_start(out);found=fk(end)
 for side in ('left','right'):
  target,q=cfg['initial_target'][side];off=rotate_xyzw(q,cfg['grasp_offsets'][side]);dist=math.dist(found[side],[a+b for a,b in zip(target,off)])
  if dist>cfg['planning']['position_tolerance']:raise RuntimeError('PREPARE FK mismatch '+side+' '+str(dist))
 results.append(out);names.append('PREPARE');save();start=end;reference=cfg['initial_target']
 for name,target in targets.items():
  try:
   seq=partial_segment(name,start,reference,target)
   start=chained_start(seq[-1]);reference=target
  except Exception as e:
   print('FAILED',name,str(e),flush=True);break
finally:n.destroy_node();rclpy.shutdown()
