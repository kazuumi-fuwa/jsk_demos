import copy,sys,time,math,itertools,yaml,json
sys.path.insert(0,'motion')
from g1_measured_spread import make_config
from g1_spread_cloth import table_mesh,validate_simulation_environment,validate_mock_components
import os
validate_simulation_environment(os.environ)
import rclpy
from moveit_msgs.srv import GetPositionIK,GetPlanningScene,GetStateValidity,ApplyPlanningScene
from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.msg import PlanningSceneComponents
from scipy.spatial.transform import Rotation
rclpy.init();n=rclpy.create_node('fuwa_bimanual_search')
def client(typ,name):
 c=n.create_client(typ,name)
 if not c.wait_for_service(timeout_sec=5):raise RuntimeError(name+' unavailable')
 return c
def call(c,r,timeout=5):
 f=c.call_async(r);rclpy.spin_until_future_complete(n,f,timeout_sec=timeout)
 if not f.done() or f.result() is None:raise RuntimeError('service timed out')
 return f.result()
hw=client(ListHardwareComponents,'/controller_manager/list_hardware_components');validate_mock_components(call(hw,ListHardwareComponents.Request()).component)
scene=client(GetPlanningScene,'/get_planning_scene');ik=client(GetPositionIK,'/compute_ik');valid=client(GetStateValidity,'/check_state_validity');apply=client(ApplyPlanningScene,'/apply_planning_scene')
r=GetPlanningScene.Request();r.components.components=PlanningSceneComponents.ROBOT_STATE
start=call(scene,r).scene.robot_state
spec=yaml.safe_load(open('config/spread_measured.yaml'));plan=yaml.safe_load(open(spec['source']['waypoint_file']))
q0=[0.,0.,0.,1.]
qs=[('current',q0)]
for mode,angs in [('sampled_pitch_0.5',(0,.5,0)),('sampled_pitch_1.0',(0,1.,0))]:qs.append((mode,Rotation.from_euler('xyz',angs).as_quat().tolist()))
counts={};candidates=[];attempt=0
# Original initial grasp first. Positive lift X offsets are a shortened approach,
# only explored after the unmodified source path.
for shift in [0.]:
 for distance in [.40,.35,.30,.25,.20]:
  s=copy.deepcopy(spec);s['measured']['near_edge_distance_m']=distance
  s['motion']['stage_offset_m']['lift'][0]=shift
  s['measured']['grasp_spacing_m']=.40
  try:cfg,_,_=make_config(s,plan)
  except ValueError:continue
  request=ApplyPlanningScene.Request();request.scene.is_diff=True;request.scene.world.collision_objects=[table_mesh(cfg)]
  if not call(apply,request).success:raise RuntimeError('scene update failed')
  for spacing in [.40,.45,.50,.55]:
   s['measured']['grasp_spacing_m']=spacing
   for pitch in [0.,.15,.20]:
    for mode,q in qs:
     attempt+=1;counts[mode]=counts.get(mode,0)+1
     if attempt%80==0:print('tested',attempt,'candidates',flush=True)
     for hand in ('left','right'):s['hands'][hand]['wrist_orientation_xyzw']=q
     cfg,targets,coordinates=make_config(s,plan);state=copy.deepcopy(start);index={name:i for i,name in enumerate(state.joint_state.name)}
     state.joint_state.position[index['waist_pitch_joint']]=pitch
     solved=True
     for side in ('left','right'):
      request=GetPositionIK.Request();req=request.ik_request;req.group_name=side+'_arm';req.robot_state=state;req.ik_link_name=side+'_wrist_yaw_link';req.avoid_collisions=False;req.timeout.sec=0;req.timeout.nanosec=120000000
      req.pose_stamped.header.frame_id='pelvis';xyz,orient=cfg['initial_target'][side];p=req.pose_stamped.pose;p.position.x,p.position.y,p.position.z=xyz;p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=orient
      res=call(ik,request,3)
      if res.error_code.val!=1:solved=False;break
      for name,value in zip(res.solution.joint_state.name,res.solution.joint_state.position):
       if name.startswith(side+'_') and name in index:state.joint_state.position[index[name]]=value
     if not solved:continue
     vr=GetStateValidity.Request();vr.robot_state=state;vr.group_name='both_arms_with_waist_fixed_pelvis';result=call(valid,vr)
     if not result.valid:continue
     candidate={'shift':shift,'distance':distance,'spacing':spacing,'pitch':pitch,'mode':mode,'q':q,'start':cfg['initial_target']}
     candidates.append(candidate);print('CANDIDATE',json.dumps(candidate),flush=True)
     with open('/tmp/fuwa_candidate.yaml','w') as f:yaml.safe_dump(s,f,sort_keys=False)
     with open('/tmp/fuwa_candidates.json','w') as f:json.dump(candidates,f,indent=2)
     if len(candidates)>=10000:break
    if len(candidates)>=10000:break
   if len(candidates)>=10000:break
  if len(candidates)>=10000:break
 if len(candidates)>=10000:break
print('DONE',attempt,counts,'valid candidates',len(candidates),flush=True)
n.destroy_node();rclpy.shutdown()
