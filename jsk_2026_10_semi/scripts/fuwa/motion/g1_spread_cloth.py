#!/usr/bin/env python3
"""Plan-only bimanual spread stages; does not execute or command hands."""
import argparse
import copy
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

STAGES = ('lift', 'stretch', 'reach', 'lower', 'pull')
WAIST = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')
from joint_pose import GROUPS
ARMS = GROUPS['both_arms']
ALLOWED = set(ARMS + WAIST)
PELVIS = 'pelvis_height_joint'
FIXED_GROUP = 'both_arms_with_waist_fixed_pelvis'


def urdf_limits(path, names):
    root=ET.parse(Path(path).expanduser()).getroot(); result={}
    for name in names:
        node=root.find("joint[@name='"+name+"']/limit")
        if node is None: raise ValueError('Missing URDF limit: '+name)
        try: lo,hi=float(node.get('lower')),float(node.get('upper'))
        except (TypeError,ValueError) as exc: raise ValueError('Invalid URDF limit: '+name) from exc
        if not math.isfinite(lo) or not math.isfinite(hi) or lo>=hi: raise ValueError('Invalid URDF limit: '+name)
        result[name]=(lo,hi)
    return result


def independent_robot_joints(path):
    root=ET.parse(Path(path).expanduser()).getroot()
    names=[joint.get('name') for joint in root.findall('joint')
           if joint.get('type') in ('revolute','prismatic','continuous') and joint.find('mimic') is None]
    if not names or any(not n for n in names) or len(set(names))!=len(names):raise ValueError('Invalid independent joints in URDF')
    return tuple(names)


class StateMismatch(RuntimeError):
    """The joints do not (yet) agree with the Planning Scene's robot state."""


def until_settled(read_once, limit_s=10., clock=None):
    """Read the robot state again until it holds still. Fingers go on moving after the hand controller reports
    completion, and a state read once then never matches again (robot, 2026-12-22)."""
    import time
    clock = clock or time.monotonic
    end, told = clock() + limit_s, False
    while True:
        try:
            return read_once()
        except StateMismatch as exc:
            if clock() >= end:
                raise RuntimeError(f'No fresh /joint_states matching the planning scene ({exc})') from exc
            if not told:
                told = True
                print(f'関節の動きが落ち着くのを待っています（最大 {limit_s:.0f} 秒）: {exc}', flush=True)


def scene_joint_values(cfg, state):
    names=list(state.joint_state.name);values=list(state.joint_state.position)
    if len(names)!=len(values) or len(set(names))!=len(names):raise ValueError('Invalid scene robot state')
    joints=dict(zip(names,values));p=cfg['planning']
    required=independent_robot_joints(p['joint_limits_urdf']) if p.get('require_complete_robot_state') else ARMS+WAIST+((PELVIS,) if p.get('pelvis_height') else ())
    missing=set(required)-joints.keys()
    if missing:raise ValueError('Planning scene missing required joints: '+', '.join(sorted(missing)))
    if any(not math.isfinite(joints[n]) for n in required):raise ValueError('Non-finite scene joint')
    if p.get('require_complete_robot_state'):
        limits=urdf_limits(p['joint_limits_urdf'],required)
        for name in required:
            if not limits[name][0]<=joints[name]<=limits[name][1]:raise ValueError('Scene joint outside URDF limits: '+name)
    for name,bounds in p.get('waist_limits',{}).items():
        if not bounds[0]<=joints[name]<=bounds[1]:raise ValueError('Initial waist outside configured limit: '+name)
    return joints,required


def validate_config(cfg, selected=None):
    errors = []
    if not isinstance(cfg, dict):
        raise ValueError('config: expected mapping')
    def mapping(parent, key, path):
        value = parent.get(key)
        if not isinstance(value, dict):
            errors.append(f'{path}: required mapping')
            return {}
        return value
    def scalar(value, path, minimum=None, maximum=None, strict=False):
        if type(value) not in (float, int) or not math.isfinite(value):
            errors.append(f'{path}: required finite number')
            return None
        value = float(value)
        if ((minimum is not None and (value <= minimum if strict else value < minimum)) or
                (maximum is not None and value > maximum)):
            errors.append(f'{path}: out of range')
            return None
        return value
    def vector(value, n, path):
        if not isinstance(value, list) or len(value) != n:
            errors.append(f'{path}: required list of {n} numbers')
            return None
        vals = [scalar(x, f'{path}[{i}]') for i, x in enumerate(value)]
        return vals if all(x is not None for x in vals) else None
    frame = cfg.get('frame_id')
    if frame != 'pelvis': errors.append('frame_id: only pelvis is supported')
    planning = mapping(cfg, 'planning', 'planning')
    for key, required in [('group', 'both_arms_with_waist'),
                          ('left_tip_link', 'left_wrist_yaw_link'),
                          ('right_tip_link', 'right_wrist_yaw_link')]:
        if planning.get(key) != required: errors.append(f'planning.{key}: must be {required}')
    for key in ('velocity_scale', 'acceleration_scale'):
        scalar(planning.get(key), 'planning.' + key, 0, .1, True)
    for key in ('timeout', 'position_tolerance', 'orientation_tolerance', 'waist_tolerance'):
        scalar(planning.get(key), 'planning.' + key, 0,
               .01 if key == 'waist_tolerance' else None, True)
    pelvis=planning.get('pelvis_height')
    if pelvis is not None:
        if not isinstance(pelvis,dict) or pelvis.get('mode')!='fixed_required': errors.append('planning.pelvis_height: fixed_required needed')
        else: scalar(pelvis.get('tolerance'),'planning.pelvis_height.tolerance',0,.00001,True)
        if not isinstance(planning.get('joint_limits_urdf'),str): errors.append('planning.joint_limits_urdf: required')
        else:
            try: urdf_limits(planning['joint_limits_urdf'],ARMS+WAIST+(PELVIS,))
            except (OSError,ValueError,ET.ParseError) as exc: errors.append('planning.joint_limits_urdf: '+str(exc))
    complete=planning.get('require_complete_robot_state',False)
    if type(complete) is not bool:errors.append('planning.require_complete_robot_state: must be boolean')
    if complete and not pelvis:errors.append('complete robot state requires fixed pelvis height')
    waist_bounds=planning.get('waist_limits')
    if waist_bounds is not None:
        if not isinstance(waist_bounds,dict) or set(waist_bounds)!=set(WAIST): errors.append('planning.waist_limits: all three waist joints required')
        else:
            for joint,limits in waist_bounds.items():
                v=vector(limits,2,'planning.waist_limits.'+joint)
                if v and (v[0]>=v[1] or min(v)<-.52 or max(v)>.52): errors.append('planning.waist_limits.'+joint+': invalid or outside conservative bounds')
    table=cfg.get('measured_table')
    if table is not None:
        if not isinstance(table,dict) or not isinstance(table.get('id'),str) or not table['id'].strip():errors.append('measured_table.id: required')
        else:
            for key in ('table_depth_m','table_front_width_m','table_rear_width_m','table_height_m','table_thickness_m','pelvis_height_m'):
                scalar(table.get(key),'measured_table.'+key,0,None,True)
            scalar(table.get('near_edge_distance_m'),'measured_table.near_edge_distance_m',0)
            scalar(table.get('table_center_y_m'),'measured_table.table_center_y_m')
    path = cfg.get('path_check')
    if path is not None:
        if not isinstance(path, dict): errors.append('path_check: required mapping')
        else:
            scalar(path.get('max_deviation_m'), 'path_check.max_deviation_m', 0, .10, True)
            scalar(path.get('max_joint_step_rad'), 'path_check.max_joint_step_rad', 0, .10, True)
            if type(path.get('max_subdivisions')) is not int or not 0 <= path['max_subdivisions'] <= 5: errors.append('path_check.max_subdivisions: expected integer 0..5')
    work = mapping(cfg, 'workspace', 'workspace')
    lo = vector(work.get('min'), 3, 'workspace.min')
    hi = vector(work.get('max'), 3, 'workspace.max')
    if lo and hi and any(a >= b for a, b in zip(lo, hi)):
        errors.append('workspace: each min must be less than max')
    objects = cfg.get('required_objects')
    if not isinstance(objects, list) or not objects or any(not isinstance(x, str) or not x.strip() for x in objects):
        errors.append('required_objects: required nonempty list of collision object IDs')
    hands = mapping(cfg, 'hands', 'hands')
    dmin = scalar(hands.get('min_distance'), 'hands.min_distance', 0, None, True)
    dmax = scalar(hands.get('max_distance'), 'hands.max_distance', 0, None, True)
    dzmax = scalar(hands.get('max_height_difference'), 'hands.max_height_difference', 0)
    if dmin is not None and dmax is not None and dmin > dmax:
        errors.append('hands: min_distance exceeds max_distance')
    stage_map = mapping(cfg, 'stages', 'stages')
    targets = {}
    for stage in ([selected] if selected else STAGES):
        section = mapping(stage_map, stage, 'stages.' + stage)
        targets[stage] = {}
        for side in ('left', 'right'):
            path = f'stages.{stage}.{side}'
            pose = mapping(section, side, path)
            xyz = vector(pose.get('position'), 3, path + '.position')
            q = vector(pose.get('orientation'), 4, path + '.orientation')
            if q:
                norm = math.hypot(*q)
                if abs(norm - 1.0) > 0.001: errors.append(path + '.orientation: quaternion must be unit length')
            if xyz and lo and hi and any(not a <= x <= b for x, a, b in zip(xyz, lo, hi)):
                errors.append(path + '.position: outside workspace')
            targets[stage][side] = (xyz, q)
        left, right = targets[stage]['left'][0], targets[stage]['right'][0]
        if left and right:
            distance = math.dist(left, right)
            if dmin is not None and dmax is not None and not dmin <= distance <= dmax:
                errors.append(f'stages.{stage}: hand distance outside bounds')
            if dzmax is not None and abs(left[2] - right[2]) > dzmax:
                errors.append(f'stages.{stage}: hand height difference outside bounds')
    if errors:
        raise ValueError('Invalid configuration:\n  ' + '\n  '.join(errors))
    return targets


def validate_trajectory(traj, waist_start, waist_tolerance, waist_limits=None, pelvis_start=None, pelvis_tolerance=None, limits=None, allow_missing_pelvis=False):
    from cloth_reach_checks import check_trajectory
    allowed=ALLOWED | ({PELVIS} if pelvis_start is not None else set())
    check_trajectory(traj,allowed)
    names=list(traj.joint_names)
    if not set(ARMS) <= set(names): raise ValueError('Trajectory must contain all arm joints')
    if pelvis_start is not None and (not set(WAIST) <= set(names) or (PELVIS not in names and not allow_missing_pelvis)): raise ValueError('Trajectory must contain waist and pelvis height joints')
    for point in traj.points:
        for name,value in zip(names,point.positions):
            if limits is not None and (name not in limits or not limits[name][0]<=value<=limits[name][1]): raise ValueError('URDF joint limit violated: '+name)
            if name in WAIST:
                if waist_limits is not None:
                    if not waist_limits[name][0]<=value<=waist_limits[name][1]: raise ValueError('Waist limit violated: '+name)
                elif abs(value-waist_start[name])>waist_tolerance:raise ValueError('Waist joint moved beyond tolerance: '+name)
            if name==PELVIS:
                if abs(value-pelvis_start)>pelvis_tolerance:raise ValueError('pelvis_height_joint moved')
                index=names.index(name)
                for field in ('velocities','accelerations'):
                    values=getattr(point,field)
                    if values and abs(values[index])>pelvis_tolerance:raise ValueError('pelvis_height_joint has nonzero '+field)


def table_xy(t, dx, dy):
    """Table coordinates relative to the midpoint of its near edge."""
    angle = t.get('yaw_rad', 0.)
    c, s = math.cos(angle), math.sin(angle)
    return (t['near_edge_distance_m'] + c*dx - s*dy,
            t['table_center_y_m'] + s*dx + c*dy)


def table_mesh(cfg):
    from geometry_msgs.msg import Point, Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import Mesh, MeshTriangle
    t=cfg['measured_table'];d=t['table_depth_m'];near=t['near_edge_distance_m'];front=t['table_front_width_m']/2;rear=t['table_rear_width_m']/2
    top=t['table_height_m']-t['pelvis_height_m'];bottom=top-t['table_thickness_m'];cy=t['table_center_y_m']
    verts = [(*table_xy(t, dx, sign*half), z)
             for z in (bottom, top) for dx, half in ((0., front),(d, rear))
             for sign in (-1,1)]
    faces=[(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
    mesh=Mesh();mesh.vertices=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in verts]
    mesh.triangles=[MeshTriangle(vertex_indices=list(indices)) for indices in faces]
    obj=CollisionObject();obj.header.frame_id=cfg['frame_id'];obj.id=t['id'];obj.operation=CollisionObject.ADD
    obj.meshes=[mesh];pose=Pose();pose.orientation.w=1.;obj.mesh_poses=[pose]
    return obj


def build_goal(cfg, target, start_state, waist):
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, JointConstraint
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    p = cfg['planning']
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = p['group']
    req.start_state = copy.deepcopy(start_state)
    req.allowed_planning_time = float(p['timeout'])
    req.num_planning_attempts = 5
    req.max_velocity_scaling_factor = float(p['velocity_scale'])
    req.max_acceleration_scaling_factor = float(p['acceleration_scale'])
    constraints = Constraints()
    for side in ('left', 'right'):
        xyz, q = target[side]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        pos = PositionConstraint()
        pos.header.frame_id = cfg['frame_id']
        pos.link_name = p[side + '_tip_link']
        pos.weight = 1.0
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [float(p['position_tolerance'])]
        pos.constraint_region.primitives = [sphere]
        pos.constraint_region.primitive_poses = [pose]
        orient = OrientationConstraint()
        orient.header.frame_id = cfg['frame_id']
        orient.link_name = pos.link_name
        orient.orientation = pose.orientation
        orient.absolute_x_axis_tolerance = orient.absolute_y_axis_tolerance = orient.absolute_z_axis_tolerance = float(p['orientation_tolerance'])
        orient.weight = 1.0
        constraints.position_constraints.append(pos)
        constraints.orientation_constraints.append(orient)
    req.goal_constraints = [constraints]
    for name in WAIST:
        jc = JointConstraint(); jc.joint_name = name
        if p.get('waist_limits'):
            lo,hi=p['waist_limits'][name];jc.position=(lo+hi)/2;jc.tolerance_below=jc.position-lo;jc.tolerance_above=hi-jc.position
        else:
            jc.position = waist[name];jc.tolerance_above = jc.tolerance_below = float(p['waist_tolerance'])
        jc.weight = 1.0;req.path_constraints.joint_constraints.append(jc)
    if p.get('pelvis_height') and p['group'] != FIXED_GROUP:
        jc=JointConstraint();jc.joint_name=PELVIS;jc.position=waist[PELVIS]
        jc.tolerance_above=jc.tolerance_below=float(p['pelvis_height']['tolerance']);jc.weight=1.
        req.path_constraints.joint_constraints.append(jc)
    goal.planning_options.plan_only = True
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    if cfg.get('measured_table') and not cfg.get('verified_objects'): goal.planning_options.planning_scene_diff.world.collision_objects=[table_mesh(cfg)]
    return goal


def check_plan_result(cfg, start, scene_waist, result):
    traj=result.planned_trajectory.joint_trajectory
    if PELVIS in traj.joint_names:
        index=list(traj.joint_names).index(PELVIS); base=scene_waist.get(PELVIS,0.)
        for field in ('positions','velocities','accelerations'):
            values=[getattr(pt,field)[index] for pt in traj.points if getattr(pt,field)]
            if values:
                deviation=max(abs(x-base) for x in values) if field=='positions' else max(abs(x) for x in values)
                print(f'pelvis {field}: values={values}, max deviation={deviation:.9g}',flush=True)
    if result.planned_trajectory.multi_dof_joint_trajectory.points: raise ValueError('Multi-DOF trajectory is not supported')
    p=cfg['planning'];pelvis=scene_waist.get(PELVIS) if p.get('pelvis_height') else None
    limits=urdf_limits(p['joint_limits_urdf'],ARMS+WAIST+(PELVIS,)) if pelvis is not None else None
    if p['group'] == FIXED_GROUP and PELVIS in traj.joint_names: raise ValueError('Fixed pelvis group must exclude pelvis_height_joint')
    if p['group'] != FIXED_GROUP and pelvis is not None and PELVIS not in traj.joint_names: raise ValueError('Trajectory missing pelvis_height_joint')
    validate_trajectory(traj,scene_waist,p['waist_tolerance'],p.get('waist_limits'),pelvis,p['pelvis_height']['tolerance'] if pelvis is not None else None,limits,allow_missing_pelvis=p['group']==FIXED_GROUP)
    state=dict(zip(start.joint_state.name,start.joint_state.position));returned=result.trajectory_start.joint_state
    actual=dict(zip(returned.name,returned.position));required=independent_robot_joints(p['joint_limits_urdf']) if p.get('require_complete_robot_state') else ARMS+WAIST+((PELVIS,) if pelvis is not None else ())
    if len(actual)!=len(returned.name) or len(returned.name)!=len(returned.position) or any(n not in actual or n not in state or not math.isfinite(actual[n]) or not math.isfinite(state[n]) or abs(actual[n]-state[n])>(p['pelvis_height']['tolerance'] if n==PELVIS and pelvis is not None else .01) for n in required):raise ValueError('Planned start differs from requested start')
    if any(n not in state or abs(pos-state[n])>(p['pelvis_height']['tolerance'] if n==PELVIS and pelvis is not None else .01) for n,pos in zip(traj.joint_names,traj.points[0].positions)):raise ValueError('Trajectory start differs from requested start')


def point_segment_distance(point, start, end):
    delta = [b-a for a,b in zip(start,end)]
    denom = sum(v*v for v in delta)
    fraction = 0.0 if denom == 0 else max(0.0, min(1.0, sum((p-a)*v for p,a,v in zip(point,start,delta))/denom))
    return math.dist(point, [a+fraction*v for a,v in zip(start,delta)])


def sampled_states(plan, max_step):
    """Sample joint interpolation, including every original trajectory point."""
    traj = plan.planned_trajectory.joint_trajectory
    start = plan.trajectory_start
    index = {n:i for i,n in enumerate(start.joint_state.name)}
    if any(n not in index for n in traj.joint_names):
        raise ValueError('Trajectory joint missing from FK robot state')
    previous = None
    for point in traj.points:
        values = list(point.positions)
        count = 1 if previous is None else max(1, math.ceil(max(abs(a-b) for a,b in zip(previous, values))/max_step))
        for step in range(1,count+1):
            state = copy.deepcopy(start)
            positions = list(state.joint_state.position)
            for j,name in enumerate(traj.joint_names):
                positions[index[name]] = values[j] if previous is None else previous[j]+(values[j]-previous[j])*step/count
            state.joint_state.position = positions
            state.joint_state.velocity = []
            state.joint_state.effort = []
            yield state
        previous = values


def check_grasp_path(plan, endpoints, fk, max_step, tolerance):
    maximum = 0.0
    for state in sampled_states(plan, max_step):
        positions = fk(state)
        for side in ('left','right'):
            maximum = max(maximum, point_segment_distance(positions[side], endpoints[side][0], endpoints[side][1]))
    return maximum


def midpoint_target(a, b):
    return {side: ([ (x+y)/2 for x,y in zip(a[side][0],b[side][0]) ], b[side][1]) for side in ('left','right')}


def plan_checked_segment(cfg, name, start, waist, start_target, target, plan_one, fk, depth=0):
    from g1_plan_approach import chained_start
    settings = cfg['path_check']
    result = plan_one(name, build_goal(cfg,target,start,waist))
    check_plan_result(cfg,start,waist,result)
    def grasp(target, side):
        from g1_measured_spread import rotate_xyzw
        position, quat = target[side]
        return [a+b for a,b in zip(position, rotate_xyzw(quat, cfg['grasp_offsets'][side]))]
    ends = {side:(grasp(start_target,side), grasp(target,side)) for side in ('left','right')}
    deviation = check_grasp_path(result, ends, fk, settings['max_joint_step_rad'], settings['max_deviation_m'])
    print(f'{name}: maximum sampled grasp deviation {deviation:.4f} m', flush=True)
    if deviation <= settings['max_deviation_m']:
        return [result]
    if depth >= settings['max_subdivisions']:
        raise ValueError(f'{name}: FK deviation {deviation:.4f} m exceeds limit after subdivision')
    mid = midpoint_target(start_target, target)
    first = plan_checked_segment(cfg,name+'/1',start,waist,start_target,mid,plan_one,fk,depth+1)
    second = plan_checked_segment(cfg,name+'/2',chained_start(first[-1]),waist,mid,target,plan_one,fk,depth+1)
    return first+second


def plan_stages(cfg, targets, initial_state, scene_waist, plan_one, publish):
    from g1_plan_approach import chained_start
    start=copy.deepcopy(initial_state);plans=[]
    for name,target in targets.items():
        try:
            result=plan_one(name,build_goal(cfg,target,start,scene_waist))
            check_plan_result(cfg,start,scene_waist,result)
        except (ValueError, RuntimeError) as exc:
            raise type(exc)(f'Stage {name} failed: {exc}') from exc
        plans.append(result);publish(name,plans);start=chained_start(result)
    return plans


def plan_return(cfg, example_target, initial_state, scene_waist, positions, plan_one, publish, stage='return'):
    from moveit_msgs.msg import Constraints, JointConstraint
    if set(positions)!=set(ARMS+WAIST):raise ValueError('Return pose requires exactly both arms and waist')
    p=cfg['planning'];limits=urdf_limits(p['joint_limits_urdf'],ARMS+WAIST+(PELVIS,))
    for name,value in positions.items():
        if not isinstance(value,(int,float)) or not math.isfinite(value) or not limits[name][0]<=value<=limits[name][1]:raise ValueError('Invalid return joint: '+name)
        if name in WAIST and not p['waist_limits'][name][0]<=value<=p['waist_limits'][name][1]:raise ValueError('Return waist outside configured limits: '+name)
    goal=build_goal(cfg,example_target,initial_state,scene_waist);constraints=Constraints()
    for name in ARMS+WAIST:
        jc=JointConstraint();jc.joint_name=name;jc.position=float(positions[name]);jc.tolerance_above=jc.tolerance_below=.001;jc.weight=1.;constraints.joint_constraints.append(jc)
    if (stage != 'return' or cfg.get('walk_scene')) and p.get('pelvis_height') and p['group'] != FIXED_GROUP:
        # Time parameterization amplifies even sub-micrometre goal jitter.
        # Ask for a tighter goal and path, keep all original output checks.
        height = next(j for j in goal.request.path_constraints.joint_constraints if j.joint_name == PELVIS)
        height.tolerance_above = height.tolerance_below = min(1e-10, p['pelvis_height']['tolerance'])
        constraints.joint_constraints.append(copy.deepcopy(height))
    goal.request.goal_constraints=[constraints]
    result=plan_one(stage,goal);check_plan_result(cfg,initial_state,scene_waist,result)
    traj=result.planned_trajectory.joint_trajectory;end=dict(zip(traj.joint_names,traj.points[-1].positions))
    if any(n not in end or abs(end[n]-positions[n])>.01 for n in ARMS+WAIST):raise ValueError('Return trajectory endpoint differs from saved pose')
    publish(stage,[result]);return result


def validate_simulation_environment(environment):
    if environment.get('ROS_DOMAIN_ID') != '165' or environment.get('ROS_LOCALHOST_ONLY') != '1' or environment.get('ROS_STATIC_PEERS'):
        raise ValueError('Simulation requires ROS_DOMAIN_ID=165 and ROS_LOCALHOST_ONLY=1, without static peers')


def validate_mock_components(components):
    if not components or any(item.plugin_name != 'mock_components/GenericSystem' or item.state.label != 'active' for item in components):
        raise RuntimeError('Simulation requires exclusively active mock_components/GenericSystem hardware')


def verify_controller_coverage(trajectory, controllers, configured):
    """Fail closed when MoveIt cannot account for each planned joint."""
    if not controllers or len(controllers) != len(set(controllers)):
        raise ValueError('Specify distinct MoveIt controllers')
    covered = set()
    for name in controllers:
        joints = configured.get(name)
        if not joints:
            raise ValueError('Missing MoveIt controller joint configuration: ' + name)
        covered.update(joints)
    missing = set(trajectory.joint_names) - covered
    if missing:
        raise ValueError('MoveIt controller configuration does not cover trajectory joints: ' + ', '.join(sorted(missing)))


def stretch_trajectory(result, factor):
    if not math.isfinite(factor) or factor < 1:
        raise ValueError('Can only slow down a plan')
    for point in result.planned_trajectory.joint_trajectory.points:
        d = point.time_from_start
        d.sec, d.nanosec = divmod(round((d.sec*10**9+d.nanosec)*factor), 10**9)
        point.velocities = [v/factor for v in point.velocities]
        point.accelerations = [a/factor**2 for a in point.accelerations]


def execute_reviewed_segments(name, segments, display, confirm, revalidate, execute, mode="hardware"):
    for index, plan in enumerate(segments, 1):
        label = f'{name} {index}/{len(segments)}'
        display(label, [plan])
        if not confirm(f'EXECUTE {mode.upper()} {name.upper()} {index}/{len(segments)}'):
            raise RuntimeError(f'{label}: execution cancelled; remaining stages stopped')
        revalidate(plan)
        execute(plan)


def run_ros(cfg, targets, return_pose=None, execute=None, controllers=None, local_sequence=None, walk_stage=None):
    if execute and ((return_pose is None and not cfg.get('path_check')) or
                    not cfg.get('planning', {}).get('pelvis_height') or
                    not cfg['planning'].get('require_complete_robot_state') or not controllers):
        raise ValueError('Execution requires measured FK checking, fixed pelvis, complete robot state and named controllers')
    import os
    if execute == 'simulation' or cfg['planning']['group'] == FIXED_GROUP: validate_simulation_environment(os.environ)
    if cfg['planning']['group'] == FIXED_GROUP and execute == 'hardware': raise ValueError('Fixed pelvis group is restricted to local simulation')
    import rclpy
    import signal
    from types import SimpleNamespace
    from rclpy.signals import SignalHandlerOptions
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from moveit_msgs.action import MoveGroup, ExecuteTrajectory
    from std_msgs.msg import String
    from controller_manager_msgs.srv import ListHardwareComponents
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType
    from moveit_msgs.srv import GetPlanningScene, GetPositionFK
    from moveit_msgs.msg import DisplayTrajectory, PlanningSceneComponents
    from sensor_msgs.msg import JointState
    from visualization_msgs.msg import Marker
    from g1_reach_cloth_corner import CornerReach
    from cloth_reach_checks import check_start_state
    from intent_display import IntentDisplay, accepted_status
    from short_words import accepted, describe, short
    import select

    class SpreadPlanner(Node):
        wait = CornerReach.wait
        cancel = CornerReach.cancel
        action = CornerReach.action
        def confirm(self, phrase):
            # Display only: the wrapped confirm decides, its result is returned unchanged.
            if phrase == 'SAFE POSE': self.stage = 'SAFE POSE'
            self.intent.status(self.stage, 'WAITING', 'type: ' + short(phrase))
            result = self.read_confirmation(phrase)
            if result: self.intent.status(self.stage, *accepted_status(phrase))
            else: self.intent.status(self.stage, 'ABORTED', 'cancelled: ' + phrase)
            return result
        def read_confirmation(self, phrase):
            # Only the word for this step (or the full phrase) goes on; anything else cancels.
            if not sys.stdin.isatty():
                raise RuntimeError('Execution requires an interactive terminal')
            from g1_measured_spread import discard_typeahead
            from short_words import SafeRequested, is_safe, typed_safe
            asks_safe = phrase.startswith('SAFE POSE')     # there a word typed ahead must not count
            if not asks_safe and typed_safe(): raise SafeRequested()
            discard_typeahead()
            what = describe(self.stage)
            notice, self.notice = getattr(self, 'notice', ''), ''
            if notice: print(notice, flush=True)
            print(f'\n>>> {self.stage}{": " + what if what else ""}\n    [{phrase}]\n'
                  f"    Check RViz. Type '{short(phrase)}' to go on, anything else cancels:", flush=True)
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=.05)
                if select.select([sys.stdin], [], [], 0)[0]:
                    line = sys.stdin.readline()
                    if not asks_safe and is_safe(line): raise SafeRequested()
                    return accepted(line, phrase)
            return False
        def wait(self, future, timeout, label):
            # While the arms move, safe + Enter cancels the motion like Ctrl+C (CornerReach.action cancels the goal).
            if not self.listening: return CornerReach.wait(self, future, timeout, label)
            from short_words import SafeRequested, typed_safe
            deadline = time.monotonic() + timeout
            while rclpy.ok() and not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.05)
                if self.interrupted:      # raised here, not inside spin_once: that would break the replies we need to stop
                    self.listening = False
                    raise KeyboardInterrupt('Ctrl+C')
                if typed_safe():
                    self.listening = False
                    raise SafeRequested()
            return CornerReach.wait(self, future, .01, label)
        def cancel(self, handle):
            # MoveIt answers a cancellation of /execute_trajectory only after the motion has ended (seen in
            # simulation, 2026-12-22), so stop the arm controller itself first.
            if self.executing and self.stop_arms():
                try:
                    CornerReach.wait(self, handle.get_result_async(), 5., 'End of the motion')
                    print('The arm motion was stopped; check that the robot is still.', flush=True)
                    return
                except Exception as exc:
                    self.get_logger().error(f'MoveIt did not report the end of the motion: {exc}')
            CornerReach.cancel(self, handle)
        def stop_arms(self):
            from action_msgs.srv import CancelGoal
            pending = [client.call_async(CancelGoal.Request()) for client in self.arm_cancel]   # all goals
            self.execution_event.publish(String(data='stop'))
            confirmed = True
            for name, future in zip(controllers, pending):
                try:
                    if not CornerReach.wait(self, future, 2., name + ' stop').goals_canceling:
                        raise RuntimeError('no motion was running there')
                    print(f'{name}: stop sent directly to the arm controller', flush=True)
                except Exception as exc:
                    self.get_logger().error(f'{name}: stop NOT confirmed ({exc}). Use the physical stop procedure.')
                    confirmed = False
            return confirmed
        def execute_plan(self, plan):
            self.intent.begin_execution(self.stage, plan, lambda: {k: v[0] for k, v in self.joints.items()})
            done = False
            self.interrupted = False
            before = signal.signal(signal.SIGINT, lambda *_: setattr(self, 'interrupted', True))
            try:
                self.listening = self.executing = True
                result = CornerReach.execute_plan(self, plan)
                done = True
                return result
            finally:
                self.listening = self.executing = False
                signal.signal(signal.SIGINT, before)
                self.intent.end_execution(done, self.stage)
        def scene_snapshot(self):
            # Unrelated TF trees (viewers, cameras, odometry) also appear in
            # fixed_frame_transforms. Keep only frames collision geometry uses.
            import json
            data = json.loads(CornerReach.scene_snapshot(self))
            used = {cfg['frame_id'], 'pelvis', 'pelvis_lift_base', 'world'}
            used.update(o['header']['frame_id'] for o in data['world']['collision_objects'])
            used.update(a['object']['header']['frame_id'] for a in data['robot_state']['attached_collision_objects'])
            data['fixed_frame_transforms'] = [t for t in data['fixed_frame_transforms']
                                              if t['header']['frame_id'] in used and t['child_frame_id'] in used]
            return json.dumps(data, sort_keys=True)
        def __init__(self):
            super().__init__('g1_spread_cloth')
            self.joints = {}
            self.stage = ''
            self.listening = self.executing = False
            if execute:
                from action_msgs.srv import CancelGoal
                self.arm_cancel = [self.create_client(CancelGoal, f'/{name}/follow_joint_trajectory/_action/cancel_goal')
                                   for name in controllers]
                self.execution_event = self.create_publisher(String, '/trajectory_execution_event', 1)
            self.intent = IntentDisplay(self, cfg['frame_id'])
            self.args = SimpleNamespace(required_objects=cfg['required_objects'], controllers=controllers, execution_timeout=600.0)
            self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
            self.planner = ActionClient(self, MoveGroup, '/move_action')
            self.scene = self.create_client(GetPlanningScene, '/get_planning_scene')
            self.scene_client = self.scene
            if execute:
                self.execution_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
                self.controller_params = self.create_client(GetParameters, '/move_group/get_parameters')
                if execute == 'simulation': self.hardware_components = self.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
            self.fk_client = self.create_client(GetPositionFK, '/compute_fk')
            self.display = self.create_publisher(DisplayTrajectory, '/display_planned_path',
                                                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.table_marker = self.create_publisher(Marker,'/measured_spread_table_marker',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        on_joints = CornerReach.on_joints
        now_ns = CornerReach.now_ns
        def initial(self):
            return until_settled(self.read_initial)
        def read_initial(self):
            if not self.scene.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('/get_planning_scene unavailable')
            req = GetPlanningScene.Request()
            req.components.components = (PlanningSceneComponents.ROBOT_STATE |
                                         PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
            scene = self.wait(self.scene.call_async(req), 5.0, 'Planning scene').scene
            objects = {o.id for o in scene.world.collision_objects if o.primitives or o.meshes or o.planes}
            missing = set(cfg['required_objects']) - objects
            if missing: raise RuntimeError('Missing collision objects: ' + ', '.join(sorted(missing)))
            state = scene.robot_state
            joints,required=scene_joint_values(cfg,state)
            if cfg.get('verified_objects'):
                from g1_spread_scene import mismatches
                bad = mismatches(scene, cfg['verified_objects'])
                if bad:
                    raise RuntimeError(f'Scene geometry changed: {bad}')
            if cfg.get('no_spread_table') and cfg.get('measured_table') and cfg['measured_table']['id'] in objects:
                if not getattr(self, 'warned_stale_table', False):
                    self.warned_stale_table = True
                    print(f"WARNING: {cfg['measured_table']['id']} is still in the Planning Scene from an earlier "
                          'run and is treated as an obstacle; remove it in RViz if that table is not there.',
                          flush=True)
            elif cfg.get('measured_table') and cfg['measured_table']['id'] in objects:
                expected=table_mesh(cfg)
                actual=next(o for o in scene.world.collision_objects if o.id==expected.id)
                pose=actual.pose; expected_z=joints.get(PELVIS,0.) if actual.header.frame_id=='pelvis_lift_base' else 0.
                frame_ok=actual.header.frame_id in ('pelvis','pelvis_lift_base')
                pose_ok=(abs(pose.position.x)<1e-9 and abs(pose.position.y)<1e-9 and
                         abs(pose.position.z-expected_z)<1e-6 and abs(pose.orientation.x)<1e-9 and
                         abs(pose.orientation.y)<1e-9 and abs(pose.orientation.z)<1e-9 and abs(abs(pose.orientation.w)-1.)<1e-9)
                if (not frame_ok or not pose_ok or actual.meshes!=expected.meshes or
                    actual.mesh_poses!=expected.mesh_poses or actual.primitives or actual.planes):
                    raise RuntimeError('Registered table geometry differs from measured table configuration')
            deadline, reason = time.monotonic() + 1.0, 'no /joint_states'
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.05)
                try:
                    now=self.now_ns()
                    check_start_state({n: joints[n] for n in required}, self.joints,now)
                    if PELVIS in required:
                        check_start_state({PELVIS:joints[PELVIS]},self.joints,now,tolerance=cfg['planning']['pelvis_height']['tolerance'])
                    break
                except ValueError as exc:
                    reason = str(exc).replace('; discard plan and retry', '')
                    continue
            else: raise StateMismatch(reason)
            state.is_diff = False
            return state, {n: joints[n] for n in WAIST+((PELVIS,) if cfg['planning'].get('pelvis_height') else ())}
        def plan_one(self, name, goal):
            self.get_logger().info(f'Planning {name} (PLAN ONLY)')
            return self.action(self.planner, goal, cfg['planning']['timeout'] + 5.0)
        def require_mock_hardware(self):
            if execute != 'simulation': return
            if not self.hardware_components.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('Cannot verify mock hardware')
            components=self.wait(self.hardware_components.call_async(ListHardwareComponents.Request()),5.0,'Hardware components').component
            validate_mock_components(components)
            if controllers != ['upper_body_controller']:
                raise RuntimeError('Simulation requires upper_body_controller')
        def controller_configuration(self):
            if not self.controller_params.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('MoveIt parameter service unavailable; cannot verify controllers')
            req = GetParameters.Request()
            req.names = ['moveit_simple_controller_manager.controller_names'] + ['moveit_simple_controller_manager.' + name + '.joints' for name in controllers]
            values = self.wait(self.controller_params.call_async(req), 5.0, 'MoveIt controller parameters').values
            if len(values) != len(controllers)+1 or any(v.type != ParameterType.PARAMETER_STRING_ARRAY for v in values):
                raise RuntimeError('Cannot verify MoveIt simple controller joint configuration')
            if not set(controllers) <= set(values[0].string_array_value):
                raise RuntimeError('Requested controller not registered in MoveIt')
            return {name: list(value.string_array_value) for name,value in zip(controllers,values[1:])}
        def revalidate(self, plan):
            if not self.execution_client.wait_for_server(timeout_sec=5.0):
                raise RuntimeError('/execute_trajectory unavailable')
            self.require_mock_hardware()
            verify_controller_coverage(plan.planned_trajectory.joint_trajectory, controllers, self.controller_configuration())
            if self.scene_snapshot() != self.scene_before:
                raise RuntimeError('Collision scene changed since planning; discard plan')
            planned = plan.trajectory_start.joint_state
            if len(planned.name) != len(planned.position) or len(set(planned.name)) != len(planned.name):
                raise RuntimeError('Malformed planned start state')
            expected = dict(zip(planned.name, planned.position))
            required = independent_robot_joints(cfg['planning']['joint_limits_urdf'])
            if not set(required) <= expected.keys(): raise RuntimeError('Planned start missing robot joints')
            now = self.now_ns()
            check_start_state({n:expected[n] for n in required}, self.joints, now)
            traj = plan.planned_trajectory.joint_trajectory
            from cloth_reach_checks import check_trajectory
            if check_trajectory(traj) + 5.0 > self.args.execution_timeout:
                raise RuntimeError('Execution timeout must exceed trajectory duration by 5 seconds')
            check_start_state(dict(zip(traj.joint_names,traj.points[0].positions)), self.joints, now)
            check_start_state({PELVIS:expected[PELVIS]}, self.joints, now, tolerance=cfg['planning']['pelvis_height']['tolerance'])
            check_plan_result(cfg, plan.trajectory_start, {n:expected[n] for n in WAIST+(PELVIS,)}, plan)
        def fk(self, state, include_orientation=False):
            from g1_measured_spread import rotate_xyzw
            from moveit_msgs.msg import MoveItErrorCodes
            if not self.fk_client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('/compute_fk unavailable')
            request = GetPositionFK.Request()
            request.header.frame_id = cfg['frame_id']
            request.fk_link_names = [cfg['planning'][side+'_tip_link'] for side in ('left','right')]
            request.robot_state = state
            response = self.wait(self.fk_client.call_async(request), 5.0, 'FK')
            if response.error_code.val != MoveItErrorCodes.SUCCESS or len(response.pose_stamped) != 2 or list(response.fk_link_names) != request.fk_link_names:
                raise RuntimeError('FK failed or returned unexpected links')
            output = {}; orientations={}
            for side, stamped in zip(('left','right'), response.pose_stamped):
                if stamped.header.frame_id != cfg['frame_id']:
                    raise RuntimeError('FK returned unexpected frame')
                p = stamped.pose.position; q = stamped.pose.orientation
                orientations[side]=[q.x,q.y,q.z,q.w]
                offset = rotate_xyzw(orientations[side], cfg['grasp_offsets'][side])
                output[side] = [a+b for a,b in zip((p.x,p.y,p.z), offset)]
                if not all(math.isfinite(x) for x in output[side]): raise ValueError('Non-finite FK result')
            return (output,orientations) if include_orientation else output
        def publish_table(self):
            if cfg.get('measured_table') and not cfg.get('no_spread_table'):
                obj=table_mesh(cfg);mesh=obj.meshes[0];marker=Marker();marker.header.frame_id=cfg['frame_id'];marker.header.stamp=self.get_clock().now().to_msg()
                marker.ns='measured_spread_table';marker.id=0;marker.type=Marker.TRIANGLE_LIST;marker.action=Marker.ADD;marker.pose.orientation.w=1.
                marker.scale.x=marker.scale.y=marker.scale.z=1.;marker.color.r=.65;marker.color.g=.4;marker.color.b=.2;marker.color.a=.55
                marker.points=[mesh.vertices[index] for triangle in mesh.triangles for index in triangle.vertex_indices]
                self.table_marker.publish(marker)
        def clear_planned_path(self):
            # Display only: RViz keeps showing the last planned path (a ghost robot at its end pose).
            # A one-point path at the current joint state makes the ghost coincide with the robot.
            try:
                from moveit_msgs.msg import RobotTrajectory
                from trajectory_msgs.msg import JointTrajectoryPoint
                names = list(self.joints)
                if not names: return
                positions = [float(self.joints[n][0]) for n in names]
                msg = DisplayTrajectory(); msg.model_id = 'g1'
                msg.trajectory_start.joint_state.name = names
                msg.trajectory_start.joint_state.position = positions
                path = RobotTrajectory(); path.joint_trajectory.joint_names = names
                path.joint_trajectory.points = [JointTrajectoryPoint(positions=positions)]
                msg.trajectory = [path]
                self.display.publish(msg)
            except Exception as exc:
                self.get_logger().warn(f'Intent display: planned path not cleared ({exc!r})')
        def show_intent(self, name, plans):
            # Display only; any failure here is swallowed and never reaches the caller.
            try:
                self.stage = name
                start, goals, paths = {}, {}, {'left': [], 'right': []}
                try:
                    from g1_plan_approach import chained_start
                    start, goals = self.fk(plans[-1].trajectory_start), self.fk(chained_start(plans[-1]))
                    states = list(sampled_states(plans[-1], cfg.get('path_check', {}).get('max_joint_step_rad', .1)))
                    picks = sorted({round(i * (len(states) - 1) / 14) for i in range(15)}) if len(states) > 15 else range(len(states))
                    for i in picks:
                        point = self.fk(states[i])
                        for side in paths: paths[side].append(point[side])
                except Exception as exc:
                    paths = {'left': [], 'right': []}
                    self.get_logger().warn(f'Intent display: no path ({exc!r})')
                self.intent.arm(name, start, goals, paths)
                self.intent.status(name, 'PLANNED')
            except Exception as exc:
                self.get_logger().warn(f'Intent display failed ({exc!r})')
        def publish(self, name, plans):
            msg = DisplayTrajectory()
            msg.model_id = 'g1'
            msg.trajectory_start = plans[0].trajectory_start
            msg.trajectory = [x.planned_trajectory for x in plans]
            self.display.publish(msg);self.publish_table()
            self.show_intent(name, plans)
            self.get_logger().info(f'{name}: published {len(plans)} chained stages; inspect RViz')
            for _ in range(10): rclpy.spin_once(self, timeout_sec=.05)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    previous_signal = signal.signal(signal.SIGINT, signal.default_int_handler)
    node = SpreadPlanner()
    outcome = 'DONE'
    try:
        if not node.planner.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/move_action unavailable')
        if execute == 'hardware' and node.get_parameter('use_sim_time').value: raise ValueError('Hardware mode requires wall-clock time')
        if execute == 'simulation': node.require_mock_hardware()
        if local_sequence is not None:
            validate_simulation_environment(os.environ)
            if execute and (cfg["planning"]["group"] != FIXED_GROUP or execute != "simulation"):
                raise ValueError("Relative scene updates require isolated mock MoveIt")
            return local_sequence(node)
        if walk_stage is not None:
            from g1_spread_scene import sync_scene, scene_objects
            mode = cfg.get('walk_scene')
            if execute and mode != execute:
                raise ValueError('Missing matching execution and scene modes')
            cfg['verified_objects'] = (sync_scene(node, cfg, walk_stage[0], mode, node.confirm)
                                       if mode else scene_objects(cfg, walk_stage[0]))
        start, waist = node.initial()
        node.publish_table()
        for _ in range(10): rclpy.spin_once(node, timeout_sec=.05)
        if walk_stage is not None:
            from g1_measured_spread import run_walk_stages
            run_walk_stages(cfg, node, start, waist, *walk_stage, execute, return_pose)
        elif return_pose is not None:
            if execute: node.scene_before=node.scene_snapshot()
            result=plan_return(cfg,next(iter(targets.values())),start,waist,return_pose,node.plan_one,node.publish)
            if execute:
                if not node.confirm('CLOTH REMOVED'):
                    raise RuntimeError('Cloth removal not confirmed; return cancelled')
                execute_reviewed_segments('return',[result],node.publish,node.confirm,node.revalidate,node.execute_plan,execute)
        elif cfg.get('path_check'):
            from g1_plan_approach import chained_start
            from g1_measured_spread import rotate_xyzw
            reference=cfg['initial_target']; actual,actual_q=node.fk(start,True)
            needs_prepare=False
            for side in ('left','right'):
                xyz,q=reference[side]; offset=rotate_xyzw(q,cfg['grasp_offsets'][side])
                expected=[a+b for a,b in zip(xyz,offset)]
                angle=2*math.acos(min(1.,abs(sum(a*b for a,b in zip(q,actual_q[side])))))
                if math.dist(actual[side],expected)>cfg['planning']['position_tolerance'] or angle>cfg['planning']['orientation_tolerance']: needs_prepare=True
            all_plans=[]
            if needs_prepare:
                try:
                    if execute: node.scene_before=node.scene_snapshot()
                    result=node.plan_one('PREPARE',build_goal(cfg,reference,start,waist))
                    check_plan_result(cfg,start,waist,result)
                    end=chained_start(result); reached,reached_q=node.fk(end,True)
                    for side in ('left','right'):
                        xyz,q=reference[side];offset=rotate_xyzw(q,cfg['grasp_offsets'][side])
                        if math.dist(reached[side],[a+b for a,b in zip(xyz,offset)])>cfg['planning']['position_tolerance']+1e-6:
                            raise ValueError('PREPARE endpoint differs from initial grasp target: '+side)
                        angle=2*math.acos(min(1.,abs(sum(a*b for a,b in zip(q,reached_q[side])))))
                        if angle>cfg['planning']['orientation_tolerance']+1e-6:
                            raise ValueError('PREPARE endpoint orientation differs from target: '+side)
                    all_plans.append(result)
                    if execute: execute_reviewed_segments('prepare',[result],node.publish,node.confirm,node.revalidate,node.execute_plan,execute)
                    else: node.publish('PREPARE',all_plans)
                    start=end
                except (ValueError,RuntimeError) as exc:
                    raise type(exc)(f'Stage PREPARE failed: {exc}') from exc
            for name,target in targets.items():
                try:
                    if execute: node.scene_before=node.scene_snapshot()
                    segments=plan_checked_segment(cfg,name,start,waist,reference,target,node.plan_one,node.fk)
                except (ValueError,RuntimeError) as exc:
                    raise type(exc)(f'Stage {name} failed: {exc}') from exc
                all_plans.extend(segments)
                if execute:
                    execute_reviewed_segments(name,segments,node.publish,node.confirm,node.revalidate,node.execute_plan,execute)
                else:
                    node.publish(name,all_plans)
                start=chained_start(segments[-1]); reference=target
        else:
            if execute: raise ValueError("Execution requires FK-checked measured trajectory")
            plan_stages(cfg, targets, start, waist, node.plan_one, node.publish)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline: rclpy.spin_once(node, timeout_sec=.05)
    except BaseException:
        outcome = 'ABORTED'
        raise
    finally:
        try:
            node.clear_planned_path()
            node.intent.close(node.stage, outcome)
            for _ in range(6): rclpy.spin_once(node, timeout_sec=.05)
        except Exception: pass
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        signal.signal(signal.SIGINT, previous_signal)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--stage', choices=STAGES)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    with open(args.config, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    targets = validate_config(cfg, args.stage)
    print('PLAN ONLY; no motion or hand commands. Target limits apply only to configured endpoints.', flush=True)
    print('Single stage starts from current robot state.' if args.stage else 'Stages use previous planned end state.', flush=True)
    if args.dry_run:
        print('Configuration valid; ROS/MoveIt not contacted.')
    else:
        run_ros(cfg, targets)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, RuntimeError, yaml.YAMLError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print('Interrupted; no execution requested.', file=sys.stderr)
        sys.exit(130)
