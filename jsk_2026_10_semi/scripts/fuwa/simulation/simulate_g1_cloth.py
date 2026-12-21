#!/usr/bin/env python3
"""Fixed-base Inspire DFQ G1 + table/cloth preview and position-only IK."""
import argparse
import copy
import json
import math
from pathlib import Path
import queue
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml
from simulate_cloth import create_xml,load_config
from g1_ik import ARM_NAMES, WAIST_NAMES, collisions, joint_indices, positions, solve, solve_configured


def parse_inputs(path):
    with open(path,encoding='utf-8') as f: cfg=yaml.safe_load(f)
    if not isinstance(cfg,dict): raise ValueError('Expected configuration mapping')
    for key in ('model','robot','ik'):
        if not isinstance(cfg.get(key),dict): raise ValueError('Missing config: '+key)
    robot=cfg['robot']; settings=cfg['ik']
    for name in ('near_edge_distance_m','base_y_m','base_yaw_rad','floor_clearance_m'):
        if type(robot.get(name)) not in (int,float) or not math.isfinite(robot[name]): raise ValueError('Invalid robot.'+name)
    if robot['near_edge_distance_m']<0 or robot['floor_clearance_m']<0: raise ValueError('Distance/clearance must be nonnegative')
    if robot.get('base_x_m') is not None and (type(robot['base_x_m']) not in (int,float) or not math.isfinite(robot['base_x_m'])): raise ValueError('Invalid base_x_m')
    height=robot.get('pelvis_height_m')
    if height is not None and (type(height) not in (int,float) or not math.isfinite(height) or height<=0): raise ValueError('Invalid pelvis_height_m')
    for side in ('left','right'):
        p=robot.get(side+'_grasp_offset_m')
        if not isinstance(p,list) or len(p)!=3 or any(type(v) not in (float,int) or not math.isfinite(v) for v in p): raise ValueError('Invalid '+side+' offset')
    for k in ('position_tolerance_m','damping','max_step_rad'):
        if type(settings.get(k)) not in (int,float) or not math.isfinite(settings[k]) or settings[k]<=0: raise ValueError('Invalid ik.'+k)
    if type(settings.get('collision_margin_m')) not in (int,float) or not math.isfinite(settings['collision_margin_m']) or settings['collision_margin_m']<0: raise ValueError('Invalid ik.collision_margin_m')
    if type(settings.get('max_iterations')) is not int or not 1<=settings['max_iterations']<=2000: raise ValueError('Invalid max_iterations')
    initial=robot.get('initial_arm_positions')
    if not isinstance(initial,dict) or any(k not in ARM_NAMES or type(v) not in (int,float) or not math.isfinite(v) for k,v in initial.items()): raise ValueError('initial_arm_positions must contain valid arm joints')
    return cfg,load_config(cfg['cloth_config'])


def source_robot(config):
    base=Path(config['model']['description_dir']).expanduser().resolve()
    path=base/config['model']['urdf_name']; srdf=Path(config['model']['srdf']).expanduser().resolve()
    if not path.is_file() or not srdf.is_file(): raise FileNotFoundError(f'URDF or SRDF missing: {path}, {srdf}')
    root=ET.fromstring(path.read_text()); compiler=root.find('./mujoco/compiler')
    if compiler is None: raise ValueError('URDF has no MuJoCo compiler element')
    compiler.attrib.pop('meshdir',None); compiler.set('fusestatic','false')
    assets={}
    for mesh in root.findall('.//mesh'):
        source=mesh.get('filename','')
        if not source.startswith('package://g1_description/meshes/'):
            raise ValueError(f'Unsupported mesh URI: {source}')
        name=Path(source).name; filename=base/'meshes'/name
        assets[name]=filename.read_bytes(); mesh.set('filename',name)
    robot_model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),assets)
    robot_data=mujoco.MjData(robot_model); mujoco.mj_forward(robot_model,robot_data)
    # Derive foot height from actual collision spheres, rather than guessing pelvis height.
    bottom=[]
    for i in range(robot_model.ngeom):
        name=robot_model.body(robot_model.geom_bodyid[i]).name or ''
        if 'ankle_roll_link' in name and robot_model.geom_contype[i] and robot_model.geom_type[i]==mujoco.mjtGeom.mjGEOM_SPHERE:
            bottom.append(float(robot_data.geom_xpos[i,2]-robot_model.geom_size[i,0]))
    if len(bottom)<2: raise ValueError('Cannot derive floor contact from ankle collision spheres')
    with tempfile.TemporaryDirectory(prefix='fuwa_g1_') as tmp:
        target=str(Path(tmp)/'model.xml'); mujoco.mj_saveLastXML(target,robot_model)
        mjcf=ET.parse(target).getroot()
    return mjcf,assets,srdf,-min(bottom)


def build_scene(config, cloth_cfg, include_cloth=True, include_waist=False, scene_editor=None, include_hands=False, extra_joints=()):
    robot,assets,srdf,foot_height=source_robot(config)
    robot_world=robot.find('worldbody'); pelvis=robot_world.find("body[@name='pelvis']")
    if pelvis is None: raise RuntimeError('No pelvis body in generated robot')
    # Remove all non-arm joints: these bodies become rigid; no actuators or joints command fingers/legs/waist.
    for body in pelvis.iter('body'):
        for joint in list(body.findall('joint')):
            if joint.get('name') not in ARM_NAMES and not (include_waist and joint.get('name') in WAIST_NAMES) and not (include_hands and (joint.get('name','').startswith(('L_','R_')))): body.remove(joint)
    for side in ('left','right'):
        name=('L' if side=='left' else 'R')+'_hand_base_link'
        body=pelvis.find(".//body[@name='"+name+"']")
        if body is None: raise RuntimeError('Missing Inspire palm '+name)
        ET.SubElement(body,'site',name=side+'_grasp',pos=' '.join(map(str,config['robot'][side+'_grasp_offset_m'])),size='.015',rgba='0 1 0 1')
    for side in ('left','right'):
        wrist=pelvis.find(".//body[@name='"+side+"_wrist_yaw_link']")
        if wrist is None: raise RuntimeError('Missing wrist '+side)
        ET.SubElement(wrist,'site',name=side+'_wrist',pos='0 0 0',size='.01',rgba='0 1 1 1')
    table=cloth_cfg['table']; robot_cfg=config['robot']; tx,ty=table['position']
    bx=robot_cfg.get('base_x_m'); bx=tx-table['depth']/2-robot_cfg['near_edge_distance_m'] if bx is None else bx
    bz=robot_cfg.get('pelvis_height_m',foot_height+robot_cfg['floor_clearance_m']); yaw=robot_cfg['base_yaw_rad']
    pelvis.set('pos',f'{bx} {robot_cfg["base_y_m"]} {bz}'); pelvis.set('quat',f'{math.cos(yaw/2)} 0 0 {math.sin(yaw/2)}')
    scene=ET.fromstring(create_xml(cloth_cfg)); scene.insert(0,ET.Element('compiler',angle='radian',fusestatic='false')); world=scene.find('worldbody')
    if not include_cloth:
        for flex in list(world.findall('flexcomp')): world.remove(flex)
    world.append(pelvis)
    asset=robot.find('asset')
    if asset is not None:
        scene_asset=scene.find('asset')
        if scene_asset is None: scene.insert(2,asset)
        else: scene_asset.extend(list(asset))
    # Match explicit SRDF exclusions where both bodies still exist.
    known={b.get('name') for b in pelvis.iter('body')}
    pairs=set()
    contact=ET.SubElement(scene,'contact')
    for node in ET.parse(srdf).getroot().findall('disable_collisions'):
        a,b=node.get('link1'),node.get('link2')
        if a in known and b in known and a!=b:
            pair=tuple(sorted((a,b)))
            if pair not in pairs: ET.SubElement(contact,'exclude',body1=a,body2=b); pairs.add(pair)
    if scene_editor is not None: scene_editor(scene)
    model=mujoco.MjModel.from_xml_string(ET.tostring(scene,encoding='unicode'),assets)
    data=mujoco.MjData(model); qa,_,js=joint_indices(model)
    if not np.all(model.jnt_limited[js]) or not np.all(np.isfinite(model.jnt_range[js])) or np.any(model.jnt_range[js,0] >= model.jnt_range[js,1]):
        raise ValueError('Every arm joint must have finite valid position limits')
    extra=[model.joint(i).name for i in range(model.njnt) if model.joint(i).name not in extra_joints and model.joint(i).name not in ARM_NAMES and not (include_waist and model.joint(i).name in WAIST_NAMES) and not (include_hands and (model.joint(i).name or '').startswith(('L_','R_'))) and not (include_cloth and (model.body(model.jnt_bodyid[i]).name or '').startswith('cloth_'))]
    if extra: raise RuntimeError(f'Unexpected non-arm joints: {extra}')
    if include_waist:
        for name in WAIST_NAMES:
            j=model.joint(name).id
            if not model.jnt_limited[j] or not np.isfinite(model.jnt_range[j]).all() or model.jnt_range[j,0]>=model.jnt_range[j,1]: raise ValueError('Invalid waist limits: '+name)
    for name,value in robot_cfg['initial_arm_positions'].items():
        j=model.joint(name).id
        if not model.jnt_range[j,0]<=value<=model.jnt_range[j,1]: raise ValueError('Initial joint outside limits: '+name)
        data.qpos[model.jnt_qposadr[j]]=value
    mujoco.mj_forward(model,data)
    return model,data,{'pelvis_position_m':[float(bx),float(robot_cfg['base_y_m']),float(bz)],'pelvis_yaw_rad':yaw,
                       'foot_collision_bottom_m':float(bz-foot_height),'srdf_exclusions':len(pairs),
                       'scene_has_unattached_cloth':include_cloth,'urdf':str(Path(config['model']['description_dir'])/config['model']['urdf_name'])}


def waypoint_report(config,model,data):
    path=Path(__file__).resolve().parent/'config/near_edge_candidate.yaml'
    waypoints=yaml.safe_load(path.read_text())['waypoints']; q=data.qpos.copy(); results=[]
    init=positions(data)
    # Original initial grip and each previously recorded goal, ordered.
    for item in [{'name':'original_initial','x':-.73,'z':1.10}]+waypoints:
        target=np.array([[item['x'],.30,item['z']],[item['x'],-.30,item['z']]])
        result,qnext=solve(model,q,target,config['ik'])
        result.update(name=item['name'],target_xyz_m=target.tolist(),target_separation_m=.6)
        if qnext is not None: q=qnext
        results.append(result)
    return {'initial_hands_xyz_m':init.tolist(),'initial_contacts':collisions(model,data,config['ik']['collision_margin_m']),
            'waypoints':results,'ik_success_count':sum(r['success'] for r in results),'ik_total':len(results),
            'limitations':'position-only; 31 sampled joint states; collision shapes from URDF and exclusions from SRDF; no motion, wrist orientation, dynamics, or cloth grasp verified'}



def multistart_report(config,model,data,trials,seed):
    """Independent random IK seeds; not a path from the configured initial state."""
    rng=np.random.default_rng(seed); qa,_,joints=joint_indices(model)
    limits=model.jnt_range[joints]; results=[]
    for name,x,z in [('original_initial',-.73,1.10),('draw_across_table',.15,.90),('release_position',.21,.90)]:
        attempts=0; skipped=0; solution=None; seed_joints=None; reasons={}
        for _ in range(trials):
            q=data.qpos.copy();q[qa]=rng.uniform(limits[:,0]*.5,limits[:,1]*.5)
            probe=mujoco.MjData(model);probe.qpos[:]=q;mujoco.mj_forward(model,probe)
            if collisions(model,probe,config['ik']['collision_margin_m']): skipped+=1;continue
            attempts+=1; result,qnext=solve(model,q,[[x,.30,z],[x,-.30,z]],config['ik'])
            reason=result['reason'];reasons[reason]=reasons.get(reason,0)+1
            if result['success']:
                solution=result;seed_joints=dict(zip(ARM_NAMES,q[qa].tolist()));break
        results.append({'name':name,'target_xyz_m':[[x,.30,z],[x,-.30,z]],'attempted':attempts,
                        'seeds_skipped_for_collision':skipped,'reasons':reasons,
                        'solution':solution,'seed_joint_positions':seed_joints})
    return {'seed':seed,'maximum_trials_per_target':trials,'results':results,
            'warning':'Each random seed is independent. No path from configured initial state has been checked.'}

def show(model,data,config,cloth):
    """Interactive kinematic preview. Returns updated settings when a rebuild is requested."""
    from mujoco import viewer
    from simulate_cloth import validate as validate_cloth
    events=queue.SimpleQueue(); v=viewer.launch_passive(model,data,key_callback=events.put)
    initial_qpos=data.qpos.copy(); targets=positions(data); desired=targets.copy(); paused=False; out=[]
    mode=0; mode_names=('both','left','right'); active_modes=((0,1),(0,),(1,))
    initial_contacts=collisions(model,data,config['ik']['collision_margin_m'])
    status='initial collision' if initial_contacts else 'initial'; last_info={'contacts':initial_contacts}
    contact_text=', '.join('/'.join(c['bodies']) for c in initial_contacts[:3]) or 'none'
    print('KINEMATIC ONLY: W/S X; E/D Z; A/F separation; H both/left/right; Z/C base X; 1/2 height; 3/4 depth; 5/6 width; P pause; R reset; K save',flush=True)
    try:
        while v.is_running():
            while not events.empty():
                k=events.get()
                if k==ord('P'): paused=not paused
                elif k==ord('H'): mode=(mode+1)%3
                elif k==ord('R'):
                    mujoco.mj_resetData(model,data); data.qpos[:]=initial_qpos; mujoco.mj_forward(model,data)
                    targets=positions(data); desired=targets.copy(); out=[]
                    initial_contacts=collisions(model,data,config['ik']['collision_margin_m']); last_info={'contacts':initial_contacts}
                    status='reset collision' if initial_contacts else 'reset'
                    contact_text=', '.join('/'.join(c['bodies']) for c in initial_contacts[:3]) or 'none'
                elif k==ord('K'):
                    folder=Path('simulation/results/g1_manual');folder.mkdir(parents=True,exist_ok=True)
                    path=folder/f'kinematic_{time.time_ns()}.json'
                    current={name:float(data.qpos[model.jnt_qposadr[model.joint(name).id]]) for name in ARM_NAMES}
                    saved={'mode':'kinematic_only','robot_config':config,'cloth_config':cloth,'status':status,
                           'collisions':last_info.get('contacts',[]),'joint_positions':current,
                           'target_xyz_m':desired.tolist(),'actual_xyz_m':positions(data).tolist(),'samples':out}
                    path.write_text(json.dumps(saved,indent=2)+'\n');print('Saved',path,flush=True)
                elif k==ord('X'): print('No cloth grasp is attached; release is unavailable',flush=True)
                elif not paused and k in tuple(map(ord,'ZC123456')):
                    next_cfg=copy.deepcopy(config);next_cloth=copy.deepcopy(cloth);delta=.02
                    if k in (ord('Z'),ord('C')):
                        body=data.xpos[model.body('pelvis').id,0]
                        next_cfg['robot']['base_x_m']=float(body+(-delta if k==ord('Z') else delta))
                    else:
                        key={ord('1'):'height',ord('2'):'height',ord('3'):'depth',ord('4'):'depth',ord('5'):'width',ord('6'):'width'}[k]
                        next_cloth['table'][key]+=delta if k in (ord('2'),ord('4'),ord('6')) else -delta
                    try: validate_cloth(next_cloth)
                    except ValueError as exc: status='rebuild rejected: '+str(exc);print(status,flush=True);continue
                    next_cfg['robot']['initial_arm_positions']={name:float(data.qpos[model.jnt_qposadr[model.joint(name).id]]) for name in ARM_NAMES}
                    print('Rebuilding model with edited base/table; uncalibrated simulation values',flush=True)
                    return next_cfg,next_cloth
                elif not paused and k in tuple(map(ord,'WSEDAF')):
                    candidate=targets.copy();delta=.02;active=active_modes[mode]
                    if k==ord('W'): candidate[list(active),0]+=delta
                    if k==ord('S'): candidate[list(active),0]-=delta
                    if k==ord('E'): candidate[list(active),2]+=delta
                    if k==ord('D'): candidate[list(active),2]-=delta
                    if k==ord('A'):
                        for side in active: candidate[side,1]+=delta if side==0 else -delta
                    if k==ord('F'):
                        for side in active: candidate[side,1]+=-delta if side==0 else delta
                    desired=candidate.copy()
                    result,qnext=solve_configured(model,data.qpos.copy(),candidate,config['ik'],active=active)
                    last_info=result;contact_text=', '.join('/'.join(c['bodies']) for c in result['contacts'][:3]) or 'none'
                    if qnext is None:
                        status='IK FAILED: '+result['reason'];print(status,result['errors_m'],contact_text,flush=True)
                    else:
                        data.qpos[:]=qnext;mujoco.mj_forward(model,data);targets=candidate;status='IK OK'
                        out.append({'time_wall_s':time.time(),'target':targets.tolist(),'actual':positions(data).tolist(),'joints':result['joint_positions']})
                        print(status,'errors',result['errors_m'],flush=True)
            with v.lock():
                scn=v.user_scn;scn.ngeom=0
                for xyz,color in [(desired[0],[1,0,0,1]),(desired[1],[1,0,0,1]),(positions(data)[0],[0,1,0,1]),(positions(data)[1],[0,1,0,1])]:
                    geom=scn.geoms[scn.ngeom];scn.ngeom+=1
                    mujoco.mjv_initGeom(geom,mujoco.mjtGeom.mjGEOM_SPHERE,np.array([.015,0,0]),xyz,np.eye(3).ravel(),np.array(color,dtype=np.float32))
            table=cloth['table'];x=float(data.xpos[model.body('pelvis').id,0])
            v.set_texts((None,None,'G1 / IK\nCollisions\nBase X / table H D W\nControls',
                         f'{mode_names[mode]} | {status}'+(' PAUSED' if paused else '')+f'\n{contact_text}\n{x:.2f} / {table["height"]:.2f} {table["depth"]:.2f} {table["width"]:.2f}\nred target / green actual; kinematic only'))
            v.sync();time.sleep(.03)
    finally: v.close()
    return None


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',default='simulation/config/g1_cloth_simulation.yaml');p.add_argument('--headless',action='store_true');p.add_argument('--scene',choices=['cloth','arms'],default='arms');p.add_argument('--waypoints',action='store_true');p.add_argument('--multistart',type=int,default=0);p.add_argument('--seed',type=int,default=42);p.add_argument('--output',default='simulation/results/g1_reachability.json');a=p.parse_args()
    config,cloth=parse_inputs(a.config);model,data,info=build_scene(config,cloth,include_cloth=a.scene=='cloth')
    if a.multistart<0 or a.multistart>100: p.error('--multistart must be in [0,100]')
    if a.multistart and not a.waypoints: p.error('--multistart requires --waypoints')
    if a.waypoints and a.scene!='arms': p.error('--waypoints requires --scene arms')
    info['initial_contacts']=collisions(model,data,config['ik']['collision_margin_m'])
    info['all_initial_contacts']=[{'geom1': model.geom(int(c.geom1)).name if c.geom1 >= 0 else 'flex',
                                   'geom2': model.geom(int(c.geom2)).name if c.geom2 >= 0 else 'flex',
                                   'distance_m': float(c.dist)} for c in data.contact[:data.ncon]]
    print(json.dumps(info,indent=2),flush=True)
    if a.waypoints:
        report=waypoint_report(config,model,data);report['scene']=info
        if a.multistart: report['independent_multistart']=multistart_report(config,model,data,a.multistart,a.seed)
        out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
    if not a.headless:
        while True:
            updated=show(model,data,config,cloth)
            if updated is None: break
            config,cloth=updated
            model,data,info=build_scene(config,cloth,include_cloth=a.scene=='cloth')
            print(json.dumps(info,indent=2),flush=True)

if __name__=='__main__':
    try: main()
    except (OSError,ValueError,RuntimeError,yaml.YAMLError) as exc: print(f'ERROR: {exc}',file=sys.stderr);sys.exit(1)
    except KeyboardInterrupt: print('Stopped.',file=sys.stderr);sys.exit(130)
