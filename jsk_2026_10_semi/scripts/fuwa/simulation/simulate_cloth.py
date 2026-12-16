#!/usr/bin/env python3
"""MuJoCo-only deformable cloth prototype. No ROS or robot control."""
import argparse
import json
import math
import queue
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml
from evaluate_cloth import evaluate


def load_config(path):
    with open(path, encoding='utf-8') as f: cfg = yaml.safe_load(f)
    validate(cfg)
    return cfg


def validate(cfg):
    if not isinstance(cfg, dict): raise ValueError('Configuration must be a mapping')
    for section in ('table', 'cloth', 'motion', 'simulation'):
        if not isinstance(cfg.get(section), dict): raise ValueError(f'Missing {section}')
    t,c,m,s = (cfg[k] for k in ('table','cloth','motion','simulation'))
    for obj, keys in [(t,['width','depth','height','thickness','friction']),
                      (c,['width','length','mass','radius','young','thickness','damping','friction']),
                      (m,['initial_height','lift_height','hand_separation','lower_height','pull_height','pull_distance','pull_speed','release_height','lift_time','stretch_time','reach_time','lower_time','release_time','settle_time','initialize_min_time','initialize_max_time','stable_speed']),
                      (s,['timestep','max_stretch_ratio','stretch_warning_ratio'])]:
        for k in keys:
            v=obj.get(k)
            if type(v) not in (float,int) or not math.isfinite(v) or v<=0: raise ValueError(f'{k}: must be positive and finite')
    for k in ('far_edge_overhang','release_offset'):
        if type(m.get(k)) not in (int,float) or not math.isfinite(m[k]): raise ValueError(f'{k}: must be finite')
    if not isinstance(t.get('position'),list) or len(t['position'])!=2 or any(type(v) not in (int,float) or not math.isfinite(v) for v in t['position']): raise ValueError('table.position must be finite XY')
    if any(type(c.get(k)) is not int or not 3<=c[k]<=31 for k in ('grid_x','grid_y')): raise ValueError('grid sizes must be integers in [3,31]')
    if not 0 <= c.get('poisson',-1) < .5: raise ValueError('poisson must be in [0,0.5)')
    if c.get('selfcollide') not in ('auto','none','narrow','bvh','sap'): raise ValueError('invalid selfcollide')
    if m['hand_separation'] > c['width']*1.05: raise ValueError('hand separation exceeds cloth natural width by over 5%')
    if m['initialize_min_time'] > m['initialize_max_time']: raise ValueError('invalid initialization times')
    for key in ('front_width', 'rear_width'):
        if key in t and (type(t[key]) not in (int,float) or not math.isfinite(t[key]) or t[key]<=0): raise ValueError('invalid table '+key)
    if ('front_width' in t) != ('rear_width' in t): raise ValueError('both trapezoid widths required')
    if t['thickness'] >= t['height']: raise ValueError('invalid table thickness')
    if s['timestep'] > .005 or not 1 < s['stretch_warning_ratio'] <= s['max_stretch_ratio']: raise ValueError('invalid timestep or stretch threshold')


def create_xml(cfg, attachments=None):
    t,c,m,s=(cfg[k] for k in ('table','cloth','motion','simulation'))
    root=ET.Element('mujoco',model='tablecloth')
    ET.SubElement(root,'option',timestep=str(s['timestep']),gravity='0 0 -9.81',integrator='implicitfast')
    ET.SubElement(root,'size',memory='100M')
    default=ET.SubElement(root,'default')
    ET.SubElement(default,'joint',damping='0.01')
    if 'front_width' in t:
        asset=ET.SubElement(root,'asset')
        d=t['depth']/2; f=t['front_width']/2; r=t['rear_width']/2; h=t['thickness']/2
        vertices=[(x,y,z) for z in (-h,h) for x,width in ((-d,f),(d,r)) for y in (-width,width)]
        ET.SubElement(asset,'mesh',name='table_mesh',vertex=' '.join(str(v) for point in vertices for v in point))
    w=ET.SubElement(root,'worldbody')
    ET.SubElement(w,'light',pos='0 0 3',dir='0 0 -1')
    ET.SubElement(w,'geom',name='floor',type='plane',size='3 3 .1',friction='0.7 0.005 0.0001',rgba='.4 .4 .4 1')
    tx,ty=t['position']; top=t['height']
    shape={'type':'mesh','mesh':'table_mesh'} if 'front_width' in t else {'type':'box','size':f'{t["depth"]/2} {t["width"]/2} {t["thickness"]/2}'}
    ET.SubElement(w,'geom',name='table',pos=f'{tx} {ty} {top-t["thickness"]/2}',friction=f'{t["friction"]} .005 .0001',rgba='.55 .38 .2 1',**shape)
    # The x-negative edge is held; grid x axis is depth, y is cloth width.
    center_x=tx-t['depth']/2-c['length']/2-.03
    z=top+m['initial_height']
    flex=ET.SubElement(w,'flexcomp',name='cloth',type='grid',count=f'{c["grid_x"]} {c["grid_y"]} 1',spacing=f'{c["length"]/(c["grid_x"]-1)} {c["width"]/(c["grid_y"]-1)} .1',pos=f'{center_x} {ty} {z}',mass=str(c['mass']),radius=str(c['radius']),dim='2',rgba='.2 .55 .9 1')
    ET.SubElement(flex,'contact',selfcollide=c['selfcollide'],friction=f'{c["friction"]} .005 .0001',solref='.01 1')
    ET.SubElement(flex,'elasticity',young=str(c['young']),poisson=str(c['poisson']),thickness=str(c['thickness']),damping=str(c['damping']),elastic2d='both')
    if attachments:
        eq=ET.SubElement(root,'equality')
        for side,body,xyz in attachments:
            hand=ET.SubElement(w,'body',name=side,mocap='true',pos=' '.join(map(str,xyz)))
            ET.SubElement(hand,'geom',type='sphere',size='.018',contype='0',conaffinity='0',rgba='1 .2 .1 1')
            ET.SubElement(eq,'connect',name='grip_'+side,body1=body,body2=side,anchor='0 0 0',solref='.01 1')
    return ET.tostring(root,encoding='unicode')


def build(cfg):
    # Discover corners and generated body names from the compiled model, not grid indexing.
    model=mujoco.MjModel.from_xml_string(create_xml(cfg)); data=mujoco.MjData(model); mujoco.mj_forward(model,data)
    verts=data.flexvert_xpos.copy(); left_x=np.min(verts[:,0]); edge=np.flatnonzero(np.isclose(verts[:,0],left_x))
    indices=[int(edge[np.argmax(verts[edge,1])]),int(edge[np.argmin(verts[edge,1])])]
    attachments=[]
    for side,i in zip(('left','right'),indices):
        body_id=int(model.flex_vertbodyid[i]); name=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_BODY,body_id)
        if not name or body_id==0: raise RuntimeError('Cannot identify dynamic corner body')
        attachments.append((side,name,verts[i].tolist()))
    model=mujoco.MjModel.from_xml_string(create_xml(cfg,attachments)); data=mujoco.MjData(model); mujoco.mj_forward(model,data)
    for side,body,xyz in attachments:
        bid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,body)
        if not np.allclose(data.xpos[bid],xyz): raise RuntimeError('Corner changed after compilation')
    return model,data,attachments


def motion_stages(cfg, initial):
    t=cfg['table']; m=cfg['motion']; tx,ty=t['position']; top=t['height']
    lift=initial.copy(); lift[:,2]+=m['lift_height']
    stretch=lift.copy(); stretch[:,1]=[ty+m['hand_separation']/2,ty-m['hand_separation']/2]
    reach=stretch.copy(); reach[:,0]=tx+t['depth']/2+m['far_edge_overhang']
    lower=reach.copy(); lower[:,2]=top+m['lower_height']
    pull=lower.copy(); pull[:,0]-=m['pull_distance']; pull[:,2]=top+m['pull_height']
    release=pull.copy(); release[:,0]+=m['release_offset']; release[:,2]=top+m['release_height']
    stages=[('lift',lift,m['lift_time']),('stretch',stretch,m['stretch_time']),('reach',reach,m['reach_time']),('lower',lower,m['lower_time']),('pull',pull,m['pull_distance']/m['pull_speed']),('release',release,m['release_time'])]
    return stages


class ResetRequested(Exception):
    pass


def run(cfg, headless=True, output=None, quiet=False):
    validate(cfg); model,data,attachments=build(cfg); mujoco.mj_forward(model,data)
    c,t,m,s=(cfg[k] for k in ('cloth','table','motion','simulation'))
    rest=data.flexvert_xpos.copy(); triangles=model.flex_elem.reshape(-1,3).copy()
    edges=np.unique(np.sort(np.concatenate((triangles[:,[0,1]],triangles[:,[1,2]],triangles[:,[2,0]])),axis=1),axis=0)
    lengths=np.linalg.norm(rest[edges[:,0]]-rest[edges[:,1]],axis=1)
    mids=[model.body_mocapid[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,side)] for side in ('left','right')]
    eqids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_EQUALITY,'grip_'+side) for side in ('left','right')]
    initial=data.mocap_pos[mids].copy()
    stages=motion_stages(cfg,initial)
    viewer=None; controls=queue.SimpleQueue(); paused=False; stage_name='INITIALIZE'
    if not headless:
        from mujoco import viewer as mj_viewer
        from cloth_visualization import Decorations
        decorations=Decorations(model,data,[initial]+[x[1] for x in stages])
        viewer=mj_viewer.launch_passive(model,data,key_callback=controls.put)
    corner_bids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,a[1]) for a in attachments]
    max_grip_error=0.; min_contact_distance=0.; release_z=None
    max_ratio=1.; floor_contact=False; table_contact=False; records=[]; started=time.monotonic(); abnormal=None; phases=[]; previous_time=0.
    def step():
        nonlocal max_ratio,floor_contact,table_contact,previous_time,max_grip_error,min_contact_distance,paused
        if viewer:
            while True:
                while not controls.empty():
                    key=controls.get()
                    if key==ord('P'): paused=not paused
                    elif key==ord('R'): raise ResetRequested()
                if not viewer.is_running(): raise RuntimeError('Viewer closed before completion')
                if not paused: break
                with viewer.lock(): decorations.update(viewer,data,data.mocap_pos[mids],stage_name+' (PAUSED)')
                decorations.text(viewer,stage_name+' (PAUSED)'); viewer.sync(); time.sleep(.03)
        mujoco.mj_step(model,data)
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all() or data.time<=previous_time: raise RuntimeError('Non-finite or reset simulation state')
        previous_time=data.time
        verts=data.flexvert_xpos
        ratio=float(np.max(np.linalg.norm(verts[edges[:,0]]-verts[edges[:,1]],axis=1)/lengths))
        max_ratio=max(max_ratio,ratio)
        if ratio>s['max_stretch_ratio']: raise RuntimeError(f'Excessive edge stretch: {ratio:.3f}')
        if data.eq_active[eqids].any():
            max_grip_error=max(max_grip_error,float(np.max(np.linalg.norm(data.xpos[corner_bids]-data.mocap_pos[mids],axis=1))))
        for contact in data.contact[:data.ncon]:
            min_contact_distance=min(min_contact_distance,float(contact.dist))
            ids=(contact.geom1,contact.geom2)
            floor_contact |= model.geom('floor').id in ids and -1 in ids
            table_contact |= model.geom('table').id in ids and -1 in ids
        if viewer:
            if not viewer.is_running(): raise RuntimeError('Viewer closed before completion')
            if int(data.time / model.opt.timestep) % 20 == 0:
                with viewer.lock(): decorations.update(viewer,data,data.mocap_pos[mids],stage_name)
                decorations.text(viewer,stage_name); viewer.sync()
    def mark(name):
        nonlocal stage_name
        stage_name=name.upper()
        phases.append(name)
        if not quiet: print(f'{data.time:.2f}s {name.upper()}',flush=True)
    try:
        mark('initialize')
        # Require continuously low qvel for 0.25 s, after the minimum settling time.
        stable=0
        while data.time<m['initialize_max_time']:
            step(); stable=stable+1 if np.max(np.abs(data.qvel))<m['stable_speed'] else 0
            if data.time>=m['initialize_min_time'] and stable*model.opt.timestep>=.25: break
        else: raise RuntimeError('Initial cloth did not settle before timeout')
        for name,target,duration in stages:
            mark(name); start=data.mocap_pos[mids].copy(); count=max(1,math.ceil(duration/model.opt.timestep))
            for i in range(1,count+1):
                u=i/count; smooth=u*u*(3-2*u); data.mocap_pos[mids]=start+(target-start)*smooth
                step()
                if i==1 or i==count or i%50==0:
                    records.append({'stage':name,'time':float(data.time),'left':data.mocap_pos[mids[0]].tolist(),'right':data.mocap_pos[mids[1]].tolist()})
        release_z=data.xpos[corner_bids,2].copy()
        data.eq_active[eqids]=0
        mark('settle')
        for _ in range(math.ceil(m['settle_time']/model.opt.timestep)): step()
    except (RuntimeError,ValueError) as exc:
        abnormal=str(exc)
    finally:
        if viewer: viewer.close()
    verts=data.flexvert_xpos.copy()
    if np.isfinite(verts).all():
        metrics=evaluate(verts,triangles,t,c['radius'])
    else:
        abnormal = abnormal or 'Non-finite vertex positions'
        metrics={'coverage_fraction':None,'center_offset_xy_m':None,'min_vertex_z_m':None}
    metrics.update(max_edge_ratio=max_ratio, floor_contact=floor_contact, table_contact=table_contact,
                   abnormal=abnormal, completed=abnormal is None,
                   stretch_warning=max_ratio > s['stretch_warning_ratio'], phases=phases,
                   max_grip_error_m=max_grip_error, min_contact_distance_m=min_contact_distance,
                   released=release_z is not None,
                   released_corner_z_change_m=(data.xpos[corner_bids,2]-release_z).tolist() if release_z is not None else None,
                   simulation_time=float(data.time),wall_seconds=time.monotonic()-started,
                   mujoco_version=mujoco.__version__)
    if output:
        out=Path(output); out.mkdir(parents=True,exist_ok=True)
        (out/'metrics.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
        (out/'trajectory.json').write_text(json.dumps({'frame_id':'mujoco_world','units':'m','samples':records},indent=2)+'\n')
        np.savez_compressed(out/'final_state.npz',qpos=data.qpos,qvel=data.qvel,vertices=verts,triangles=triangles)
        (out/'config.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False))
    return metrics


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--config',required=True); p.add_argument('--headless',action='store_true'); p.add_argument('--output',default='simulation/results/run'); p.add_argument('--motion',choices=['original','near-edge'],default='original'); a=p.parse_args()
    cfg=load_config(a.config)
    if a.motion=='near-edge':
        from waypoint_trajectory import generate
        from analyze_recording import evaluate_record
        from manual_cloth import replay
        plan=yaml.safe_load((Path(__file__).resolve().parent/'config/near_edge_candidate.yaml').read_text())
        record,waypoints=generate(cfg,plan)
        if not a.headless:
            print('Showing near-edge replay; evaluation follows when the viewer finishes.',flush=True)
            replay(record,headless=False)
        print('Evaluating near-edge trajectory...',flush=True)
        metrics,vertices,triangles=evaluate_record(record)
        output=Path(a.output); output.mkdir(parents=True,exist_ok=True)
        (output/'metrics.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
        (output/'trajectory.json').write_text(json.dumps(record,allow_nan=False)+'\n')
        (output/'waypoints.json').write_text(json.dumps(waypoints,indent=2)+'\n')
        np.savez_compressed(output/'final_state.npz',vertices=vertices,triangles=triangles)
        print(json.dumps(metrics,indent=2)); return 0
    while True:
        try: metrics=run(cfg,headless=a.headless,output=a.output)
        except ResetRequested:
            print('Resetting to initial state',flush=True)
            continue
        print(json.dumps(metrics,indent=2)); return 0 if metrics['completed'] else 1
if __name__=='__main__':
    try: sys.exit(main())
    except KeyboardInterrupt: print('Interrupted; simulation stopped.',file=sys.stderr); sys.exit(130)
    except (OSError,ValueError,RuntimeError,yaml.YAMLError) as exc: print(f'ERROR: {exc}',file=sys.stderr); sys.exit(1)
