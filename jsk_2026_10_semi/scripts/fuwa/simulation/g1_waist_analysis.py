#!/usr/bin/env python3
"""Fixed-pelvis wrist workspace exploration, no hardware interface."""
import argparse
import copy
import csv
import json
from pathlib import Path
import time
import numpy as np
import mujoco
import yaml
from g1_ik import ARM_NAMES, WAIST_NAMES, solve_wrist
from simulate_g1_cloth import parse_inputs, build_scene

MODES=('arm_only','arm_with_waist_pitch','arm_with_waist')
SIDES=('left','right')


def world_target(data, xyz):
    pelvis=data.body('pelvis')
    return pelvis.xpos + pelvis.xmat.reshape(3,3) @ np.asarray(xyz)


def orientation_matrix(q):
    q=np.asarray(q,dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q)<1e-8: raise ValueError('Invalid xyzw quaternion')
    q=q/np.linalg.norm(q); mat=np.zeros(9);mujoco.mju_quat2Mat(mat,q[[3,0,1,2]])
    return mat.reshape(3,3)


def seeds(model, initial, active, mode, count, seed):
    rng=np.random.default_rng(seed); out=[initial.copy()]
    waist=() if mode=='arm_only' else (WAIST_NAMES[2],) if mode=='arm_with_waist_pitch' else WAIST_NAMES
    names=[n for i in active for n in ARM_NAMES[7*i:7*i+7]]+list(waist)
    js=np.array([model.joint(n).id for n in names]); qa=model.jnt_qposadr[js]; limits=model.jnt_range[js]
    for _ in range(count-1):
        q=initial.copy();q[qa]=rng.uniform(limits[:,0],limits[:,1]);out.append(q)
    return out


def evaluate(model,data,cfg,xyz,active,mode,orientation, count,seed):
    target=np.array([data.site(s+'_wrist').xpos.copy() for s in SIDES]);
    for i in active: target[i]=world_target(data,xyz[i])
    ori=None
    if orientation is not None:
        ori=np.array([data.site(s+'_wrist').xmat.reshape(3,3).copy() for s in SIDES]); R=data.body('pelvis').xmat.reshape(3,3)
        for i in active: ori[i]=R @ orientation[i]
    attempts=[];initial=data.qpos.copy()
    for q in seeds(model,initial,active,mode,count,seed):
        info,solution=solve_wrist(model,initial,q,target,cfg['ik'],active,mode,ori)
        attempts.append(info)
        if solution is not None: break
    good=next((a for a in attempts if a['success']),None)
    best=good or min(attempts,key=lambda a:max(a['errors_m'][i] for i in active)+(0.15*max(a['orientation_errors_rad'][i] for i in active) if a['orientation_errors_rad'] is not None else 0))
    return {'success':bool(good),'selected':best,'attempts':attempts,'target_world_m':target.tolist()}


def write_plots(rows,out):
    # Fixed-coordinate slices, plus an oblique 3D projection of successful samples.
    for side in SIDES:
      for task in ('position','pose'):
       for mode in MODES:
        pts=[r for r in rows if r['dataset']=='workspace' and r['side']==side and r['task']==task and r['mode']==mode]
        groups=[('xz_y'+str(y),[r for r in pts if r['xyz_pelvis_m'][1]==y], 'xz', f'Y={y:.2f} m') for y in sorted(set(r['xyz_pelvis_m'][1] for r in pts))]
        groups += [('xy_z'+str(z),[r for r in pts if r['xyz_pelvis_m'][2]==z], 'xy', f'Z={z:.2f} m') for z in sorted(set(r['xyz_pelvis_m'][2] for r in pts))]
        groups += [('3d',[r for r in pts if r['result']['success']],'3d','successful points')]
        for suffix,subset,projection,label in groups:
            def point(r):
                x,y,z=r['xyz_pelvis_m']
                return (90+500*(x-.1)/.6,430-300*(z+.1)/.45) if projection=='xz' else ((90+500*(x-.1)/.6,430-300*(y+.45)/.9) if projection=='xy' else (120+460*(x-.1)/.6+110*y,420-245*(z+.1)/.45+90*y))
            axes={'xz':'X: 0.10..0.70; Z: -0.10..0.35','xy':'X: 0.10..0.70; Y: -0.45..0.45','3d':'oblique projection: X right, Z up, Y diagonal'}[projection]
            svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="760" height="500"><rect width="100%" height="100%" fill="white"/><text x="40" y="30">{side} / {task} / {mode} / {label}</text><text x="40" y="55">pelvis frame [m]; {axes}</text><text x="40" y="75">green: found; grey: no solution found</text>']
            for r in subset:
                x,y=point(r);color='#138b4d' if r['result']['success'] else '#bbb'
                svg.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="6" fill="{color}"><title>{r["xyz_pelvis_m"]}</title></circle>')
            svg.append('</svg>');(out/f'{side}_{task}_{mode}_{suffix}.svg').write_text(''.join(svg))


def run(args):
    cfg,cloth=parse_inputs(args.config); ws=yaml.safe_load(Path(args.workspace).read_text())
    if args.distance is not None: ws['table_distance_m']=args.distance
    if ws['seed_count']<2 or ws['table_distance_m']<0: raise ValueError('Need at least two seeds and nonnegative distance')
    cfg['robot']['near_edge_distance_m']=ws['table_distance_m'];cfg['robot']['base_x_m']=None
    cfg['ik']['orientation_tolerance_rad']=ws['orientation_tolerance_rad'];cfg['ik']['orientation_weight_m_per_rad']=ws['orientation_weight_m_per_rad']
    model,data,scene=build_scene(cfg,cloth,False,include_waist=True)
    if not np.isclose(data.body('pelvis').xpos[2],.8): raise ValueError('pelvis height must be 0.80 m')
    R=orientation_matrix(ws['orientation_xyzw']); desired=np.stack([R,R]);rows=[]
    t=time.monotonic()
    for mode in MODES:
      for task in ('position','pose'):
       for x in np.arange(20,66,5)/100:
        xyz=[[float(x),.28,.05],[0.,0.,0.]]
        result=evaluate(model,data,cfg,xyz,(0,),mode,desired if task=='pose' else None,ws['seed_count'],ws['random_seed'])
        rows.append({'dataset':'moveit','side':'left','mode':mode,'task':task,'xyz_pelvis_m':xyz[0],'result':result})
       print('MoveIt condition:',mode,task,flush=True)
       for side_index,side in enumerate(SIDES):
        for x in ws['x_m']:
         for y0 in ws['left_y_m']:
          for z in ws['z_m']:
           xyz=[[0.,0.,0.],[0.,0.,0.]];xyz[side_index]=[x,y0 if side_index==0 else -y0,z]
           result=evaluate(model,data,cfg,xyz,(side_index,),mode,desired if task=='pose' else None,ws['seed_count'],ws['random_seed'])
           rows.append({'dataset':'workspace','side':side,'mode':mode,'task':task,'xyz_pelvis_m':xyz[side_index],'result':result})
        print('Workspace:',mode,task,side,flush=True)
    # True simultaneous solve; 0.56 m is wrist spacing, not calibrated cloth grasp spacing.
    for mode in MODES:
        for x in (.20,.35,.50):
            xyz=[[x,.28,.10],[x,-.28,.10]]
            result=evaluate(model,data,cfg,xyz,(0,1),mode,None,ws['seed_count'],ws['random_seed'])
            rows.append({'dataset':'simultaneous','side':'both','mode':mode,'task':'position','xyz_pelvis_m':xyz,'result':result})
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    report={'workspace':ws,'scene':scene,'elapsed_s':time.monotonic()-t,'rows':rows,'limitations':['wrist link origin, not calibrated grasp point','fixed pelvis and zero legs/waist/right arm initially','31 path samples, not continuous collision proof','independent points, no trajectory or dynamics','sparse multistart search; failure is not proof of unreachable']}
    (out/'results.json').write_text(json.dumps(report,indent=2)+'\n')
    with (out/'results.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['dataset','side','mode','task','xyz_pelvis_m','success','reason','position_errors_m','orientation_errors_rad','joint_positions','contacts','attempt_count'])
        for row in rows:
            r=row['result'];a=r['selected'];w.writerow([row['dataset'],row['side'],row['mode'],row['task'],json.dumps(row['xyz_pelvis_m']),r['success'],a['reason'],json.dumps(a['errors_m']),json.dumps(a['orientation_errors_rad']),json.dumps(a['joint_positions']),json.dumps(a['contacts']),len(r['attempts'])])
    write_plots(rows,out)
    print('Saved',out,'in',report['elapsed_s'],'seconds',flush=True)


def preview(args):
    from mujoco import viewer
    report=json.loads(Path(args.preview).read_text());rows=report['rows'];cfg,cloth=parse_inputs(args.config)
    cfg['robot']['near_edge_distance_m']=report['workspace']['table_distance_m'];cfg['robot']['base_x_m']=None
    model,data,_=build_scene(cfg,cloth,False,include_waist=True)
    matches=[r for r in rows if r['dataset']==args.dataset and r['side']==args.side and r['mode']==args.mode and r['task']==args.task and r['result']['success']]
    if not matches: raise ValueError('No successful matching result')
    row=max(matches,key=lambda r:r['xyz_pelvis_m'][0]);side=SIDES.index(args.side)
    initial=data.site(args.side+'_wrist').xpos.copy()
    for name,value in row['result']['selected']['joint_positions'].items():
        j=model.joint(name).id;data.qpos[model.jnt_qposadr[j]]=value
    mujoco.mj_forward(model,data);actual=data.site(args.side+'_wrist').xpos.copy();target=np.array(row['result']['target_world_m'][side]);print('blue initial, red target, green solved:',initial,target,actual,flush=True)
    with viewer.launch_passive(model,data) as v:
        while v.is_running():
            with v.lock():
                v.user_scn.ngeom=3
                for i,(xyz,color) in enumerate(((initial,[0,0,1,1]),(target,[1,0,0,1]),(actual,[0,1,0,1]))):
                    mujoco.mjv_initGeom(v.user_scn.geoms[i],mujoco.mjtGeom.mjGEOM_SPHERE,np.array([.018,0,0]),xyz,np.eye(3).flatten(),np.array(color,dtype=float))
            v.sync();time.sleep(.02)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',default='simulation/config/g1_measured.yaml');p.add_argument('--workspace',default='simulation/config/g1_waist_analysis.yaml');p.add_argument('--output',default='simulation/results/g1_waist_analysis');p.add_argument('--distance',type=float);p.add_argument('--preview');p.add_argument('--mode',choices=MODES,default='arm_only');p.add_argument('--side',choices=SIDES,default='left');p.add_argument('--task',choices=('position','pose'),default='position');p.add_argument('--dataset',choices=('moveit','workspace'),default='moveit');a=p.parse_args()
    if a.preview: preview(a)
    else: run(a)
if __name__=='__main__': main()
