#!/usr/bin/env python3
"""Sample fixed-base G1 reachability and waypoint continuity; simulation only."""
import argparse
import copy
import csv
import json
from pathlib import Path
import sys
import time
import numpy as np
import mujoco
import yaml
from simulate_g1_cloth import build_scene,parse_inputs
from g1_ik import solve_configured,positions,site_orientations,collisions,rotation_error


def config_workspace(path):
    with open(path,encoding='utf-8') as f: cfg=yaml.safe_load(f)
    if not isinstance(cfg,dict): raise ValueError('Invalid workspace config')
    for key in ('x_range_m','z_range_m'):
        r=cfg.get(key)
        if not isinstance(r,list) or len(r)!=2 or any(type(v) not in (int,float) or not np.isfinite(v) for v in r) or r[0]>=r[1]: raise ValueError('Invalid '+key)
    for key in ('x_samples','z_samples'):
        if type(cfg.get(key)) is not int or not 2<=cfg[key]<=100: raise ValueError('Invalid '+key)
    for key in ('hand_separation_m','orientation_tolerance_rad','orientation_weight_m_per_rad'):
        if type(cfg.get(key)) not in (int,float) or not np.isfinite(cfg[key]) or cfg[key]<=0: raise ValueError('Invalid '+key)
    center=cfg.get('hand_center_y_m',0.0)
    if type(center) not in (int,float) or not np.isfinite(center): raise ValueError('Invalid hand_center_y_m')
    dist=cfg.get('distances_m')
    if not isinstance(dist,list) or not dist or any(type(v) not in (int,float) or not np.isfinite(v) or v<0 for v in dist): raise ValueError('Invalid distances_m')
    for key in ('left_orientation_wxyz','right_orientation_wxyz'):
        q=cfg.get(key)
        if q is not None and (not isinstance(q,list) or len(q)!=4 or any(type(v) not in (int,float) or not np.isfinite(v) for v in q) or abs(np.linalg.norm(q)-1)>1e-4):
            raise ValueError('Invalid unit quaternion '+key)
    return cfg


def target_orientations(data,ws):
    reference=site_orientations(data)
    for i,side in enumerate(('left','right')):
        q=ws.get(side+'_orientation_wxyz')
        if q is not None:
            mat=np.zeros(9);mujoco.mju_quat2Mat(mat,np.array(q,dtype=float));reference[i]=mat.reshape(3,3)
    return reference


def targets(x,z,separation,cy=0.):
    return np.array([[x,cy+separation/2,z],[x,cy-separation/2,z]],dtype=float)


def evaluate_grid(model,data,cfg,ws,mode,group):
    settings=copy.deepcopy(cfg['ik']);settings['orientation_tolerance_rad']=ws['orientation_tolerance_rad'];settings['orientation_weight_m_per_rad']=ws['orientation_weight_m_per_rad']
    ref=target_orientations(data,ws) if mode=='pose' else None
    active={'left':(0,),'right':(1,),'both':(0,1)}[group]
    result=[]
    cy=ws.get('hand_center_y_m',0.0)
    for z in np.linspace(*ws['z_range_m'],ws['z_samples']):
        for x in np.linspace(*ws['x_range_m'],ws['x_samples']):
            goal=targets(x,z,ws['hand_separation_m'],cy)
            info,_=solve_configured(model,data.qpos.copy(),goal,settings,active=active,orientations=ref)
            result.append({'x':float(x),'z':float(z),**info})
    return result


def waypoint_comparison(cfg,cloth,ws,distance):
    cfg=copy.deepcopy(cfg);cfg['robot']['near_edge_distance_m']=float(distance);cfg['robot']['base_x_m']=None
    model,data,scene=build_scene(cfg,cloth,False)
    settings=copy.deepcopy(cfg['ik']);settings['orientation_tolerance_rad']=ws['orientation_tolerance_rad'];settings['orientation_weight_m_per_rad']=ws['orientation_weight_m_per_rad']
    initial=data.qpos.copy();contacts=collisions(model,data,0.0);reference=target_orientations(data,ws)
    waypoints=yaml.safe_load((Path(__file__).resolve().parent/'config/near_edge_candidate.yaml').read_text())['waypoints']
    goal_y=ws['hand_separation_m'];cy=ws.get('hand_center_y_m',0.0);out={}
    for mode in ('position','pose'):
        ref=reference if mode=='pose' else None
        # Independent success counts and a separately checked continuous chain. Failed chain stops.
        independent=[];chain=[];q=initial.copy();blocked=False
        for waypoint in waypoints:
            target=targets(waypoint['x'],waypoint['z'],goal_y,cy)
            r,qind=solve_configured(model,initial,target,settings,orientations=ref)
            if mode=='position' and qind is not None:
                probe=mujoco.MjData(model);probe.qpos[:]=qind;mujoco.mj_forward(model,probe)
                actual=site_orientations(probe)
                r['orientation_deviation_from_initial_rad']=[float(np.linalg.norm(rotation_error(reference[i],actual[i]))) for i in range(2)]
            independent.append({'name':waypoint['name'],'target_xyz_m':target.tolist(),**r})
            if not blocked:
                step,qnew=solve_configured(model,q,target,settings,orientations=ref)
                if mode=='position' and qnew is not None:
                    probe=mujoco.MjData(model);probe.qpos[:]=qnew;mujoco.mj_forward(model,probe)
                    actual=site_orientations(probe)
                    step['orientation_deviation_from_initial_rad']=[float(np.linalg.norm(rotation_error(reference[i],actual[i]))) for i in range(2)]
                chain.append({'name':waypoint['name'],**step})
                if qnew is None: blocked=True
                else: q=qnew
            else: chain.append({'name':waypoint['name'],'success':False,'reason':'not attempted after earlier failure','errors_m':None,'orientation_errors_rad':None,'contacts':[]})
        out[mode]={'independent':independent,'independent_success_count':sum(r['success'] for r in independent),
                   'continuous':chain,'continuous_all_success':all(r['success'] for r in chain)}
    return {'distance_m':distance,'pelvis_position_m':scene['pelvis_position_m'],'initial_contacts':contacts,'modes':out,
            'hand_separation_m':ws['hand_separation_m'],'reference_orientation':'initial palm orientation unless explicitly set in workspace config','orientation_target_matrices':reference.tolist(),
            'note':'continuous is a chain of 31-point joint-interpolated checks, not a time-parameterized trajectory or proof of full path safety'}



def alternative_report(cfg,cloth,ws,plan):
    if not isinstance(plan,dict) or plan.get('mode') not in ('position','pose'):
        raise ValueError('Alternative plan requires position or pose mode')
    for key in ('base_distance_m','hand_separation_m'):
        if type(plan.get(key)) not in (int,float) or not np.isfinite(plan[key]) or plan[key]<=0:
            raise ValueError('Invalid alternative plan '+key)
    cy=plan.get('hand_center_y_m',0.0)
    if type(cy) not in (int,float) or not np.isfinite(cy): raise ValueError('Invalid alternative hand_center_y_m')
    waypoints=plan.get('waypoints')
    if not isinstance(waypoints,list) or not waypoints: raise ValueError('Missing alternative waypoints')
    for item in waypoints:
        if not isinstance(item,dict) or not isinstance(item.get('name'),str): raise ValueError('Invalid waypoint name')
        for key in ('x','z'):
            if type(item.get(key)) not in (int,float) or not np.isfinite(item[key]): raise ValueError('Invalid waypoint '+key)
    cfg=copy.deepcopy(cfg);cfg['robot']['base_x_m']=None;cfg['robot']['near_edge_distance_m']=float(plan['base_distance_m'])
    model,data,scene=build_scene(cfg,cloth,False)
    settings=copy.deepcopy(cfg['ik']);settings['orientation_tolerance_rad']=ws['orientation_tolerance_rad'];settings['orientation_weight_m_per_rad']=ws['orientation_weight_m_per_rad']
    reference=target_orientations(data,ws);q=data.qpos.copy();entries=[];failed=False
    for item in waypoints:
        goal=targets(item['x'],item['z'],plan['hand_separation_m'],cy)
        if failed:
            entries.append({'name':item['name'],'success':False,'reason':'not attempted after previous failure'});continue
        result,qnext=solve_configured(model,q,goal,settings,orientations=reference if plan['mode']=='pose' else None)
        entries.append({'name':item['name'],'target_xyz_m':goal.tolist(),**result})
        if qnext is None: failed=True
        else:q=qnext
    return {'plan':plan,'scene':scene,'initial_contacts':collisions(model,data,0.0),'steps':entries,
            'all_success':not failed,'orientation_target':'initial palm orientation unless explicitly set in workspace config',
            'limitations':['31-sample joint interpolation only','not a continuous collision guarantee','no cloth, grasp physics, timing or controller','pelvis collision geometry absent']}

def plot_grid(points,ws,cloth,path,title,waypoints):
    t=cloth['table']; tx,ty=t['position']; xmin,xmax=ws['x_range_m'];zmin,zmax=ws['z_range_m']
    xmin=min(xmin,min(w['x'] for w in waypoints)-.02);xmax=max(xmax,max(w['x'] for w in waypoints)+.02)
    zmin=min(zmin,min(w['z'] for w in waypoints)-.02);zmax=max(zmax,max(w['z'] for w in waypoints)+.02)
    def xy(x,z):return 70+(x-xmin)/(xmax-xmin)*680,500-(z-zmin)/(zmax-zmin)*400
    svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="850" height="590"><rect width="100%" height="100%" fill="white"/><text x="15" y="24" font-size="15">{title}</text><rect x="70" y="100" width="680" height="400" fill="none" stroke="black"/>']
    x0,z0=xy(tx-t['depth']/2,t['height']);x1,z1=xy(tx+t['depth']/2,t['height']-t['thickness'])
    svg.append(f'<rect x="{x0:.1f}" y="{z0:.1f}" width="{x1-x0:.1f}" height="{z1-z0:.1f}" fill="#aa805c"/>')
    for r in points:
        x,z=xy(r['x'],r['z']);color='#218442' if r['success'] else ('#d54b31' if r['contacts'] else '#aaa')
        svg.append(f'<circle cx="{x:.1f}" cy="{z:.1f}" r="7" fill="{color}"/>')
    coords=[xy(w['x'],w['z']) for w in waypoints]
    svg.append('<polyline points="'+' '.join(f'{a:.1f},{b:.1f}' for a,b in coords)+'" fill="none" stroke="#004dcc" stroke-width="2"/>')
    for w,(x,z) in zip(waypoints,coords):svg.append(f'<text x="{x+4:.1f}" y="{z-9:.1f}" font-size="11" fill="#003ca0">{w["name"]}</text>')
    svg.append(f'<text x="70" y="535" font-size="13">X [m]: {xmin:.2f} .. {xmax:.2f}; Z [m]: {zmin:.2f} .. {zmax:.2f}</text><text x="70" y="555" font-size="13">Green: found; red: collision; grey: not converged; blue: cloth-only waypoints</text></svg>')
    path.write_text(''.join(svg),encoding='utf-8')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',default='simulation/config/g1_cloth_simulation.yaml');p.add_argument('--workspace',default='simulation/config/g1_workspace.yaml');p.add_argument('--output',default='simulation/results/g1_workspace');p.add_argument('--alternative',default='simulation/config/g1_alternative_path.yaml');a=p.parse_args()
    cfg,cloth=parse_inputs(a.config);ws=config_workspace(a.workspace);output=Path(a.output);output.mkdir(parents=True,exist_ok=True);started=time.monotonic()
    model,data,scene=build_scene(cfg,cloth,False);waypoints=yaml.safe_load((Path(__file__).resolve().parent/'config/near_edge_candidate.yaml').read_text())['waypoints']
    initial_x=cloth['table']['position'][0]-cloth['table']['depth']/2-cloth['cloth']['length']-.03
    original_plot=[{'name':'initial_grasp','x':initial_x,'z':cloth['table']['height']+cloth['motion']['initial_height']}]+waypoints
    grids={}
    for mode in ('position','pose'):
        for group in ('left','right','both'):
            print(f'Sampling {group} {mode} ...',flush=True)
            points=evaluate_grid(model,data,cfg,ws,mode,group);key=group+'_'+mode;grids[key]=points
            plot_grid(points,ws,cloth,output/(key+'.svg'),f'{group} | {mode} IK | {ws["hand_separation_m"]:.2f} m separation',original_plot)
            (output/(key+'.json')).write_text(json.dumps(points,indent=2)+'\n')
    comparisons=[]
    for distance in ws['distances_m']:
        print('Distance',distance,flush=True);comparisons.append(waypoint_comparison(cfg,cloth,ws,distance))
    with open(a.alternative,encoding='utf-8') as f: alternative=yaml.safe_load(f)
    candidate=alternative_report(cfg,cloth,ws,alternative)
    alt_cfg=copy.deepcopy(cfg);alt_cfg['robot']['base_x_m']=None;alt_cfg['robot']['near_edge_distance_m']=alternative['base_distance_m']
    alt_model,alt_data,_=build_scene(alt_cfg,cloth,False)
    alt_ws=copy.deepcopy(ws);alt_ws['hand_separation_m']=alternative['hand_separation_m'];alt_ws['hand_center_y_m']=alternative.get('hand_center_y_m',0.0)
    alt_grid=evaluate_grid(alt_model,alt_data,alt_cfg,alt_ws,alternative['mode'],'both')
    plot_grid(alt_grid,alt_ws,cloth,output/'alternative_workspace.svg','Both arms | alternative pose IK | base distance '+str(alternative['base_distance_m'])+' m',alternative['waypoints'])
    (output/'alternative_workspace.json').write_text(json.dumps(alt_grid,indent=2)+'\n')
    (output/'alternative.json').write_text(json.dumps(candidate,indent=2)+'\n')
    report={'workspace_config':ws,'scene':scene,'comparisons':comparisons,'duration_s':time.monotonic()-started,
            'limitations':['IK is local search from one initial state','31 joint interpolation samples per segment','fixed pelvis and uncalibrated palm offsets','pose mode holds initial palm orientation, not a measured grasp','URDF collision meshes and SRDF exclusions may omit real geometry','no dynamics or cloth attachment']}
    (output/'comparison.json').write_text(json.dumps(report,indent=2)+'\n')
    with (output/'waypoint_errors.csv').open('w',encoding='utf-8',newline='') as f:
        w=csv.writer(f);w.writerow(['distance_m','mode','evaluation','waypoint','success','reason','left_position_error_m','right_position_error_m','left_orientation_error_rad','right_orientation_error_rad','collision_links'])
        for entry in comparisons:
            for mode,values in entry['modes'].items():
                for evaluation in ('independent','continuous'):
                    for point in values[evaluation]:
                        pos=point.get('errors_m') or [None,None]
                        rot=point.get('orientation_errors_rad') or point.get('orientation_deviation_from_initial_rad') or [None,None]
                        links=';'.join('/'.join(x['bodies']) for x in point.get('contacts',[]))
                        w.writerow([entry['distance_m'],mode,evaluation,point['name'],point['success'],point['reason'],*pos,*rot,links])
    print('Saved results in',output,flush=True)

if __name__=='__main__':
    try:main()
    except (OSError,ValueError,RuntimeError,yaml.YAMLError) as exc: print('ERROR:',exc,file=sys.stderr);sys.exit(1)
