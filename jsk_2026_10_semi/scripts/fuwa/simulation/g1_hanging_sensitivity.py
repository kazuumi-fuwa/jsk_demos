#!/usr/bin/env python3
"""One-factor-at-a-time diagnostic of suspended cloth holding; no hardware."""
import argparse
import copy
import json
import math
from pathlib import Path
import time
import mujoco
import numpy as np
import yaml
from g1_ik import ARM_NAMES,solve_wrist
from g1_physical_cloth import PhysicalSession,SIDES
from simulate_g1_cloth import parse_inputs

VARIANTS=[('baseline',{}),('young_half',{'young':25000.}),('young_double',{'young':100000.}),
 ('mass_half',{'mass':.05}),('mass_150pct',{'mass':.15}),('grid_7',{'grid':7}),('grid_11',{'grid':11}),
 ('dt_half',{'timestep':.0005}),('dt_double',{'timestep':.002}),
 ('solver_newton20',{'solver':{'solver':'Newton','iterations':20,'tolerance':1e-8}}),
 ('solver_newton200',{'solver':{'solver':'Newton','iterations':200,'tolerance':1e-8}}),
 ('solver_cg100',{'solver':{'solver':'CG','iterations':100,'tolerance':1e-8}}),
 ('grip_stiff',{'grip_solref':[.015,1.]}),('grip_soft',{'grip_solref':[.06,1.]}),
 ('span_minus_15mm',{'span_change':-.015}),('span_plus_15mm',{'span_change':.015}),
 ('shape_diagonal',{'fabric_tilt_rad':1.2}),('shape_flat',{'fabric_tilt_rad':-.1})]


def span_pose(cfg,cloth,settings,delta):
    ref=PhysicalSession(cfg,cloth,settings);m,d=ref.model,ref.data
    target=np.array([d.site(side+'_grasp').xpos.copy() for side in SIDES]);axis=target[0]-target[1];axis/=np.linalg.norm(axis)
    target[0]+=axis*delta/2;target[1]-=axis*delta/2
    ik=copy.deepcopy(cfg['ik']);ik['position_tolerance_m']=.0002
    result,q=solve_wrist(m,d.qpos.copy(),d.qpos.copy(),target,ik,(0,1),'arm_only',site_suffix='grasp',posture_weight=.002)
    if q is None:raise ValueError('Span IK failed: '+result['reason'])
    settings['initial_arm_positions']={name:float(q[m.jnt_qposadr[m.joint(name).id]]) for name in ARM_NAMES}
    settings['max_initial_gap_error_m']=.025


def trial(cfg,cloth,settings,name,change,duration):
    cfg=copy.deepcopy(cfg);cloth=copy.deepcopy(cloth);settings=copy.deepcopy(settings);settings['max_stretch_ratio']=1.5
    for k,v in change.items():
        if k in ('young','mass'):cloth['cloth'][k]=v
        elif k=='grid':cloth['cloth']['grid_x']=cloth['cloth']['grid_y']=v
        elif k=='timestep':cloth['simulation']['timestep']=v
        elif k=='span_change':span_pose(cfg,cloth,settings,v)
        else:settings[k]=v
    out={'name':name,'change':change,'status':'not_run','warning_threshold':1.10,'diagnostic_stop':1.5}
    try:
        s=PhysicalSession(cfg,cloth,settings);initial=s.metrics();m,d=s.model,s.data
        out['initial']={'coverage':initial['coverage_fraction'],'stretch_ratio':initial['stretch_ratio'],'grip_error_m':initial['grip_error_m'],'cloth_robot_contacts':initial['cloth_robot_contacts'],'robot_collisions':initial['robot_collisions'],'span_m':initial['hand_distance_m'],
                        'free_edge_z_m':float(np.mean(d.flexvert_xpos[[i for i in range(m.nflexvert) if i//cloth['cloth']['grid_y']==cloth['cloth']['grid_x']-1],2]))}
        worst=1.;max_error=0.;min_cloth_robot=0.;history=[];vel=[];last=d.flexvert_xpos.copy();last_t=0.;step_count=round(duration/m.opt.timestep)
        stop=None
        for i in range(step_count):
            try:s.step()
            except (RuntimeError,ValueError) as e:stop=str(e);break
            metrics=s.last_metrics;worst=max(worst,metrics['stretch_ratio']);max_error=max(max_error,*metrics['grip_error_m'])
            min_cloth_robot=min(min_cloth_robot,min((x['distance_m'] for x in metrics['cloth_robot_contacts']),default=0.))
            if i%max(1,round(.05/m.opt.timestep))==0:
                span=d.time-last_t
                if span>0:vel.append((float(d.time),float(np.max(np.linalg.norm(d.flexvert_xpos-last,axis=1))/span)))
                last=d.flexvert_xpos.copy();last_t=float(d.time)
                history.append({'time_s':float(d.time),'stretch_ratio':metrics['stretch_ratio'],'grip_error_m':metrics['grip_error_m']})
        end=s.metrics();recent=[v for stamp,v in vel if stamp>=d.time-.4]
        final_ratios=np.linalg.norm(d.flexvert_xpos[s.edges[:,0]]-d.flexvert_xpos[s.edges[:,1]],axis=1)/s.rest_lengths
        peak_edge=int(np.argmax(final_ratios));peak_ids=s.edges[peak_edge]
        out['final_edge_distribution']={'median':float(np.median(final_ratios)),'p95':float(np.percentile(final_ratios,95)),
            'maximum':float(final_ratios[peak_edge]),'maximum_edge_vertex_indices':peak_ids.tolist(),
            'maximum_edge_grid_indices':[[int(i)//cloth['cloth']['grid_y'],int(i)%cloth['cloth']['grid_y']] for i in peak_ids],
            'maximum_edge_xyz_m':d.flexvert_xpos[peak_ids].tolist()}
        out.update(status='stopped' if stop else 'completed',stop_reason=stop,time_s=float(d.time),max_stretch_ratio=max(worst,end['stretch_ratio']),
                   max_grip_error_m=max(max_error,*end['grip_error_m']),final_stretch_ratio=end['stretch_ratio'],final_grip_error_m=end['grip_error_m'],
                   final_coverage=end['coverage_fraction'],final_free_min_z_m=float(d.flexvert_xpos[:,2].min()),
                   max_final_vertex_speed_m_s=max(recent,default=None),cloth_robot_min_distance_m=min_cloth_robot,
                   table_contacts=end['table_cloth_contacts'],finger_intersections=s.hand_intersections(),history=history,
                   solver={'type':int(m.opt.solver),'iterations':int(m.opt.iterations),'tolerance':float(m.opt.tolerance),'timestep':m.opt.timestep})
        return out,s
    except (ValueError,RuntimeError,IndexError) as exc:
        out.update(status='error',stop_reason=str(exc));return out,None


def main():
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--config',default='simulation/config/g1_measured.yaml');a.add_argument('--physical',default='simulation/config/g1_hanging.yaml');a.add_argument('--distance',type=float,default=.4);a.add_argument('--duration',type=float,default=2.);a.add_argument('--output',default=None);a.add_argument('--only',help='Comma-separated variant names');args=a.parse_args()
    cfg,cloth=parse_inputs(args.config);cfg['robot']['near_edge_distance_m']=args.distance;cfg['robot']['base_x_m']=None
    settings=yaml.safe_load(Path(args.physical).read_text());folder=Path(args.output or f'simulation/results/g1_hanging_sensitivity_{time.time_ns()}');folder.mkdir(parents=True,exist_ok=False)
    results=[]
    names=set(args.only.split(',')) if args.only else None
    if names and not names.issubset({name for name,_ in VARIANTS}):raise ValueError('Unknown variant name')
    for name,change in VARIANTS:
        if names and name not in names:continue
        print('Testing',name,flush=True)
        try:r,session=trial(cfg,cloth,settings,name,change,args.duration)
        except (ValueError,RuntimeError) as e:r={'name':name,'change':change,'status':'error','stop_reason':str(e)};session=None
        if name=='baseline' and session is not None:
            record=folder/'baseline_hold.json';session.save(record);r['recording']=str(record)
        results.append(r);print(name,r['status'],'peak',r.get('max_stretch_ratio'),'stop',r.get('stop_reason'),flush=True)
    report={'baseline':{'young':cloth['cloth']['young'],'mass':cloth['cloth']['mass'],'grid_x':cloth['cloth']['grid_x'],'grid_y':cloth['cloth']['grid_y'],'timestep':cloth['simulation']['timestep'],'grip_solref':[.03,1.],'fabric_tilt_rad':settings['fabric_tilt_rad']},
            'duration_s':args.duration,'distance_m':args.distance,'variants':results,'note':'single-factor diagnostic; material unmeasured; initial overlap and failed trials are explicitly reported'}
    (folder/'sensitivity.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print('Saved',folder,flush=True)
if __name__=='__main__':main()
