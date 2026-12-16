#!/usr/bin/env python3
"""Explore physical, fixed-base G1 cloth deployment; no hardware interface."""
import argparse
import copy
import json
import math
from pathlib import Path
import time
import mujoco
import numpy as np
import yaml
from g1_physical_cloth import PhysicalSession, App, JOINTS, SIDES
from simulate_g1_cloth import parse_inputs


def points(session):
    return np.array([session.data.site(side+'_grasp').xpos.copy() for side in SIDES])


def orientations(session):
    return np.array([session.data.site(side+'_grasp').xmat.reshape(3,3).copy() for side in SIDES])


def evaluate_candidate(cfg,cloth,settings,candidate,criteria):
    cfg=copy.deepcopy(cfg);settings=copy.deepcopy(settings)
    cfg['robot']['near_edge_distance_m']=candidate['distance_m'];cfg['robot']['base_x_m']=None
    settings['max_stretch_ratio']=criteria['max_stretch']
    result={'candidate':candidate,'success':False,'failure':None,'stages':[],'metrics':None}
    try:s=PhysicalSession(cfg,cloth,settings)
    except (ValueError,RuntimeError) as exc:
        result['failure']={'stage':'initialize','reason':str(exc)};return result,None
    m,d=s.model,s.data;dt=m.opt.timestep; max_stretch=1.;max_grip=0.;max_speed=0.;max_accel=0.;min_margin=float('inf');max_waist=np.zeros(3);max_finger_deviation=0.;robot_contacts=[];last_v=d.qvel[m.jnt_dofadr[s.jids]].copy();last_sample=None;vertex_speed=[]
    def step_for(duration,stage):
        nonlocal max_stretch,max_grip,max_speed,max_accel,min_margin,max_waist,max_finger_deviation,last_v,last_sample,robot_contacts
        count=round(duration/dt)
        for i in range(count):
            try:s.step()
            except (RuntimeError,ValueError) as exc:
                info=s.metrics(False);max_stretch=max(max_stretch,info['stretch_ratio'])
                result['failure']={'stage':stage,'reason':str(exc),'time_s':float(d.time),'contacts':info['robot_collisions']};return False
            info=s.last_metrics;max_stretch=max(max_stretch,info['stretch_ratio'])
            if any(info['gripped']): max_grip=max(max_grip,max(e for e,on in zip(info['grip_error_m'],info['gripped']) if on))
            if max_grip>criteria['max_grip_error_m']:
                result['failure']={'stage':stage,'reason':'grip error exceeds criterion','time_s':float(d.time),'grip_error_m':max_grip};return False
            q_now=d.qpos[s.qadr];margin_now=float(np.min(np.minimum(q_now-s.limits[:,0],s.limits[:,1]-q_now)))
            min_margin=min(min_margin,margin_now);max_waist=np.maximum(max_waist,np.abs(q_now[-3:]))
            if min_margin<0:
                result['failure']={'stage':stage,'reason':'actual arm/waist joint outside configured bounds','time_s':float(d.time),'joint_margin_rad':min_margin};return False
            if i%20==0 or i==count-1:
                vel=d.qvel[m.jnt_dofadr[s.jids]].copy();max_speed=max(max_speed,float(np.max(np.abs(vel))))
                # Actual velocities are sampled at ~20 ms; not a continuous acceleration bound.
                if last_sample is not None:
                    delta=d.time-last_sample[0]
                    if delta>0:
                        max_accel=max(max_accel,float(np.max(np.abs(vel-last_v))/delta))
                        vertex_speed.append((float(d.time),float(np.max(np.linalg.norm(d.flexvert_xpos-last_sample[1],axis=1))/delta)))
                last_v=vel;last_sample=(float(d.time),d.flexvert_xpos.copy())
                q=d.qpos[s.qadr];min_margin=min(min_margin,float(np.min(np.minimum(q-s.limits[:,0],s.limits[:,1]-q))))
                max_waist=np.maximum(max_waist,np.abs(q[-3:]));robot_contacts.extend(info['robot_collisions'])
                if len(s.finger_qadr):max_finger_deviation=max(max_finger_deviation,float(np.max(np.abs(d.qpos[s.finger_qadr]-s.initial_qpos[s.finger_qadr]))))
                if i%200==0:
                    finger_contacts=s.hand_intersections()
                    if finger_contacts:
                        result['failure']={'stage':stage,'reason':'inter-finger intersection','contacts':finger_contacts,'time_s':float(d.time)};return False
                if max_finger_deviation>criteria.get('max_finger_deviation_rad',.15):
                    result['failure']={'stage':stage,'reason':'finger posture deviated from grasp','max_finger_deviation_rad':max_finger_deviation,'time_s':float(d.time)};return False
                if min_margin<0:
                    result['failure']={'stage':stage,'reason':'actual arm/waist joint outside configured bounds','time_s':float(d.time),'joint_margin_rad':min_margin};return False
                if max_grip>criteria['max_grip_error_m']:
                    result['failure']={'stage':stage,'reason':'grip error exceeds criterion','time_s':float(d.time),'grip_error_m':max_grip};return False
        result['stages'].append({'name':stage,'end_time_s':float(d.time),'grasp_xyz_m':points(s).tolist(),'joint_positions':dict(zip(JOINTS,d.qpos[s.qadr].tolist()))})
        return True
    def move_to(target,stage):
        start_position=points(s)
        desired_orientation=reference_orientation if candidate['pose'] else None
        try:r=s.ik(target,True,desired_orientation)
        except (RuntimeError,ValueError) as exc:
            result['failure']={'stage':stage,'reason':str(exc),'time_s':float(d.time)};return False
        if not r['success']:
            result['failure']={'stage':stage,'reason':r['reason'],'errors_m':r['errors_m'],'orientation_errors_rad':r['orientation_errors_rad'],'contacts':r['contacts'],'time_s':float(d.time)};return False
        if not step_for(candidate['move_s'],stage):return False
        actual=points(s);err=np.linalg.norm(actual-target,axis=1)
        if max(err)>criteria['target_tolerance_m']:
            result['failure']={'stage':stage,'reason':'actuated hands did not reach target within tolerance','errors_m':err.tolist(),'time_s':float(d.time)};return False
        direction=target-start_position;length=np.linalg.norm(direction,axis=1)
        progress=np.divide(np.sum((actual-start_position)*direction,axis=1),length*length,out=np.ones(2),where=length>0.005)
        if np.any(progress<.5):
            result['failure']={'stage':stage,'reason':'physical hand movement fell short of commanded displacement','progress_fraction':progress.tolist(),'time_s':float(d.time)};return False
        result['stages'][-1]['target_xyz_m']=target.tolist();result['stages'][-1]['tracking_errors_m']=err.tolist();result['stages'][-1]['progress_fraction']=progress.tolist();return True
    try:
        if not step_for(1.0,'initial_hold'):raise StopIteration
        origin=points(s);reference_orientation=orientations(s)
        if candidate['lean_rad']:
            goal=s.goal.copy();goal[JOINTS.index('waist_pitch_joint')]=candidate['lean_rad']
            try:s.set_joint_goal(goal)
            except ValueError as exc:result['failure']={'stage':'lean','reason':str(exc),'time_s':float(d.time)};raise StopIteration
            if not step_for(.6,'lean'):raise StopIteration
        target=origin.copy();target[:,2]+=candidate['lift_m']
        target[:,1]+=[candidate.get('separation_change_m',0.)/2,-candidate.get('separation_change_m',0.)/2]
        if not move_to(target,'lift'):raise StopIteration
        target[:,0]+=candidate['advance_m']
        if not move_to(target,'advance'):raise StopIteration
        target[:,2]-=candidate['lower_m']
        if not move_to(target,'lower'):raise StopIteration
        for side in SIDES:s.grip(side,False)
        result['release_time_s']=float(d.time)
        if not step_for(criteria['settling_s'],'release_settle'):raise StopIteration
        final=s.metrics();last_speeds=[v for stamp,v in vertex_speed if stamp>=d.time-.5]
        final_speed=max(last_speeds,default=float('inf'));v=d.flexvert_xpos.copy()
        table=cloth['table'];tx,ty=table['position'];xx,yy,zz=v.T
        in_depth=(xx>=tx-table['depth']/2)&(xx<=tx+table['depth']/2)
        half=(table.get('front_width',table['width'])+(xx-(tx-table['depth']/2))/table['depth']*(table.get('rear_width',table['width'])-table.get('front_width',table['width'])))/2
        on_top=in_depth&(np.abs(yy-ty)<=half)&(zz>=table['height']-cloth['cloth']['radius']-.005)&(zz<=table['height']+.025)
        table_vertex_fraction=float(np.mean(on_top))

        # A speed test alone cannot prove indefinitely stable placement.
        final.update(max_stretch_ratio=max_stretch,max_grip_error_m=max_grip,max_joint_speed_rad_s=max_speed,max_finger_deviation_rad=max_finger_deviation,
                     max_sampled_joint_acceleration_rad_s2=max_accel,min_joint_margin_rad=min_margin,
                     max_abs_waist_rad=dict(zip(('yaw','roll','pitch'),max_waist.tolist())),
                     final_cloth_speed_max_m_s=final_speed,final_lowest_vertex_m=float(v[:,2].min()),final_table_vertex_fraction=table_vertex_fraction,robot_collision_events=robot_contacts)
        result['metrics']=final
        violations=[]
        if final['coverage_fraction']<criteria['min_coverage']:violations.append('coverage below criterion')
        if final_speed>criteria['max_final_cloth_speed_m_s']:violations.append('cloth still moving')
        if min_margin<criteria['min_joint_margin_rad']:violations.append('joint margin below criterion')
        if np.min(v[:,2])<.05:violations.append('cloth reaches floor')
        if table_vertex_fraction<criteria['min_table_vertex_fraction']:violations.append('too few cloth vertices near tabletop')
        if np.min(v[:,2])<table['height']-criteria['max_drop_below_table_m']:violations.append('cloth hangs too far below tabletop')
        if violations:result['failure']={'stage':'evaluation','reason':'; '.join(violations)}
        else:result['success']=True
    except StopIteration:pass
    if result['metrics'] is None:
        info=s.metrics(); info.update(max_stretch_ratio=max_stretch,max_grip_error_m=max_grip,min_joint_margin_rad=None if not math.isfinite(min_margin) else min_margin,max_joint_speed_rad_s=max_speed,max_finger_deviation_rad=max_finger_deviation,max_sampled_joint_acceleration_rad_s2=max_accel,max_abs_waist_rad=dict(zip(('yaw','roll','pitch'),max_waist.tolist())))
        result['metrics']=info
    return result,s


def view(record):
    doc=json.loads(Path(record).read_text());s=PhysicalSession(doc['robot_config'],doc['cloth_config'],doc['physical_config']);s.load(record)
    app=App(s);app.running=True;app.status.set('Replaying physical deployment recording');app.root.mainloop()


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',default='simulation/config/g1_measured.yaml');p.add_argument('--physical',default='simulation/config/g1_hand_grasp.yaml');p.add_argument('--search',default='simulation/config/g1_deployment_search.yaml');p.add_argument('--output',default=None);p.add_argument('--view',help='Replay a saved physical JSON recording in the existing Viewer');args=p.parse_args()
    if args.view:view(args.view);return
    cfg,cloth=parse_inputs(args.config);settings=yaml.safe_load(Path(args.physical).read_text());plan=yaml.safe_load(Path(args.search).read_text())
    folder=Path(args.output or f'simulation/results/g1_deployment_{time.time_ns()}');folder.mkdir(parents=True,exist_ok=False)
    results=[]
    for item in plan['candidates']:
        print('Running',item['name'],flush=True);r,s=evaluate_candidate(cfg,cloth,settings,item,plan['criteria'])
        if s is not None:
            path=folder/(item['name']+'.json');s.save(path);r['recording']=str(path)
        results.append(r);print(item['name'],'SUCCESS' if r['success'] else r['failure'],flush=True)
    successful=[r for r in results if r['success']]
    # Compare only valid completions by coverage, stretch and waist. Failures rank by completed stages.
    if successful:
        best=max(successful,key=lambda r:r['metrics']['coverage_fraction']-2*(r['metrics']['max_stretch_ratio']-1)-.3*max(r['metrics']['max_abs_waist_rad'].values())-.15*r['metrics']['max_joint_speed_rad_s']-r['metrics']['max_grip_error_m'])
    else:best=max(results,key=lambda r:(len(r['stages']),r['metrics']['coverage_fraction'] if r['metrics'] else 0))
    report={'criteria':plan['criteria'],'best_name':best['candidate']['name'],'best_recording':best.get('recording'),'results':results,
            'notes':['fixed pelvis; simulation only','position-only or fixed initial palm orientation, as specified per candidate','finite collision sampling; no guarantee of physical safety','no successful completion is claimed for interrupted candidates']}
    (folder/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print('Results:',folder,'best:',report['best_name'],flush=True)

if __name__=='__main__':main()
