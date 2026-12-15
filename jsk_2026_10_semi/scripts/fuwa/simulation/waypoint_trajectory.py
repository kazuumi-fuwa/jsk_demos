"""Generate per-timestep replay inputs from simulation-only hand waypoints."""
import math
import hashlib
import json
import numpy as np
from simulate_cloth import build
from manual_cloth import ids, sample, check_recording


def generate(cfg, plan):
    if plan.get('frame_id')!='mujoco_world': raise ValueError('Expected mujoco_world waypoint frame')
    digest=hashlib.sha256(json.dumps(cfg,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    if digest != plan.get('reference_config_sha256'): raise ValueError('Configuration differs from the tested model; review the waypoints and reference hash')
    speed=plan.get('max_speed_m_s'); dt=cfg['simulation']['timestep']
    if type(speed) not in (int,float) or not 0<speed<=.05: raise ValueError('max_speed_m_s must be in (0,0.05]')
    for key in ('initial_wait_s','settle_s'):
        if type(plan.get(key)) not in (int,float) or not math.isfinite(plan[key]) or plan[key]<0: raise ValueError('Invalid '+key)
    if not isinstance(plan.get('waypoints'),list) or not plan['waypoints']: raise ValueError('Missing waypoints')
    model,data,_=build(cfg); mids,eqids=ids(model); hands=data.mocap_pos[mids].copy()
    samples=[sample(data,mids,eqids)]; tick=0; waypoint_rows=[]
    def append(positions, grip):
        nonlocal tick
        tick+=1
        samples.append({'time':tick*dt,'left':positions[0].tolist(),'right':positions[1].tolist(),'gripped':grip[:]})
    def hold(seconds, grip):
        for _ in range(round(seconds/dt)): append(hands,grip)
    hold(plan['initial_wait_s'],[True,True])
    for waypoint in plan['waypoints']:
        if not isinstance(waypoint,dict) or not isinstance(waypoint.get('name'),str): raise ValueError('Invalid waypoint')
        for k in ('x','z','hold_s'):
            if type(waypoint.get(k)) not in (int,float) or not math.isfinite(waypoint[k]): raise ValueError('Invalid waypoint '+k)
        if waypoint['hold_s']<0: raise ValueError('Negative hold')
        start=hands.copy(); target=hands.copy(); target[:,0]=waypoint['x']; target[:,2]=waypoint['z']
        distance=float(np.max(np.linalg.norm(target-start,axis=1)))
        # Smoothstep has a peak slope of 1.5, so this time respects the speed limit.
        count=math.ceil(1.5*distance/(speed*dt))
        for k in range(1,count+1):
            u=k/count; hands=start+(target-start)*(u*u*(3-2*u)); append(hands,[True,True])
        hold(waypoint['hold_s'],[True,True])
        waypoint_rows.append({'name':waypoint['name'],'time_s':tick*dt,'left':hands[0].tolist(),
                              'right':hands[1].tolist(),'separation_m':float(np.linalg.norm(hands[0]-hands[1])),
                              'hold_s':waypoint['hold_s']})
    hold(plan['settle_s'],[False,False])
    record={'version':1,'frame_id':'mujoco_world','units':'m','timestep':dt,'max_speed_m_s':speed,'config':cfg,'samples':samples}
    check_recording(record)
    return record,waypoint_rows
