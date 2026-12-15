#!/usr/bin/env python3
"""Manual MuJoCo cloth manipulation and deterministic simulation-input replay."""
import argparse
import json
import math
from pathlib import Path
import queue
import sys
import time

import mujoco
import numpy as np
from simulate_cloth import build, load_config, validate
from cloth_visualization import Decorations


def ids(model):
    return ([int(model.body_mocapid[model.body(side).id]) for side in ('left','right')],
            [model.equality('grip_'+side).id for side in ('left','right')])


def approach(current, target, max_speed, dt):
    """Limit each hand's full 3D displacement per physics step."""
    delta=np.asarray(target)-np.asarray(current)
    lengths=np.linalg.norm(delta,axis=1)
    factor=np.minimum(1.,max_speed*dt/np.maximum(lengths,1e-15))
    return np.asarray(current)+delta*factor[:,None]


def sample(data, mids, eqids):
    hands=data.mocap_pos[mids]
    return {'time':float(data.time), 'left':hands[0].tolist(), 'right':hands[1].tolist(),
            'gripped':[bool(v) for v in data.eq_active[eqids]]}


def save_recording(directory, cfg, samples, speed):
    directory=Path(directory); directory.mkdir(parents=True,exist_ok=True)
    record={'version':1,'frame_id':'mujoco_world','units':'m','timestep':cfg['simulation']['timestep'],
            'max_speed_m_s':speed,'config':cfg,'samples':samples}
    for i in range(1,100000):
        path=directory/f'manual_{i:03}.json'
        try:
            with path.open('x',encoding='utf-8') as f: json.dump(record,f,indent=None,allow_nan=False)
            print(f'Saved {len(samples)} steps to {path}',flush=True)
            return path
        except FileExistsError: continue
    raise RuntimeError('No available recording filename')


def check_recording(record):
    if not isinstance(record,dict) or record.get('version')!=1 or record.get('frame_id')!='mujoco_world':
        raise ValueError('Unsupported recording format')
    cfg=record.get('config'); validate(cfg)
    dt=cfg['simulation']['timestep']; speed=record.get('max_speed_m_s')
    if record.get('timestep')!=dt or type(speed) not in (float,int) or not math.isfinite(speed) or speed<=0:
        raise ValueError('Invalid recorded timestep or speed')
    samples=record.get('samples')
    if not isinstance(samples,list) or not samples: raise ValueError('Empty recording')
    last=None
    for index,item in enumerate(samples):
        try:
            hands=np.asarray([item['left'],item['right']],dtype=float)
            stamp=float(item['time']); grip=item['gripped']
        except (KeyError,TypeError,ValueError) as exc: raise ValueError(f'Invalid sample {index}') from exc
        if hands.shape!=(2,3) or not np.isfinite(hands).all() or not math.isfinite(stamp): raise ValueError(f'Invalid sample {index}')
        if not isinstance(grip,list) or len(grip)!=2 or any(type(v) is not bool for v in grip): raise ValueError('Invalid grip state')
        if index==0:
            if abs(stamp)>1e-9 or grip != [True,True]: raise ValueError('Recording must start at t=0 with both grips active')
        else:
            if abs(stamp-last[0]-dt)>dt*1e-5: raise ValueError('Recording must contain each physics step')
            if np.any(np.linalg.norm(hands-last[1],axis=1)>speed*dt+1e-8): raise ValueError('Recorded speed exceeds limit')
            if any(new and not old for new,old in zip(grip,last[2])): raise ValueError('Regripping is not supported')
        last=(stamp,hands,grip)
    return cfg,samples


def replay(record, headless=True):
    cfg,samples=check_recording(record)
    model,data,_=build(cfg); mids,eqids=ids(model)
    if not np.allclose(data.mocap_pos[mids],np.array([samples[0]['left'],samples[0]['right']]),atol=1e-8):
        raise ValueError('Initial hand positions do not match model')
    viewer=None; events=queue.SimpleQueue(); paused=False
    if not headless:
        from mujoco import viewer as mj_viewer
        plan=[np.array([x['left'],x['right']]) for x in samples[::max(1,len(samples)//100)]]
        decorations=Decorations(model,data,plan); viewer=mj_viewer.launch_passive(model,data,key_callback=events.put)
    try:
        i=1; next_tick=time.monotonic()
        while i<len(samples):
            if viewer:
                if not viewer.is_running(): raise RuntimeError('Viewer closed')
                while not events.empty():
                    key=events.get()
                    if key==ord('P'): paused=not paused
                    if key==ord('R'):
                        mujoco.mj_resetData(model,data); mujoco.mj_forward(model,data)
                        decorations=Decorations(model,data,plan); i=1; paused=False
                if paused:
                    with viewer.lock(): decorations.update(viewer,data,data.mocap_pos[mids], 'REPLAY (PAUSED)')
                    decorations.text(viewer,'REPLAY (PAUSED)'); viewer.sync(); time.sleep(.03); next_tick=time.monotonic(); continue
            item=samples[i]
            data.mocap_pos[mids]=[item['left'],item['right']]
            data.eq_active[eqids]=item['gripped']
            mujoco.mj_step(model,data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all() or abs(data.time-item['time'])>1e-6:
                raise RuntimeError('Simulation became unstable or reset')
            if viewer and i%30==0:
                with viewer.lock(): decorations.update(viewer,data,data.mocap_pos[mids], 'REPLAY')
                decorations.text(viewer,'REPLAY'); viewer.sync()
            if viewer:
                next_tick+=model.opt.timestep
                delay=next_tick-time.monotonic()
                if delay>0: time.sleep(min(delay,.01))
            i+=1
        mujoco.mj_forward(model,data)
        return data.flexvert_xpos.copy(),data.qpos.copy()
    finally:
        if viewer: viewer.close()


def manual(cfg, directory, speed, increment):
    from mujoco import viewer as mj_viewer
    model,data,_=build(cfg); mids,eqids=ids(model); targets=data.mocap_pos[mids].copy()
    events=queue.SimpleQueue(); viewer=mj_viewer.launch_passive(model,data,key_callback=events.put)
    decorations=Decorations(model,data); paused=False; records=[sample(data,mids,eqids)]
    last_draw=0.; last_time=0.; start_wall=time.monotonic(); count=0
    def save(): save_recording(directory,cfg,records,speed)
    print('W/S: X +/-; E/D: Z +/-; A/F: separation +/-; X: release; P: pause; R: reset; K: save; close: save and exit',flush=True)
    try:
        while viewer.is_running():
            while not events.empty():
                key=events.get()
                if key==ord('P'): paused=not paused
                elif key==ord('R'):
                    save(); mujoco.mj_resetData(model,data); mujoco.mj_forward(model,data)
                    targets=data.mocap_pos[mids].copy(); records=[sample(data,mids,eqids)]
                    decorations=Decorations(model,data); last_time=0.; paused=False; start_wall=time.monotonic(); count=0
                    print('Reset; previous recording saved',flush=True)
                elif key==ord('K'): save()
                elif key==ord('X'): data.eq_active[eqids]=0
                elif key==ord('W'): targets[:,0]+=increment
                elif key==ord('S'): targets[:,0]-=increment
                elif key==ord('E'): targets[:,2]+=increment
                elif key==ord('D'): targets[:,2]-=increment
                elif key in (ord('A'),ord('F')):
                    gap=targets[0,1]-targets[1,1]
                    new=np.clip(gap+(2*increment if key==ord('A') else -2*increment),.02,cfg['cloth']['width']*1.05)
                    center=(targets[0,1]+targets[1,1])/2
                    targets[:,1]=[center+new/2,center-new/2]
            if not paused:
                data.mocap_pos[mids]=approach(data.mocap_pos[mids],targets,speed,model.opt.timestep)
                mujoco.mj_step(model,data); count+=1
                if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all() or data.time<=last_time: raise RuntimeError('Simulation became unstable or reset')
                last_time=data.time; records.append(sample(data,mids,eqids))
            now=time.monotonic()
            if now-last_draw>.03:
                phase=('PAUSED' if paused else ('RELEASED' if not data.eq_active[eqids].any() else 'MANUAL'))
                decorations.planned=[data.mocap_pos[mids].copy(),targets.copy()]
                with viewer.lock(): decorations.update(viewer,data,data.mocap_pos[mids],phase)
                decorations.text(viewer,phase); viewer.sync(); last_draw=now
            if paused:
                start_wall=time.monotonic()-count*model.opt.timestep
                time.sleep(.01)
            else:
                delay=start_wall+count*model.opt.timestep-time.monotonic()
                if delay>0: time.sleep(min(delay,.01))
    finally:
        save(); viewer.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',help='Configuration for manual operation')
    p.add_argument('--replay',help='Replay a recording with its embedded configuration')
    p.add_argument('--headless',action='store_true',help='Headless replay')
    p.add_argument('--output',default='simulation/results/manual')
    p.add_argument('--max-speed',type=float,default=.05,help='Maximum speed per hand, m/s')
    p.add_argument('--increment',type=float,default=.02,help='Target change per keypress, m')
    a=p.parse_args()
    if a.replay:
        if a.config: p.error('Replay uses its embedded config; do not pass --config')
        with open(a.replay,encoding='utf-8') as f: record=json.load(f)
        vertices,qpos=replay(record,a.headless)
        print(f'Replay completed: {len(record["samples"])-1} steps, final center {vertices.mean(axis=0).tolist()}')
    else:
        if not a.config or a.headless: p.error('Manual mode requires --config and a GUI')
        if not (math.isfinite(a.max_speed) and 0<a.max_speed<=.2 and math.isfinite(a.increment) and 0<a.increment<=.1): p.error('Invalid speed or increment')
        manual(load_config(a.config),a.output,a.max_speed,a.increment)

if __name__=='__main__':
    try: main()
    except KeyboardInterrupt: print('Interrupted; recording saved when manual mode was active.',file=sys.stderr); sys.exit(130)
    except (OSError,ValueError,RuntimeError) as exc: print(f'ERROR: {exc}',file=sys.stderr); sys.exit(1)
