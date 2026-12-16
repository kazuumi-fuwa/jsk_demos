#!/usr/bin/env python3
"""Interactive fixed-pelvis G1 kinematic preview; no hardware communication."""
import argparse
import copy
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from g1_ik import ARM_NAMES, WAIST_NAMES, collisions, rotation_error, solve_wrist
from g1_waist_analysis import MODES, SIDES, world_target
from simulate_g1_cloth import build_scene, parse_inputs

JOINTS = ARM_NAMES + WAIST_NAMES


def rpy_matrix(rpy):
    """Fixed-axis roll, pitch, yaw in radians: Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = np.asarray(rpy, dtype=float)
    if not np.isfinite([r, p, y]).all(): raise ValueError('RPY must be finite')
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def matrix_rpy(rot):
    rot = np.asarray(rot)
    pitch = math.atan2(-rot[2,0], math.hypot(rot[0,0], rot[1,0]))
    if abs(math.cos(pitch)) > 1e-8:
        return [math.atan2(rot[2,1],rot[2,2]), pitch, math.atan2(rot[1,0],rot[0,0])]
    return [0., pitch, math.atan2(-rot[0,1],rot[1,1])]


class Session:
    """Kinematic state and waypoint checks, independent of GUI toolkit."""
    def __init__(self, config, cloth):
        self.config=copy.deepcopy(config); self.cloth=copy.deepcopy(cloth)
        if self.config['robot'].get('pelvis_height_m') != .8: raise ValueError('pelvis_height_m must be 0.80')
        self.model,self.data,self.scene=build_scene(self.config,self.cloth,True,include_waist=True)
        self.initial=self.data.qpos.copy(); self.waypoints=[]

    def wrist_pose(self, side):
        pelvis=self.data.body('pelvis'); R=pelvis.xmat.reshape(3,3)
        site=self.data.site(side+'_wrist')
        return (R.T @ (site.xpos-pelvis.xpos)).tolist(), matrix_rpy(R.T @ site.xmat.reshape(3,3))

    def solve(self, side, mode, task, xyz, rpy):
        if side not in SIDES or mode not in MODES or task not in ('position','pose'): raise ValueError('Invalid IK mode')
        xyz=np.asarray(xyz,dtype=float); rpy=np.asarray(rpy,dtype=float)
        if xyz.shape!=(3,) or rpy.shape!=(3,) or not np.isfinite(xyz).all() or not np.isfinite(rpy).all(): raise ValueError('XYZ and RPY require finite values')
        i=SIDES.index(side); target=np.array([self.data.site(s+'_wrist').xpos.copy() for s in SIDES]); target[i]=world_target(self.data,xyz)
        orientations=None
        if task=='pose':
            orientations=np.array([self.data.site(s+'_wrist').xmat.reshape(3,3).copy() for s in SIDES])
            orientations[i]=self.data.body('pelvis').xmat.reshape(3,3) @ rpy_matrix(rpy)
        q=self.data.qpos.copy()
        result,solution=solve_wrist(self.model,q,q,target,self.config['ik'],(i,),mode,orientations)
        if solution is not None:
            self.data.qpos[:]=solution; mujoco.mj_forward(self.model,self.data)
        actual=self.data.site(side+'_wrist'); R=self.data.body('pelvis').xmat.reshape(3,3)
        return {'success':solution is not None, 'reason':result['reason'],
                'position_error_m':float(np.linalg.norm(target[i]-actual.xpos)),
                'orientation_error_rad':float(np.linalg.norm(rotation_error(R@rpy_matrix(rpy),actual.xmat.reshape(3,3)))),
                'candidate_position_error_m':result['errors_m'][i],
                'candidate_orientation_error_rad':result['orientation_errors_rad'][i] if result['orientation_errors_rad'] is not None else None,
                'contacts':result['contacts'], 'path_fraction':result.get('path_fraction')}

    def reset(self):
        self.data.qpos[:]=self.initial; mujoco.mj_forward(self.model,self.data)

    def joint_positions(self):
        return {n:float(self.data.qpos[self.model.jnt_qposadr[self.model.joint(n).id]]) for n in JOINTS}

    def waypoint(self, side, mode, task, xyz, rpy):
        if side not in SIDES or mode not in MODES or task not in ('position','pose'): raise ValueError('Invalid waypoint mode')
        xyz=np.asarray(xyz,dtype=float);rpy=np.asarray(rpy,dtype=float)
        if xyz.shape!=(3,) or rpy.shape!=(3,) or not np.isfinite(xyz).all() or not np.isfinite(rpy).all(): raise ValueError('Invalid waypoint target')
        return {'side':side,'mode':mode,'task':task,'target_xyz_pelvis_m':xyz.tolist(),
                'target_rpy_pelvis_rad':rpy.tolist(),'joint_positions':self.joint_positions(),
                'table_distance_m':self.config['robot']['near_edge_distance_m']}

    def checked_path(self, waypoint):
        if not isinstance(waypoint,dict) or waypoint.get('side') not in SIDES or waypoint.get('mode') not in MODES or waypoint.get('task') not in ('position','pose'): raise ValueError('Invalid waypoint')
        for key in ('target_xyz_pelvis_m','target_rpy_pelvis_rad'):
            try: value=np.asarray(waypoint[key],dtype=float)
            except (KeyError,TypeError,ValueError) as exc: raise ValueError('Invalid waypoint '+key) from exc
            if value.shape!=(3,) or not np.isfinite(value).all(): raise ValueError('Invalid waypoint '+key)
        if waypoint.get('table_distance_m') != self.config['robot']['near_edge_distance_m']: raise ValueError('Waypoint table distance differs from current scene')
        joints=waypoint.get('joint_positions')
        if not isinstance(joints,dict) or set(joints)!=set(JOINTS): raise ValueError('Waypoint must contain all arm and waist joints')
        end=self.data.qpos.copy()
        for name in JOINTS:
            value=joints[name]
            if type(value) not in (int,float) or not math.isfinite(value): raise ValueError('Invalid joint '+name)
            j=self.model.joint(name).id
            if not self.model.jnt_range[j,0]<=value<=self.model.jnt_range[j,1]: raise ValueError('Joint outside limits: '+name)
            end[self.model.jnt_qposadr[j]]=value
        start=self.data.qpos.copy(); probe=mujoco.MjData(self.model)
        for u in np.linspace(0,1,31):
            probe.qpos[:]=start+u*(end-start);mujoco.mj_forward(self.model,probe)
            found=collisions(self.model,probe,self.config['ik']['collision_margin_m'])
            if found: raise ValueError('Collision along waypoint path at {:.2f}: {}'.format(u,found[0]['bodies']))
        return start,end

    def load(self,path):
        document=json.loads(Path(path).read_text(encoding='utf-8'))
        if not isinstance(document,dict) or document.get('version')!=1 or not isinstance(document.get('waypoints'),list): raise ValueError('Invalid waypoint file')
        # Validate structure and scene compatibility without changing the current pose.
        original=self.data.qpos.copy()
        try:
            for w in document['waypoints']:
                _,end=self.checked_path(w);self.data.qpos[:]=end;mujoco.mj_forward(self.model,self.data)
        finally:
            self.data.qpos[:]=original;mujoco.mj_forward(self.model,self.data)
        self.waypoints=document['waypoints']

    def save(self,path):
        Path(path).write_text(json.dumps({'version':1,'frame':'pelvis','rpy_convention':'Rz(yaw) Ry(pitch) Rx(roll); radians','waypoints':self.waypoints},indent=2)+'\n',encoding='utf-8')


class App:
    def __init__(self,session):
        import tkinter as tk
        from tkinter import ttk
        from mujoco import viewer
        self.tk=tk; self.ttk=ttk; self.viewer_module=viewer; self.session=session; self.viewer=None; self.replay_id=None
        self.root=tk.Tk();self.root.title('G1 IK — simulation only');self.root.protocol('WM_DELETE_WINDOW',self.close)
        self.side=tk.StringVar(value='left');self.mode=tk.StringVar(value='arm_only');self.task=tk.StringVar(value='position')
        self.fields={key:tk.StringVar() for key in ('X','Y','Z','Roll','Pitch','Yaw','Distance')};self.status=tk.StringVar(value='Ready');self.detail=tk.StringVar(value='')
        panel=ttk.Frame(self.root,padding=10);panel.grid(sticky='nsew')
        for row,(name,var,values) in enumerate((('Arm',self.side,SIDES),('Waist mode',self.mode,MODES),('IK',self.task,('position','pose')))):
            ttk.Label(panel,text=name).grid(row=row,column=0,sticky='w');box=ttk.Combobox(panel,textvariable=var,values=values,state='readonly',width=24);box.grid(row=row,column=1,sticky='ew')
            if row==0: box.bind('<<ComboboxSelected>>',lambda e:self.target_current())
        for row,key in enumerate(self.fields,start=3):
            ttk.Label(panel,text=key+(' [m]' if key in ('X','Y','Z','Distance') else ' [rad]')).grid(row=row,column=0,sticky='w')
            ttk.Entry(panel,textvariable=self.fields[key],width=24).grid(row=row,column=1,sticky='ew')
        buttons=[('Solve IK',self.solve),('Set target to wrist',self.target_current),('Apply distance',self.distance),('Reset pose',self.reset),('Add waypoint',self.add),('Save JSON',self.save),('Load JSON',self.load),('Replay waypoints',self.replay),('Stop replay',self.stop)]
        for i,(text,callback) in enumerate(buttons): ttk.Button(panel,text=text,command=callback).grid(row=10+i//2,column=i%2,sticky='ew',padx=2,pady=2)
        ttk.Label(panel,text='Target: pelvis frame; RPY = Rz(yaw) Ry(pitch) Rx(roll)').grid(row=15,column=0,columnspan=2,sticky='w')
        ttk.Label(panel,text='Red: target   Green: actual wrist   No physics / hardware').grid(row=16,column=0,columnspan=2,sticky='w')
        ttk.Label(panel,textvariable=self.status,wraplength=460).grid(row=17,column=0,columnspan=2,sticky='w')
        ttk.Label(panel,textvariable=self.detail,wraplength=460).grid(row=18,column=0,columnspan=2,sticky='w')
        self.fields['Distance'].set(str(session.config['robot']['near_edge_distance_m']));self.target_current();self.open_viewer();self.root.after(30,self.tick)

    def open_viewer(self):
        self.viewer=self.viewer_module.launch_passive(self.session.model,self.session.data)

    def values(self):
        try: xyz=[float(self.fields[k].get()) for k in ('X','Y','Z')];rpy=[float(self.fields[k].get()) for k in ('Roll','Pitch','Yaw')]
        except ValueError as exc: raise ValueError('Enter finite numeric XYZ and RPY values') from exc
        if not np.isfinite(xyz+rpy).all(): raise ValueError('Enter finite numeric XYZ and RPY values')
        return xyz,rpy

    def target_current(self):
        xyz,rpy=self.session.wrist_pose(self.side.get())
        for k,v in zip(('X','Y','Z','Roll','Pitch','Yaw'),xyz+rpy): self.fields[k].set(f'{v:.8f}')
        self.status.set('Target set to current wrist pose')

    def solve(self):
        self.stop()
        try:
            xyz,rpy=self.values()
            with self.viewer.lock(): r=self.session.solve(self.side.get(),self.mode.get(),self.task.get(),xyz,rpy)
            contacts=', '.join('/'.join(c['bodies']) for c in r['contacts']) or ('none detected at checked samples' if r['success'] else 'none reported; path may be unchecked')
            self.status.set(('IK OK' if r['success'] else 'IK FAILED — pose retained')+': '+r['reason'])
            self.detail.set('Actual errors: {:.4f} m, {:.4f} rad; candidate: {:.4f} m, {} rad; collisions: {}'.format(r['position_error_m'],r['orientation_error_rad'],r['candidate_position_error_m'], 'N/A' if r['candidate_orientation_error_rad'] is None else f"{r['candidate_orientation_error_rad']:.4f}",contacts))
        except (ValueError,RuntimeError) as exc: self.status.set('Error: '+str(exc))

    def reset(self):
        self.stop()
        with self.viewer.lock(): self.session.reset()
        self.target_current();self.detail.set('Configured initial pose restored')

    def distance(self):
        self.stop()
        try:
            value=float(self.fields['Distance'].get())
            if not math.isfinite(value) or value<0: raise ValueError('Distance must be finite and nonnegative')
            cfg=copy.deepcopy(self.session.config);cfg['robot']['near_edge_distance_m']=value;cfg['robot']['base_x_m']=None
            replacement=Session(cfg,self.session.cloth);replacement.waypoints=self.session.waypoints
            # Preserve arm and waist pose only if the new table configuration is collision-free.
            for name,value in self.session.joint_positions().items(): replacement.data.qpos[replacement.model.jnt_qposadr[replacement.model.joint(name).id]]=value
            mujoco.mj_forward(replacement.model,replacement.data)
            found=collisions(replacement.model,replacement.data,replacement.config['ik']['collision_margin_m'])
            if found: raise ValueError('Collision at new distance: '+str(found[0]['bodies']))
            self.viewer.close();self.session=replacement;self.open_viewer();self.target_current();self.detail.set('Distance changed; target reset to current wrist')
        except (ValueError,RuntimeError,OSError) as exc: self.status.set('Distance unchanged: '+str(exc))

    def add(self):
        try:
            xyz,rpy=self.values();self.session.waypoints.append(self.session.waypoint(self.side.get(),self.mode.get(),self.task.get(),xyz,rpy));self.status.set(f'Added waypoint {len(self.session.waypoints)} (target and current pose)')
        except ValueError as exc: self.status.set('Error: '+str(exc))

    def save(self):
        from tkinter import filedialog
        path=filedialog.asksaveasfilename(defaultextension='.json',filetypes=[('JSON','*.json')])
        if path:
            try: self.session.save(path);self.status.set('Saved '+path)
            except OSError as exc: self.status.set('Save failed: '+str(exc))

    def load(self):
        from tkinter import filedialog
        self.stop();path=filedialog.askopenfilename(filetypes=[('JSON','*.json')])
        if path:
            try:
                with self.viewer.lock(): self.session.load(path)
                self.status.set(f'Loaded {len(self.session.waypoints)} waypoints')
            except (OSError,ValueError,TypeError) as exc: self.status.set('Load failed: '+str(exc))

    def replay(self):
        self.stop()
        if not self.session.waypoints: self.status.set('No waypoints');return
        self.replay_step(0)

    def replay_step(self,index):
        if index>=len(self.session.waypoints): self.replay_id=None;self.status.set('Replay complete');return
        w=self.session.waypoints[index]
        try: start,end=self.session.checked_path(w)
        except ValueError as exc: self.replay_id=None;self.status.set('Replay stopped: '+str(exc));return
        self.side.set(w['side']);self.mode.set(w['mode']);self.task.set(w['task'])
        for k,v in zip(('X','Y','Z','Roll','Pitch','Yaw'),w['target_xyz_pelvis_m']+w['target_rpy_pelvis_rad']): self.fields[k].set(f'{v:.8f}')
        def animate(step):
            with self.viewer.lock():
                self.session.data.qpos[:]=start+(end-start)*(step/30);mujoco.mj_forward(self.session.model,self.session.data)
            self.status.set(f'Replay {index+1}/{len(self.session.waypoints)}; kinematic only')
            if step<30: self.replay_id=self.root.after(30,lambda:animate(step+1))
            else: self.replay_id=self.root.after(300,lambda:self.replay_step(index+1))
        animate(1)

    def stop(self):
        if self.replay_id is not None: self.root.after_cancel(self.replay_id);self.replay_id=None

    def tick(self):
        if not self.viewer.is_running(): self.close();return
        try:
            xyz,rpy=self.values();target=world_target(self.session.data,xyz)
            target_rot=self.session.data.body('pelvis').xmat.reshape(3,3) @ rpy_matrix(rpy)
        except ValueError:
            target=self.session.data.site(self.side.get()+'_wrist').xpos.copy();target_rot=np.eye(3)
        wrist=self.session.data.site(self.side.get()+'_wrist');actual=wrist.xpos.copy();actual_rot=wrist.xmat.reshape(3,3).copy()
        with self.viewer.lock():
            scene=self.viewer.user_scn;scene.ngeom=8
            for i,(pos,color) in enumerate(((target,[1,0,0,1]),(actual,[0,1,0,1]))):
                mujoco.mjv_initGeom(scene.geoms[i],mujoco.mjtGeom.mjGEOM_SPHERE,np.array([.015,0,0]),pos,np.eye(3).ravel(),np.array(color,dtype=np.float32))
            for group,(origin,rot) in enumerate(((target,target_rot),(actual,actual_rot))):
                for axis in range(3):
                    geom=scene.geoms[2+3*group+axis];color=np.full(4,.35 if group else 0.,dtype=np.float32);color[axis]=1.;color[3]=1.
                    mujoco.mjv_initGeom(geom,mujoco.mjtGeom.mjGEOM_ARROW,np.zeros(3),np.zeros(3),np.eye(3).ravel(),color)
                    mujoco.mjv_connector(geom,mujoco.mjtGeom.mjGEOM_ARROW,.003,origin,origin+rot[:,axis]*(.08 if group==0 else .055))
        self.viewer.sync();self.root.after(30,self.tick)

    def close(self):
        self.stop()
        if self.viewer is not None: self.viewer.close();self.viewer=None
        self.root.destroy()


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--config',default='simulation/config/g1_measured.yaml');args=parser.parse_args()
    cfg,cloth=parse_inputs(args.config);app=App(Session(cfg,cloth));app.root.mainloop()

if __name__=='__main__': main()
