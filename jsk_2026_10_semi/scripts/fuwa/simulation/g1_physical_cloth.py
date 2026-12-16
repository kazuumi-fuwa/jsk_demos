#!/usr/bin/env python3
"""Interactive G1-cloth MuJoCo physical prototype. No hardware interfaces."""
import argparse
import copy
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
import yaml
from evaluate_cloth import evaluate
from g1_ik import ARM_NAMES,WAIST_NAMES,collisions,solve_wrist
from g1_interactive import rpy_matrix, matrix_rpy
from manual_cloth import approach
from simulate_g1_cloth import parse_inputs,build_scene

JOINTS=ARM_NAMES+WAIST_NAMES
SIDES=('left','right')

class PhysicalSession:
    def __init__(self,cfg,cloth,settings):
        self.cfg=copy.deepcopy(cfg);self.cloth=copy.deepcopy(cloth);self.settings=copy.deepcopy(settings)
        if self.cfg['robot'].get('pelvis_height_m')!=.8: raise ValueError('pelvis must be fixed at 0.80 m')
        self.cfg['robot']['initial_arm_positions']=self.settings['initial_arm_positions']
        self.hand_settings=self.settings.get('hands')
        self.finger_primary=[];self.finger_mimic={}
        if self.hand_settings:
            for side in SIDES: self.cfg['robot'][side+'_grasp_offset_m']=self.hand_settings['grasp_offset_m'][side]
            source=Path(self.cfg['model']['description_dir']).expanduser()/self.cfg['model']['urdf_name']
            for joint in ET.parse(source).getroot().findall('joint'):
                name=joint.get('name','')
                if not name.startswith(('L_','R_')) or joint.get('type')!='revolute': continue
                mimic=joint.find('mimic')
                if mimic is None:self.finger_primary.append(name)
                else:self.finger_mimic[name]=(mimic.get('joint'),float(mimic.get('multiplier','1')),float(mimic.get('offset','0')))
        probe,pdata,_=build_scene(self.cfg,self.cloth,True,True,include_hands=bool(self.hand_settings))
        vertices=pdata.flexvert_xpos.copy();edge=np.flatnonzero(np.isclose(vertices[:,0],vertices[:,0].min()))
        self.corner_indices=[int(edge[np.argmax(vertices[edge,1])]),int(edge[np.argmin(vertices[edge,1])])]
        names=[probe.body(int(probe.flex_vertbodyid[i])).name for i in self.corner_indices]
        def editor(root):
            if self.hand_settings:
                for side in SIDES:
                    site=root.find(".//site[@name='"+side+"_grasp']");site.set('size','.005');site.set('rgba','1 .2 1 1')
            solver=settings.get('solver',{})
            option=root.find('option')
            for key in ('solver','iterations','tolerance'):
                if key in solver:option.set(key,str(solver[key]))
            eq=ET.SubElement(root,'equality')
            grip_solref=settings.get('grip_solref',[.03,1.])
            if len(grip_solref)!=2 or any(not math.isfinite(x) or x<=0 for x in grip_solref): raise ValueError('Invalid grip solref')
            for side,name in zip(SIDES,names):
                ET.SubElement(eq,'connect',name='grip_'+side,body1=name,body2=('L' if side=='left' else 'R')+'_hand_base_link',anchor='0 0 0',solref=' '.join(map(str,grip_solref)))
            for name,(parent,mult,offset) in self.finger_mimic.items():
                ET.SubElement(eq,'joint',name='mimic_'+name,joint1=name,joint2=parent,polycoef=f'{offset} {mult} 0 0 0',solref='.01 1')
            actuators=ET.SubElement(root,'actuator')
            for name in JOINTS:
                ET.SubElement(actuators,'position',name='motor_'+name,joint=name,kp=str(settings['actuator_kp']),kv=str(settings['actuator_kv']),forcelimited='true',forcerange=f"{-settings['actuator_force_limit']} {settings['actuator_force_limit']}")
            for name in self.finger_primary:
                hs=self.hand_settings
                ET.SubElement(actuators,'position',name='motor_'+name,joint=name,kp=str(hs['kp']),kv=str(hs['kv']),forcelimited='true',forcerange=f"{-hs['force_limit']} {hs['force_limit']}")
        self.model,self.data,self.scene=build_scene(self.cfg,self.cloth,True,True,editor,include_hands=bool(self.hand_settings))
        m,d=self.model,self.data;self.jids=np.array([m.joint(n).id for n in JOINTS]);self.qadr=m.jnt_qposadr[self.jids];self.actids=np.array([m.actuator('motor_'+n).id for n in JOINTS]);self.eqids=np.array([m.equality('grip_'+s).id for s in SIDES])
        self.finger_jids=np.array([m.joint(n).id for n in self.finger_primary],dtype=int)
        self.finger_qadr=m.jnt_qposadr[self.finger_jids]
        self.finger_actids=np.array([m.actuator('motor_'+n).id for n in self.finger_primary],dtype=int)
        if self.hand_settings:
            for side,prefix in (('left','L'),('right','R')):
                for key,val in self.hand_settings['closed'][side].items():d.qpos[m.jnt_qposadr[m.joint(prefix+'_'+key+'_joint').id]]=val
            for name,(parent,mult,offset) in self.finger_mimic.items():d.qpos[m.jnt_qposadr[m.joint(name).id]]=mult*d.qpos[m.jnt_qposadr[m.joint(parent).id]]+offset
            mujoco.mj_forward(m,d)
        self.limits=m.jnt_range[self.jids].copy()
        for name,bounds in settings['waist_bounds'].items():
            if name not in WAIST_NAMES or len(bounds)!=2 or not np.isfinite(bounds).all() or bounds[0]>=bounds[1]: raise ValueError('Invalid waist limits')
            i=JOINTS.index(name);self.limits[i]=[max(self.limits[i,0],bounds[0]),min(self.limits[i,1],bounds[1])]
            if self.limits[i,0]>=self.limits[i,1] or not self.limits[i,0]<=d.qpos[self.qadr[i]]<=self.limits[i,1]: raise ValueError('Initial waist outside limits')
        hands=np.array([d.site(s+'_grasp').xpos.copy() for s in SIDES]);v=d.flexvert_xpos.copy();minx=v[:,0].min();cy=(v[:,1].min()+v[:,1].max())/2
        center=hands.mean(axis=0);uy=hands[0]-hands[1];gap=np.linalg.norm(uy)
        if abs(gap-cloth['cloth']['width'])>float(self.settings.get('max_initial_gap_error_m',.002)): raise ValueError('Initial hand separation inconsistent with cloth width')
        uy/=gap;ux=np.cross(uy,[0,0,1]);ux/=np.linalg.norm(ux)
        angle=float(self.settings.get('fabric_tilt_rad',0.));ux=math.cos(angle)*ux+math.sin(angle)*np.cross(uy,ux)
        self.triangles=m.flex_elem.reshape(-1,3).copy();self.edges=np.unique(np.sort(np.concatenate((self.triangles[:,[0,1]],self.triangles[:,[1,2]],self.triangles[:,[2,0]])),axis=1),axis=0)
        self.rest_lengths=np.linalg.norm(v[self.edges[:,0]]-v[self.edges[:,1]],axis=1)
        for i,vertex in enumerate(v):
            body=int(m.flex_vertbodyid[i]);j=m.body_jntadr[body];count=m.body_jntnum[body]
            if count!=3: raise ValueError('Unexpected cloth vertex joints')
            target=center+(vertex[0]-minx)*ux+(vertex[1]-cy)*(gap/cloth['cloth']['width'])*uy;delta=target-vertex
            for k in range(count): d.qpos[m.jnt_qposadr[j+k]]+=np.dot(m.jnt_axis[j+k],delta)
        for side,eid in zip(SIDES,self.eqids):
            m.eq_data[eid,:3]=0.;m.eq_data[eid,3:6]=self.cfg['robot'][side+'_grasp_offset_m']
        d.ctrl[self.actids]=d.qpos[self.qadr];d.ctrl[self.finger_actids]=d.qpos[self.finger_qadr];mujoco.mj_forward(m,d)
        if collisions(m,d,self.cfg['ik']['collision_margin_m']): raise ValueError('Initial robot collision')
        if max(self.grip_errors())>1e-6: raise ValueError('Initial grip anchors not aligned')
        self.initial_qpos=d.qpos.copy();self.goal=d.qpos[self.qadr].copy();self.finger_goal=d.qpos[self.finger_qadr].copy();self.controls=[];self.samples=[];self.replay_data=None;self.replay_index=0
        self.fault=None;self.capture()

    def grip_errors(self):
        return [float(np.linalg.norm(self.data.flexvert_xpos[i]-self.data.site(s+'_grasp').xpos)) for i,s in zip(self.corner_indices,SIDES)]

    def forces(self):
        d=self.data
        return [float(np.linalg.norm(d.efc_force[(d.efc_type==mujoco.mjtConstraint.mjCNSTR_EQUALITY)&(d.efc_id==i)])) for i in self.eqids]

    def metrics(self,coverage=True):
        m,d=self.model,self.data;v=d.flexvert_xpos
        ratio=float(np.max(np.linalg.norm(v[self.edges[:,0]]-v[self.edges[:,1]],axis=1)/self.rest_lengths))
        result={'time_s':float(d.time),'stretch_ratio':ratio,'grip_error_m':self.grip_errors(),'grip_force_n':self.forces(),
                'gripped':[bool(x) for x in d.eq_active[self.eqids]],'hand_distance_m':float(np.linalg.norm(d.site('left_grasp').xpos-d.site('right_grasp').xpos)),
                'robot_collisions':collisions(m,d,self.cfg['ik']['collision_margin_m']),
                'table_cloth_contacts':sum(m.geom('table').id in (c.geom1,c.geom2) and -1 in (c.geom1,c.geom2) for c in d.contact[:d.ncon])}
        cloth_robot=[]
        for contact in d.contact[:d.ncon]:
            if -1 not in (contact.geom1,contact.geom2):continue
            geom=int(contact.geom1 if contact.geom1>=0 else contact.geom2)
            if geom>=0 and m.geom_bodyid[geom]!=0:
                cloth_robot.append({'body':m.body(m.geom_bodyid[geom]).name,'distance_m':float(contact.dist)})
        result['cloth_robot_contacts']=cloth_robot
        result['coverage_fraction']=evaluate(v,self.triangles,self.cloth['table'],self.cloth['cloth']['radius'])['coverage_fraction'] if coverage else None
        return result

    def set_joint_goal(self,values):
        values=np.asarray(values,dtype=float)
        if values.shape!=(len(JOINTS),) or not np.isfinite(values).all() or np.any(values<self.limits[:,0]) or np.any(values>self.limits[:,1]): raise ValueError('Joint target outside allowed limits')
        m,d=self.model,self.data;probe=mujoco.MjData(m);start=d.qpos.copy()
        for u in np.linspace(0,1,31):
            probe.qpos[:]=start;probe.qpos[self.qadr]=start[self.qadr]+u*(values-start[self.qadr]);mujoco.mj_forward(m,probe)
            found=collisions(m,probe,self.cfg['ik']['collision_margin_m'])
            if found: raise ValueError('Robot collision: '+str(found[0]['bodies']))
        self.goal=values.copy()

    def ik(self,targets,use_waist,orientations=None):
        m,d=self.model,self.data;q=d.qpos.copy()
        result,solution=solve_wrist(m,q,q,targets,self.cfg['ik'],(0,1),'arm_with_waist' if use_waist else 'arm_only',orientations=orientations,site_suffix='grasp',posture_weight=self.settings['posture_weight'],waist_bounds=self.settings['waist_bounds'] if use_waist else None)
        if solution is None: return result
        self.set_joint_goal(solution[self.qadr]);return result

    def hand_intersections(self, data=None, threshold=-0.0005):
        """Check unrelated fingers even where SRDF disables contact pairs."""
        if not self.hand_settings:return []
        data=data if data is not None else self.data;m=self.model;found=[]
        for prefix in ('L','R'):
            digit_geoms={}
            for digit in ('thumb','index','middle','ring','pinky'):
                ids=[]
                for body in range(m.nbody):
                    name=m.body(body).name or ''
                    if not name.startswith(prefix+'_'+digit+'_'):continue
                    ids.extend(g for g in range(m.body_geomadr[body],m.body_geomadr[body]+m.body_geomnum[body]) if m.geom_contype[g])
                digit_geoms[digit]=ids
            for i,digit in enumerate(digit_geoms):
                for other in list(digit_geoms)[i+1:]:
                    for a in digit_geoms[digit]:
                        for b in digit_geoms[other]:
                            dist=mujoco.mj_geomDistance(m,data,a,b,.02,None)
                            if dist<threshold:found.append({'bodies':[m.body(m.geom_bodyid[a]).name,m.body(m.geom_bodyid[b]).name],'distance_m':float(dist)})
        return found

    def set_hand_closure(self,side,amount):
        if not self.hand_settings: raise ValueError('Finger model disabled')
        if side not in SIDES or not math.isfinite(amount) or not 0<=amount<=1: raise ValueError('Closure must be in [0,1]')
        prefix='L_' if side=='left' else 'R_';goal=self.finger_goal.copy()
        for i,name in enumerate(self.finger_primary):
            if name.startswith(prefix):
                key=name[len(prefix):-len('_joint')]
                goal[i]=amount*self.hand_settings['closed'][side][key]
        m=self.model;probe=mujoco.MjData(m);start=self.data.qpos.copy()
        for u in np.linspace(0,1,11):
            probe.qpos[:]=start
            for i,name in enumerate(self.finger_primary):
                if name.startswith(prefix):probe.qpos[self.finger_qadr[i]]=start[self.finger_qadr[i]]+u*(goal[i]-start[self.finger_qadr[i]])
            for name,(parent,mult,offset) in self.finger_mimic.items():
                if name.startswith(prefix):probe.qpos[m.jnt_qposadr[m.joint(name).id]]=mult*probe.qpos[m.jnt_qposadr[m.joint(parent).id]]+offset
            mujoco.mj_forward(m,probe)
            intersections=self.hand_intersections(probe)
            if intersections:raise ValueError('Finger intersection along closure: '+str(intersections[0]))
        self.finger_goal=goal

    def grip(self,side,on):
        i=SIDES.index(side)
        if on and not self.data.eq_active[self.eqids[i]]:
            if self.grip_errors()[i]>.005 or np.max(np.abs(self.data.qvel))>.15: raise ValueError('Re-grip requires corner within 5 mm and low velocity')
        self.data.eq_active[self.eqids[i]]=int(on)

    def step(self):
        if self.fault: raise RuntimeError(self.fault)
        m,d=self.model,self.data
        if self.replay_data is None:
            current=d.ctrl[self.actids]
            d.ctrl[self.actids]=approach(current[:,None],self.goal[:,None],self.settings['control_speed_rad_s'],m.opt.timestep).ravel()
            if self.hand_settings:
                cur=d.ctrl[self.finger_actids];d.ctrl[self.finger_actids]=approach(cur[:,None],self.finger_goal[:,None],self.hand_settings['speed_rad_s'],m.opt.timestep).ravel()
            command={'ctrl':d.ctrl[self.actids].tolist(),'finger_ctrl':d.ctrl[self.finger_actids].tolist(),'gripped':[bool(x) for x in d.eq_active[self.eqids]]}
            self.controls.append(command)
        else:
            if self.replay_index>=len(self.replay_data):
                d.eq_active[self.eqids]=self.replay_terminal_grips
                self.goal=d.ctrl[self.actids].copy();self.finger_goal=d.ctrl[self.finger_actids].copy()
                return False
            command=self.replay_data[self.replay_index];self.replay_index+=1
            d.ctrl[self.actids]=command['ctrl'];d.ctrl[self.finger_actids]=command.get('finger_ctrl',[]);d.eq_active[self.eqids]=command['gripped']
        oldtime=d.time;mujoco.mj_step(m,d)
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all() or d.time<=oldtime:
            self.fault='Simulation diverged or reset';raise RuntimeError(self.fault)
        metrics=self.metrics(False);self.last_metrics=metrics
        if metrics['robot_collisions']:
            self.fault='Robot collision: '+str(metrics['robot_collisions'][0]['bodies']);raise RuntimeError(self.fault)
        if metrics['stretch_ratio']>self.settings['max_stretch_ratio']:
            self.fault=f"Stretch limit exceeded: {metrics['stretch_ratio']:.3f}";raise RuntimeError(self.fault)
        interval=max(1,round(self.settings['record_interval_s']/m.opt.timestep))
        if len(self.controls)%interval==0 and self.replay_data is None:self.capture()
        return True

    def capture(self):
        d=self.data;self.samples.append({'time_s':float(d.time),'joint_positions':dict(zip(JOINTS,d.qpos[self.qadr].tolist())),
            'finger_joint_positions':{n:float(d.qpos[self.model.jnt_qposadr[self.model.joint(n).id]]) for n in self.finger_primary+list(self.finger_mimic)},
            'grasp_xyz_m':[d.site(s+'_grasp').xpos.tolist() for s in SIDES], 'cloth_vertices_m':d.flexvert_xpos.tolist(),
            'metrics':self.metrics()})

    def reset(self):
        mujoco.mj_resetData(self.model,self.data);self.data.qpos[:]=self.initial_qpos;self.data.ctrl[self.actids]=self.initial_qpos[self.qadr];self.data.ctrl[self.finger_actids]=self.initial_qpos[self.finger_qadr]
        self.data.eq_active[self.eqids]=1;mujoco.mj_forward(self.model,self.data);self.goal=self.initial_qpos[self.qadr].copy();self.finger_goal=self.initial_qpos[self.finger_qadr].copy();self.controls=[];self.samples=[];self.replay_data=None;self.replay_index=0;self.fault=None;self.capture()

    def save(self,path):
        # Per-step input format follows the manual cloth recording; sampled state is separate.
        self.capture()  # Include state changes made while paused, including release.
        doc={'version':1,'terminal_gripped':[bool(x) for x in self.data.eq_active[self.eqids]],'kind':'g1_physical_cloth','frame_id':'mujoco_world','timestep':self.model.opt.timestep,
             'robot_config':self.cfg,'cloth_config':self.cloth,'physical_config':self.settings,'controls':self.controls,'samples':self.samples}
        with Path(path).open('x',encoding='utf-8') as f:json.dump(doc,f,allow_nan=False)

    def load(self,path):
        doc=json.loads(Path(path).read_text())
        if doc.get('version')!=1 or doc.get('kind')!='g1_physical_cloth' or doc.get('robot_config')!=self.cfg or doc.get('cloth_config')!=self.cloth or doc.get('physical_config')!=self.settings or doc.get('timestep')!=self.model.opt.timestep: raise ValueError('Recording configuration mismatch')
        commands=doc.get('controls')
        if not isinstance(commands,list):raise ValueError('Invalid controls')
        for item in commands:
            x=np.asarray(item.get('ctrl'),dtype=float);g=item.get('gripped');f=np.asarray(item.get('finger_ctrl',[]),dtype=float)
            if f.shape!=(len(self.finger_primary),) or not np.isfinite(f).all() or np.any(f<self.model.jnt_range[self.finger_jids,0]) or np.any(f>self.model.jnt_range[self.finger_jids,1]):raise ValueError('Invalid finger input')
            if x.shape!=(len(JOINTS),) or not np.isfinite(x).all() or np.any(x<self.limits[:,0]) or np.any(x>self.limits[:,1]) or not isinstance(g,list) or len(g)!=2 or any(type(v) is not bool for v in g):raise ValueError('Invalid recorded input')
        terminal=doc.get('terminal_gripped')
        if not isinstance(terminal,list) or len(terminal)!=2 or any(type(v) is not bool for v in terminal): raise ValueError('Invalid terminal grip state')
        self.reset();self.replay_data=commands;self.replay_terminal_grips=terminal

class App:
    def __init__(self,session):
        import tkinter as tk
        from tkinter import ttk
        from mujoco import viewer
        self.tk=tk;self.ttk=ttk;self.viewer_api=viewer;self.s=session;self.running=False;self.viewer=None
        self.root=tk.Tk();self.root.title('G1 + cloth — physics simulation only');self.root.protocol('WM_DELETE_WINDOW',self.close)
        pane=ttk.Frame(self.root,padding=8);pane.grid(sticky='nsew')
        self.joint_vars={};self.target_vars={};self.rpy_vars={};self.pose_ik=tk.BooleanVar(value=False);self.closure={};self.distance=tk.StringVar(value=str(session.cfg['robot']['near_edge_distance_m']));self.waist=tk.BooleanVar(value=True);self.status=tk.StringVar(value='Paused at initial pose');self.summary=tk.StringVar()
        for i,n in enumerate(JOINTS):
            row=i%9;col=(i//9)*2
            ttk.Label(pane,text=n.replace('_joint','')).grid(row=row,column=col,sticky='w')
            var=tk.StringVar(value=f'{session.goal[i]:.4f}');self.joint_vars[n]=var;ttk.Entry(pane,textvariable=var,width=9).grid(row=row,column=col+1)
        for side_i,side in enumerate(SIDES):
            xyz=session.data.site(side+'_grasp').xpos
            for axis in range(3):
                row=9+axis;col=side_i*2;ttk.Label(pane,text=f'{side} {"XYZ"[axis]} world [m]').grid(row=row,column=col,sticky='w')
                var=tk.StringVar(value=f'{xyz[axis]:.4f}');self.target_vars[side,axis]=var;ttk.Entry(pane,textvariable=var,width=9).grid(row=row,column=col+1)
        ttk.Checkbutton(pane,text='IK: shared waist',variable=self.waist).grid(row=12,column=0,columnspan=2,sticky='w')
        ttk.Label(pane,text='Table distance [m]').grid(row=12,column=2);ttk.Entry(pane,textvariable=self.distance,width=9).grid(row=12,column=3)
        buttons=[('Run / pause',self.toggle),('Reset',self.reset),('Apply joint targets',self.joints),('Solve both-hand IK',self.ik),('Target = hands',self.targets),('Apply distance before run',self.set_distance),('Release left',lambda:self.grip('left',False)),('Release right',lambda:self.grip('right',False)),('Reattach left',lambda:self.grip('left',True)),('Reattach right',lambda:self.grip('right',True)),('Save recording',self.save),('Load and replay',self.load)]
        for i,(label,command) in enumerate(buttons):ttk.Button(pane,text=label,command=command).grid(row=13+i//2,column=(i%2)*2,columnspan=2,sticky='ew',padx=2,pady=1)
        ttk.Label(pane,textvariable=self.status,wraplength=650).grid(row=19,column=0,columnspan=4,sticky='w')
        ttk.Label(pane,textvariable=self.summary,wraplength=650).grid(row=20,column=0,columnspan=4,sticky='w')
        for side_i,side in enumerate(SIDES):
            for axis in range(3):
                row=21+axis;col=side_i*2;ttk.Label(pane,text=f'{side} {("Roll","Pitch","Yaw")[axis]} world [rad]').grid(row=row,column=col,sticky='w')
                value=matrix_rpy(session.data.site(side+'_grasp').xmat.reshape(3,3))[axis];var=tk.StringVar(value=f'{value:.4f}');self.rpy_vars[side,axis]=var;ttk.Entry(pane,textvariable=var,width=9).grid(row=row,column=col+1)
            var=tk.DoubleVar(value=1.);self.closure[side]=var
            ttk.Label(pane,text=side+' hand: open 0 — pinch 1').grid(row=24,column=side_i*2,sticky='w')
            ttk.Scale(pane,from_=0.,to=1.,variable=var,orient='horizontal').grid(row=24,column=side_i*2+1,sticky='ew')
        ttk.Checkbutton(pane,text='IK: constrain palm orientation',variable=self.pose_ik).grid(row=25,column=0,columnspan=2,sticky='w')
        ttk.Button(pane,text='Apply hand closure',command=self.set_closures).grid(row=25,column=2,columnspan=2,sticky='ew')
        self.open_viewer();self.root.after(30,self.tick)

    def open_viewer(self):self.viewer=self.viewer_api.launch_passive(self.s.model,self.s.data)
    def toggle(self):
        if self.s.fault:self.status.set('Reset required: '+self.s.fault);return
        self.running=not self.running;self.status.set('Running' if self.running else 'Paused')
    def reset(self):
        self.running=False
        with self.viewer.lock():self.s.reset()
        for i,n in enumerate(JOINTS):self.joint_vars[n].set(f'{self.s.goal[i]:.4f}')
        for v in self.closure.values():v.set(1.)
        self.targets();self.status.set('Reset; paused')
    def targets(self):
        for side in SIDES:
            site=self.s.data.site(side+'_grasp')
            for axis,value in enumerate(site.xpos):self.target_vars[side,axis].set(f'{value:.4f}')
            for axis,value in enumerate(matrix_rpy(site.xmat.reshape(3,3))):self.rpy_vars[side,axis].set(f'{value:.4f}')
    def joints(self):
        try:
            with self.viewer.lock():self.s.set_joint_goal([float(self.joint_vars[n].get()) for n in JOINTS])
            self.status.set('Joint goal accepted; actuators move when running')
        except (ValueError,RuntimeError) as e:self.status.set('Rejected: '+str(e))
    def ik(self):
        try:
            targets=[[float(self.target_vars[s,i].get()) for i in range(3)] for s in SIDES]
            orientations=np.array([rpy_matrix([float(self.rpy_vars[side,i].get()) for i in range(3)]) for side in SIDES]) if self.pose_ik.get() else None
            with self.viewer.lock():r=self.s.ik(targets,self.waist.get(),orientations)
            if r['success']:
                for i,n in enumerate(JOINTS):self.joint_vars[n].set(f'{self.s.goal[i]:.4f}')
                self.status.set('IK accepted; actuator targets updated')
            else:self.status.set('IK rejected; previous goal retained: '+r['reason']+' '+str(r.get('contacts',[])))
        except (ValueError,RuntimeError) as e:self.status.set('IK rejected: '+str(e))
    def set_hand_closure(self,side,amount):
        if not self.hand_settings: raise ValueError('Finger model disabled')
        if side not in SIDES or not math.isfinite(amount) or not 0<=amount<=1: raise ValueError('Closure must be in [0,1]')
        prefix='L_' if side=='left' else 'R_';goal=self.finger_goal.copy()
        for i,name in enumerate(self.finger_primary):
            if name.startswith(prefix):
                key=name[len(prefix):-len('_joint')]
                goal[i]=amount*self.hand_settings['closed'][side][key]
        m=self.model;probe=mujoco.MjData(m);start=self.data.qpos.copy()
        for u in np.linspace(0,1,11):
            probe.qpos[:]=start
            for i,name in enumerate(self.finger_primary):
                if name.startswith(prefix):probe.qpos[self.finger_qadr[i]]=start[self.finger_qadr[i]]+u*(goal[i]-start[self.finger_qadr[i]])
            for name,(parent,mult,offset) in self.finger_mimic.items():
                if name.startswith(prefix):probe.qpos[m.jnt_qposadr[m.joint(name).id]]=mult*probe.qpos[m.jnt_qposadr[m.joint(parent).id]]+offset
            mujoco.mj_forward(m,probe)
            intersections=self.hand_intersections(probe)
            if intersections:raise ValueError('Finger intersection along closure: '+str(intersections[0]))
        self.finger_goal=goal

    def set_closures(self):
        previous=self.s.finger_goal.copy()
        try:
            for side in SIDES:self.s.set_hand_closure(side,self.closure[side].get())
            self.status.set('Finger motor targets set; move while running; cloth constraint remains active')
        except ValueError as e:
            self.s.finger_goal=previous;self.status.set('Hand target rejected: '+str(e))
    def grip(self,side,on):
        try:
            with self.viewer.lock():self.s.grip(side,on)
            self.status.set(side+(' reattached' if on else ' released'))
        except ValueError as e:self.status.set(str(e))
    def set_distance(self):
        if self.s.data.time>0 or self.running:self.status.set('Reset and pause before changing base position');return
        try:
            dist=float(self.distance.get())
            if not math.isfinite(dist) or dist<0:raise ValueError('Invalid distance')
            cfg=copy.deepcopy(self.s.cfg);cfg['robot']['near_edge_distance_m']=dist;cfg['robot']['base_x_m']=None
            replacement=PhysicalSession(cfg,self.s.cloth,self.s.settings)
            self.viewer.close();self.s=replacement;self.open_viewer();self.targets();self.status.set('Distance set; paused')
        except (ValueError,RuntimeError,OSError) as e:self.status.set('Distance rejected: '+str(e))
    def save(self):
        from tkinter import filedialog
        self.running=False;path=filedialog.asksaveasfilename(defaultextension='.json',filetypes=[('JSON','*.json')])
        if path:
            try:
                with self.viewer.lock():self.s.save(path)
                self.status.set('Saved '+path)
            except (OSError,ValueError) as e:self.status.set('Save failed: '+str(e))
    def load(self):
        from tkinter import filedialog
        self.running=False;path=filedialog.askopenfilename(filetypes=[('JSON','*.json')])
        if path:
            try:
                with self.viewer.lock():self.s.load(path)
                self.running=True;self.status.set('Replaying recorded controls')
            except (OSError,ValueError,TypeError,AttributeError) as e:self.status.set('Load failed: '+str(e))
    def tick(self):
        if self.viewer is None or not self.viewer.is_running():self.close();return
        if self.running:
            try:
                with self.viewer.lock():
                    for _ in range(20):
                        if not self.s.step():self.running=False;self.status.set('Replay complete');break
            except RuntimeError as e:self.running=False;self.status.set('Stopped: '+str(e))
        try:
            with self.viewer.lock():m=self.s.metrics()
            col=m['robot_collisions'];self.summary.set(('t {:.2f}s | coverage {:.1%} | stretch {:.3f}'+(' WARNING' if m['stretch_ratio']>1.1 else '')+' | hands {:.3f}m\nconstraint error {} m | force {} N | grip {}\nrobot collisions {} | cloth/table contacts {}\ncloth/robot deepest {} m').format(m['time_s'],m['coverage_fraction'],m['stretch_ratio'],m['hand_distance_m'],[round(x,4) for x in m['grip_error_m']],[round(x,2) for x in m['grip_force_n']],m['gripped'],col[:2],m['table_cloth_contacts'],round(min((x['distance_m'] for x in m['cloth_robot_contacts']),default=0.),5)))
        except (ValueError,RuntimeError) as e:self.running=False;self.status.set('Stopped: '+str(e))
        with self.viewer.lock():
            scene=self.viewer.user_scn;scene.ngeom=2
            for i,side in enumerate(SIDES):
                xyz=self.s.data.site(side+'_grasp').xpos.copy()
                mujoco.mjv_initGeom(scene.geoms[i],mujoco.mjtGeom.mjGEOM_SPHERE,np.array([.005,0,0]),xyz,np.eye(3).ravel(),np.array([1.,.2,1.,1.],dtype=np.float32))
        self.viewer.sync();self.root.after(30,self.tick)
    def close(self):
        self.running=False
        if self.viewer is not None:self.viewer.close();self.viewer=None
        self.root.destroy()


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--config',default='simulation/config/g1_measured.yaml');parser.add_argument('--physical',default='simulation/config/g1_hand_grasp.yaml');parser.add_argument('--distance',type=float,default=.40);args=parser.parse_args()
    if not math.isfinite(args.distance) or args.distance<0:parser.error('invalid distance')
    cfg,cloth=parse_inputs(args.config);cfg['robot']['near_edge_distance_m']=args.distance;cfg['robot']['base_x_m']=None
    settings=yaml.safe_load(Path(args.physical).read_text());app=App(PhysicalSession(cfg,cloth,settings));app.root.mainloop()
if __name__=='__main__':main()
