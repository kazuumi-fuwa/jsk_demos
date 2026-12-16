"""Position-only fixed-base G1 arm IK. No ROS, actuator, or robot commands."""
import numpy as np
import mujoco

ARM_NAMES = tuple(f'{side}_{joint}_joint' for side in ('left','right') for joint in
                  ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw'))

WAIST_NAMES = ('waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint')

def joint_indices(model):
    joints=[model.joint(n).id for n in ARM_NAMES]
    return np.array([model.jnt_qposadr[j] for j in joints]),np.array([model.jnt_dofadr[j] for j in joints]),np.array(joints)


def positions(data):
    return np.array([data.site('left_grasp').xpos.copy(), data.site('right_grasp').xpos.copy()])


def collisions(model,data,margin=0.):
    """Return collision-geometry contacts; missing URDF shapes remain unmodelled."""
    found=[]
    for c in data.contact[:data.ncon]:
        if c.dist >= margin: continue
        g1,g2=int(c.geom1),int(c.geom2)
        if g1<0 or g2<0: continue
        b1,b2=int(model.geom_bodyid[g1]),int(model.geom_bodyid[g2])
        n1=model.body(b1).name or 'world';n2=model.body(b2).name or 'world'
        t1=model.geom(g1).name or '';t2=model.geom(g2).name or ''
        if 'table' in (t1,t2) and b1!=b2: kind='table'
        elif b1 and b2 and b1!=b2: kind='self'
        else: continue
        found.append({'kind':kind,'bodies':[n1,n2],'geoms':[t1,t2],'distance_m':float(c.dist)})
    return found


def solve(model, initial_qpos, targets, settings):
    """Damped least squares, both positions together; keeps initial on rejection."""
    target=np.asarray(targets,dtype=float)
    if target.shape!=(2,3) or not np.isfinite(target).all(): raise ValueError('Expected two finite XYZ targets')
    qa,da,joints=joint_indices(model); data=mujoco.MjData(model); data.qpos[:]=initial_qpos
    tol=settings['position_tolerance_m']; damp=settings['damping']; maxstep=settings['max_step_rad']
    best=np.inf; best_err=None; limits=model.jnt_range[joints]
    for iteration in range(settings['max_iterations']):
        mujoco.mj_forward(model,data); current=positions(data); err=(target-current).reshape(-1)
        errors=np.linalg.norm(target-current,axis=1)
        norm=float(np.max(errors))
        if norm<best: best=norm; best_err=errors.copy()
        if norm<=tol:
            contacts=collisions(model,data,settings['collision_margin_m'])
            if contacts:
                return {'success':False,'reason':'collision at IK solution','errors_m':errors.tolist(),'contacts':contacts,'iterations':iteration},None
            # Check interpolated joint-space path; these are discrete samples only.
            for u in np.linspace(0,1,31):
                probe=mujoco.MjData(model); probe.qpos[:]=initial_qpos
                probe.qpos[qa]=initial_qpos[qa]+u*(data.qpos[qa]-initial_qpos[qa]); mujoco.mj_forward(model,probe)
                contacts=collisions(model,probe,settings['collision_margin_m'])
                if contacts:
                    return {'success':False,'reason':'collision along sampled joint path','errors_m':errors.tolist(),'contacts':contacts,'iterations':iteration},None
            return {'success':True,'reason':'position-only IK; sampled collision check', 'errors_m':errors.tolist(),
                    'contacts':[],'iterations':iteration,'joint_positions':dict(zip(ARM_NAMES,data.qpos[qa].tolist())),
                    'hand_separation_m':float(np.linalg.norm(current[0]-current[1])),
                    'near_joint_limits':[ARM_NAMES[i] for i in range(len(joints)) if min(data.qpos[qa[i]]-limits[i,0],limits[i,1]-data.qpos[qa[i]])<.05]},data.qpos.copy()
        jac=np.zeros((6,model.nv)); dummy=np.zeros((3,model.nv))
        for side in range(2): mujoco.mj_jacSite(model,data,jac[3*side:3*side+3],dummy,model.site(('left','right')[side]+'_grasp').id)
        j=jac[:,da]; dq=j.T@np.linalg.solve(j@j.T+(damp*damp)*np.eye(6),err)
        peak=np.max(np.abs(dq))
        if peak>maxstep: dq*=maxstep/peak
        data.qpos[qa]=np.clip(data.qpos[qa]+dq,limits[:,0]+1e-6,limits[:,1]-1e-6)
    return {'success':False,'reason':'position-only IK did not converge within iteration budget',
            'errors_m':best_err.tolist() if best_err is not None else None,'contacts':[],
            'iterations':settings['max_iterations']},None


def site_orientations(data):
    return np.array([data.site(name+'_grasp').xmat.reshape(3,3).copy() for name in ('left','right')])


def rotation_error(target,current):
    """World-frame rotation vector taking current orientation to target."""
    matrix=np.ascontiguousarray(target @ current.T).reshape(9)
    quat=np.zeros(4); velocity=np.zeros(3)
    mujoco.mju_mat2Quat(quat,matrix)
    mujoco.mju_quat2Vel(velocity,quat,1.0)
    return velocity


def solve_configured(model, initial_qpos, targets, settings, active=(0,1), orientations=None):
    """Position or position+orientation IK; only active arms move; reject sampled collisions."""
    target=np.asarray(targets,dtype=float)
    active=tuple(active)
    if target.shape!=(2,3) or not np.isfinite(target).all() or not active or any(i not in (0,1) for i in active):
        raise ValueError('Expected finite XYZ targets and one or both arms')
    if orientations is not None:
        orientations=np.asarray(orientations,dtype=float)
        if orientations.shape!=(2,3,3) or not np.isfinite(orientations).all(): raise ValueError('Expected two orientation matrices')
        for R in orientations:
            if not np.allclose(R.T@R,np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(R),1.,atol=1e-5): raise ValueError('Invalid rotation matrix')
    qa,da,joints=joint_indices(model)
    indices=np.array([i for i in range(14) if i//7 in active]); qa=qa[indices]; da=da[indices]; joints=joints[indices]
    data=mujoco.MjData(model);data.qpos[:]=initial_qpos
    limits=model.jnt_range[joints];tol=settings['position_tolerance_m'];otol=settings.get('orientation_tolerance_rad',.10)
    if not np.isfinite(otol) or otol<=0: raise ValueError('Invalid orientation tolerance')
    weight=settings.get('orientation_weight_m_per_rad',.15)
    if not np.isfinite(weight) or weight<=0: raise ValueError('Invalid orientation weight')
    best=np.inf;best_errors=None;best_orientation=None
    mode='pose' if orientations is not None else 'position'
    for iteration in range(settings['max_iterations']):
        mujoco.mj_forward(model,data); current=positions(data); curr_rot=site_orientations(data)
        poserr=target-current; errors=np.linalg.norm(poserr,axis=1)
        rerr=np.array([rotation_error(orientations[i],curr_rot[i]) for i in range(2)]) if orientations is not None else None
        orierr=np.linalg.norm(rerr,axis=1) if rerr is not None else None
        score=float(np.max(errors[list(active)])) + (weight*float(np.max(orierr[list(active)])) if orierr is not None else 0)
        if score<best: best=score;best_errors=errors.copy();best_orientation=orierr.copy() if orierr is not None else None
        if all(errors[i]<=tol and (orierr is None or orierr[i]<=otol) for i in active):
            for u in np.linspace(0,1,31):
                probe=mujoco.MjData(model);probe.qpos[:]=initial_qpos
                probe.qpos[qa]=initial_qpos[qa]+u*(data.qpos[qa]-initial_qpos[qa]);mujoco.mj_forward(model,probe)
                contacts=collisions(model,probe,settings['collision_margin_m'])
                if contacts:
                    return {'success':False,'reason':'collision at solution' if u==1 else 'collision along sampled joint path',
                            'errors_m':errors.tolist(),'orientation_errors_rad':orierr.tolist() if orierr is not None else None,
                            'contacts':contacts,'path_fraction':float(u),'iterations':iteration,'mode':mode},None
            return {'success':True,'reason':'IK succeeded; sampled joint path collision check',
                    'errors_m':errors.tolist(),'orientation_errors_rad':orierr.tolist() if orierr is not None else None,
                    'contacts':[],'iterations':iteration,'mode':mode,
                    'joint_positions':dict(zip(ARM_NAMES,[float(data.qpos[x]) for x in joint_indices(model)[0]])),
                    'hand_separation_m':float(np.linalg.norm(current[0]-current[1])),
                    'near_joint_limits':[ARM_NAMES[indices[i]] for i in range(len(joints)) if min(data.qpos[qa[i]]-limits[i,0],limits[i,1]-data.qpos[qa[i]])<.05]},data.qpos.copy()
        rows=[];err=[]
        for side in active:
            jp=np.zeros((3,model.nv));jr=np.zeros((3,model.nv))
            mujoco.mj_jacSite(model,data,jp,jr,model.site(('left','right')[side]+'_grasp').id)
            rows.append(jp[:,da]);err.extend(poserr[side])
            if rerr is not None: rows.append(weight*jr[:,da]);err.extend(weight*rerr[side])
        j=np.vstack(rows);err=np.asarray(err); damp=settings['damping']
        dq=j.T@np.linalg.solve(j@j.T+damp*damp*np.eye(len(err)),err)
        peak=np.max(np.abs(dq));maxstep=settings['max_step_rad']
        if peak>maxstep:dq*=maxstep/peak
        data.qpos[qa]=np.clip(data.qpos[qa]+dq,limits[:,0]+1e-6,limits[:,1]-1e-6)
    return {'success':False,'reason':'IK did not converge within iteration budget','mode':mode,
            'errors_m':best_errors.tolist() if best_errors is not None else None,
            'orientation_errors_rad':best_orientation.tolist() if best_orientation is not None else None,
            'contacts':[],'iterations':settings['max_iterations']},None


def solve_wrist(model, initial_qpos, seed_qpos, targets, settings, active=(0,), waist_mode='arm_only', orientations=None, site_suffix='wrist', posture_weight=0.0, waist_bounds=None):
    """Wrist or grasp-site IK with shared waist; validate path from initial state."""
    if site_suffix not in ('wrist','grasp'): raise ValueError('Invalid site suffix')
    active=tuple(active)
    if not active or len(set(active)) != len(active) or any(i not in (0,1) for i in active): raise ValueError('Invalid active arms')
    waist={'arm_only':(), 'arm_with_waist_pitch':(WAIST_NAMES[2],), 'arm_with_waist':WAIST_NAMES}.get(waist_mode)
    if waist is None: raise ValueError('Invalid waist mode')
    names=[name for i in active for name in ARM_NAMES[i*7:(i+1)*7]]+list(waist)
    joints=np.array([model.joint(name).id for name in names]); qa=model.jnt_qposadr[joints]; da=model.jnt_dofadr[joints]
    limits=model.jnt_range[joints].copy()
    if waist_bounds is not None:
        for i,name in enumerate(names):
            if name in waist_bounds:
                bounds=np.asarray(waist_bounds[name],dtype=float)
                if bounds.shape!=(2,) or not np.isfinite(bounds).all() or bounds[0]>=bounds[1]: raise ValueError('Invalid waist bounds')
                limits[i]=[max(limits[i,0],bounds[0]),min(limits[i,1],bounds[1])]
                if limits[i,0]>=limits[i,1] or not limits[i,0]<=initial_qpos[qa[i]]<=limits[i,1]: raise ValueError('Waist outside configured limits')
    if not np.isfinite(posture_weight) or posture_weight<0: raise ValueError('Invalid posture weight')
    target=np.asarray(targets,dtype=float)
    if target.shape!=(2,3) or not np.isfinite(target).all(): raise ValueError('Invalid targets')
    if orientations is not None:
        orientations=np.asarray(orientations,dtype=float)
        if orientations.shape!=(2,3,3) or any(not np.allclose(r.T@r,np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(r),1.,atol=1e-5) for r in orientations): raise ValueError('Invalid orientations')
    data=mujoco.MjData(model);data.qpos[:]=initial_qpos;data.qpos[qa]=np.clip(seed_qpos[qa],limits[:,0],limits[:,1])
    best=float('inf'); best_result=None; weight=settings.get('orientation_weight_m_per_rad',.15)
    for iteration in range(settings['max_iterations']):
        mujoco.mj_forward(model,data)
        xyz=np.array([data.site(side+'_'+site_suffix).xpos.copy() for side in ('left','right')])
        rot=np.array([data.site(side+'_'+site_suffix).xmat.reshape(3,3).copy() for side in ('left','right')])
        pe=np.linalg.norm(target-xyz,axis=1)
        re=np.array([rotation_error(orientations[i],rot[i]) for i in range(2)]) if orientations is not None else None
        oe=np.linalg.norm(re,axis=1) if re is not None else None
        score=max(pe[list(active)])+(weight*max(oe[list(active)]) if oe is not None else 0)
        if score<best:
            best=score; best_result={'errors_m':pe.tolist(),'orientation_errors_rad':oe.tolist() if oe is not None else None,
                    'joint_positions':{name:float(data.qpos[model.jnt_qposadr[model.joint(name).id]]) for name in ARM_NAMES+WAIST_NAMES},
                    'actual_xyz_m':xyz.tolist(),'contacts':collisions(model,data,settings['collision_margin_m']),'iterations':iteration}
        if all(pe[i]<=settings['position_tolerance_m'] and (oe is None or oe[i]<=settings.get('orientation_tolerance_rad',.1)) for i in active):
            best_result={'errors_m':pe.tolist(),'orientation_errors_rad':oe.tolist() if oe is not None else None,
                    'joint_positions':{name:float(data.qpos[model.jnt_qposadr[model.joint(name).id]]) for name in ARM_NAMES+WAIST_NAMES},
                    'actual_xyz_m':xyz.tolist(),'contacts':collisions(model,data,settings['collision_margin_m']),'iterations':iteration}
            for u in np.linspace(0,1,31):
                probe=mujoco.MjData(model);probe.qpos[:]=initial_qpos;probe.qpos[qa]=initial_qpos[qa]+u*(data.qpos[qa]-initial_qpos[qa]);mujoco.mj_forward(model,probe)
                contacts=collisions(model,probe,settings['collision_margin_m'])
                if contacts:
                    best_result.update(success=False,reason='collision along sampled joint path',contacts=contacts,path_fraction=float(u))
                    return best_result,None
            best_result.update(success=True,reason='IK succeeded; 31 path samples checked',contacts=[])
            return best_result,data.qpos.copy()
        rows=[];err=[]
        for side in active:
            jp=np.zeros((3,model.nv));jr=np.zeros((3,model.nv));mujoco.mj_jacSite(model,data,jp,jr,model.site(('left','right')[side]+'_'+site_suffix).id)
            rows.append(jp[:,da]);err.extend(target[side]-xyz[side])
            if re is not None: rows.append(weight*jr[:,da]);err.extend(weight*re[side])
        j=np.vstack(rows);err=np.asarray(err);damp=settings['damping'];inv=np.linalg.solve(j@j.T+damp*damp*np.eye(len(err)),np.eye(len(err)));pinv=j.T@inv;dq=pinv@err
        if posture_weight:
            reference=initial_qpos[qa].copy()
            for i,name in enumerate(names):
                if name in WAIST_NAMES: reference[i]=np.clip(0.,limits[i,0],limits[i,1])
            dq+=posture_weight*(np.eye(len(qa))-pinv@j)@(reference-data.qpos[qa])
        peak=np.max(np.abs(dq));maxstep=settings['max_step_rad']
        if peak>maxstep: dq*=maxstep/peak
        data.qpos[qa]=np.clip(data.qpos[qa]+dq,limits[:,0]+1e-6,limits[:,1]-1e-6)
    best_result.update(success=False,reason='IK did not converge')
    return best_result,None
