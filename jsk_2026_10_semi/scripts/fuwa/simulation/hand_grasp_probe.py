#!/usr/bin/env python3
"""Can the Inspire DFQ hand pick a flat cloth corner by closing its fingers? (MuJoCo, SIMULATION ONLY)

One floating left hand (the URDF hand subtree mounted on a kinematic "wrist" mocap
body) above the near-left corner of a cloth lying on a surface. It follows the
perceived-pick stages of motion/cloth_pick_stages.py:

  PREGRASP (pad approach_m above the grasp point) -> DESCEND (pad clearance_m above
  the cloth) -> GRASP (close the 6 finger motors to the g1_hand_control positions)
  -> LIFT (straight up) -> HOLD.

The grasp point is the wrist-frame pad offset (config/spread_walk.yaml offsets,
0.245 m) placed inset_side/inset_depth onto the cloth. There is NO connect/weld
between hand and cloth: the cloth rises only through finger contact and friction.

Outcome per case: how high the grasped corner region rose compared with the hand.
Physical parameters (finger friction, motor force, cloth stiffness) are NOT
measured; the sweep shows how the answer depends on them.

  DISPLAY=:97 MUJOCO_GL=glfw simulation/.venv/bin/python simulation/hand_grasp_probe.py
"""
import argparse
import copy
import itertools
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from simulate_g1_cloth import parse_inputs, source_robot  # noqa: E402

PRIMARY = ('thumb_proximal_yaw', 'thumb_proximal_pitch', 'index_proximal', 'middle_proximal',
           'ring_proximal', 'pinky_proximal')   # order of motion/g1_hand_control.py


# Wrist frame of the Inspire DFQ hand (measured from the URDF): fingers along +x,
# palm normal -y (fingers curl toward -y), index finger on +z, pinky on -z, thumb on +z.
ORIENTATIONS = {   # name: (finger direction, palm normal) in the world / pelvis frame
    'config_identity': ((1, 0, 0), (0, -1, 0)),   # spread_walk/spread_measured wrist_orientation_xyzw [0,0,0,1]
    'palm_down': ((1, 0, 0), (0, 0, -1)),
    'fingers_down_palm_robot': ((0, 0, -1), (-1, 0, 0)),
    'fingers_down_palm_forward': ((0, 0, -1), (1, 0, 0)),
}


def wrist_rotation(name):
    x = np.asarray(ORIENTATIONS[name][0], float); y = -np.asarray(ORIENTATIONS[name][1], float)
    return np.column_stack([x, y, np.cross(x, y)])


def mat_quat(m):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(m, float).reshape(9)); return q


def build(case, cfg, robot_cfg):
    mjcf, assets, _, _ = source_robot(robot_cfg)
    hand = mjcf.find(".//body[@name='L_hand_base_link']")
    default = mjcf.find('default')
    c = cfg['cloth']; s = cfg['surface']
    root = ET.Element('mujoco', model='hand_grasp_probe')
    ET.SubElement(root, 'compiler', angle='radian', fusestatic='false')
    ET.SubElement(root, 'option', timestep=str(cfg['timestep']), gravity='0 0 -9.81', integrator='implicitfast',
                  cone='elliptic', noslip_iterations=str(cfg.get('noslip_iterations', 0)))
    ET.SubElement(root, 'size', memory='400M')
    vis = ET.SubElement(root, 'visual'); ET.SubElement(vis, 'global', offwidth='960', offheight='720')
    if default is not None:
        root.append(default)
    asset = mjcf.find('asset')
    if asset is not None:
        root.append(asset)
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', pos='0 0 2', dir='0 0 -1')
    ET.SubElement(world, 'geom', name='floor', type='plane', size='2 2 .1', rgba='.4 .4 .4 1')
    top = s['height']
    # Surface: cloth corner at the origin, cloth toward +x (away from the robot) and -y (to the right).
    ET.SubElement(world, 'geom', name='surface', type='box', size=f'.40 .40 {top / 2}', pos=f'.20 -.20 {top / 2}',
                  friction=f'{s["friction"]} .005 .0001', rgba='.55 .38 .2 1')
    n = c['grid']
    sp = c['size'] / (n - 1)
    z = top + c['radius'] + 1e-4
    flex = ET.SubElement(world, 'flexcomp', name='cloth', type='grid', count=f'{n} {n} 1',
                         spacing=f'{sp} {sp} .1', pos=f'{c["size"] / 2} {-c["size"] / 2} {z}',
                         mass=str(c['mass']), radius=str(c['radius']), dim='2', rgba='.2 .55 .9 1')
    ET.SubElement(flex, 'contact', selfcollide='none', friction=f'{case["cloth_friction"]} .005 .0001',
                  solref=f'{cfg["cloth_solref"]} 1', solimp='.95 .99 .001', condim='4' if case['condim4'] else '3')
    ET.SubElement(flex, 'elasticity', young=str(c['young']), poisson=str(c['poisson']),
                  thickness=str(c['thickness']), damping=str(c['damping']), elastic2d='both')
    mount = ET.SubElement(world, 'body', name='wrist', mocap='true', pos='0 0 1')
    mount.append(hand)
    # Finger collision: rubber-like pads (friction is a sweep parameter).
    for body in hand.iter('body'):
        for g in body.findall('geom'):
            if g.get('contype', '1') != '0' or g.get('conaffinity', '1') != '0':
                g.set('friction', f'{case["finger_friction"]} .005 .0001')
                g.set('condim', '4' if case['condim4'] else '3')
    # Hand parts must not collide with each other (their convex hulls overlap at the knuckles).
    names = [b.get('name') for b in hand.iter('body')]
    contact = ET.SubElement(root, 'contact')
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ET.SubElement(contact, 'exclude', body1=a, body2=b)
    for j in hand.iter('joint'):   # small finger links: reflected motor inertia and damping for stability
        j.set('armature', str(cfg.get('finger_armature', 0.001))); j.set('damping', str(cfg.get('finger_damping', 0.01)))
    eq = ET.SubElement(root, 'equality')
    act = ET.SubElement(root, 'actuator')
    src = ET.parse(Path(robot_cfg['model']['description_dir']).expanduser() / robot_cfg['model']['urdf_name']).getroot()
    for j in src.findall('joint'):
        name = j.get('name', '')
        if not name.startswith('L_') or j.get('type') != 'revolute':
            continue
        mimic = j.find('mimic')
        if mimic is not None:
            ET.SubElement(eq, 'joint', joint1=name, joint2=mimic.get('joint'),
                          polycoef=f'{mimic.get("offset", "0")} {mimic.get("multiplier", "1")} 0 0 0')
    for p in PRIMARY:
        ET.SubElement(act, 'position', name=p, joint=f'L_{p}_joint', kp=str(case['finger_kp']),
                      kv=str(case['finger_kp'] * .05), forcerange=f'-{case["finger_torque"]} {case["finger_torque"]}')
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'), assets)
    return model, mujoco.MjData(model)


def run_case(case, cfg, robot_cfg, out=None, renderer_box=None):
    model, data = build(case, cfg, robot_cfg)
    pick = cfg['pick']; c = cfg['cloth']; top = cfg['surface']['height']
    R = wrist_rotation(case['orientation'])
    pad_local = np.asarray(cfg['pad_offset_m'])
    cloth_top = top + 2 * c['radius']
    grasp = np.array([pick['inset_depth_m'], -pick['inset_side_m'], cloth_top + case['clearance_m']])
    mid = model.body_mocapid[model.body('wrist').id]
    data.mocap_quat[mid] = mat_quat(R)

    def put(pad):
        data.mocap_pos[mid] = np.asarray(pad) - R @ pad_local
    hand_geoms = [g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith('L_')
                  and model.geom_contype[g] and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]

    def lowest():
        mujoco.mj_forward(model, data)
        z = []
        for g in hand_geoms:
            i = model.geom_dataid[g]
            v = model.mesh_vert[model.mesh_vertadr[i]:model.mesh_vertadr[i] + model.mesh_vertnum[i]]
            z.append(float(np.min(data.geom_xpos[g][2] + v @ data.geom_xmat[g].reshape(3, 3)[2])))
        return min(z)
    put(grasp)
    low = lowest()
    if case['placement'] == 'lowest_gap':   # lower the hand until its lowest point is gap above the cloth
        grasp[2] += cloth_top + case['clearance_m'] - low
        put(grasp); low = lowest()
    verts0 = None
    act = np.zeros(model.nu)
    closed = np.asarray(cfg['closed_positions'])
    cid = model.flex_vertbodyid
    frames = []

    def step_phase(seconds, pad_fn=None, act_fn=None):
        nonlocal verts0, bad0
        k = max(1, int(round(seconds / model.opt.timestep)))
        for i in range(k):
            u = (i + 1) / k
            if pad_fn is not None:
                put(pad_fn(u))
            if act_fn is not None:
                data.ctrl[:] = act_fn(u)
            mujoco.mj_step(model, data)
            # MuJoCo silently resets the state on a bad acceleration: treat it as a failure, never as a result.
            if data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number > bad0 or not np.isfinite(data.qpos).all():
                raise FloatingPointError(f'simulation unstable at t={data.time:.3f}')

    pre = grasp + [0, 0, pick['approach_m']]
    put(pre); data.ctrl[:] = 0; mujoco.mj_forward(model, data)
    bad0 = 10 ** 9
    step_phase(0.3)                                     # cloth settles on the surface
    bad0 = data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number   # resets while settling are not results
    verts0 = data.flexvert_xpos.copy()
    corner = int(np.argmin(np.linalg.norm(verts0[:, :2] - [0., 0.], axis=1)))
    near = np.flatnonzero(np.linalg.norm(verts0[:, :2] - grasp[:2], axis=1) < 0.04)  # cloth under the pad
    put(pre); mujoco.mj_forward(model, data)
    step_phase(1.0, pad_fn=lambda u: pre + (grasp - pre) * u)          # DESCEND
    snap(out, renderer_box, model, data, case, 'descend', frames)
    step_phase(cfg['close_s'], act_fn=lambda u: closed * u)             # GRASP
    step_phase(0.3, act_fn=lambda u: closed)
    snap(out, renderer_box, model, data, case, 'closed', frames)
    v_closed = data.flexvert_xpos.copy()
    lift = grasp + [0, 0, cfg['lift_m']]
    step_phase(cfg['lift_m'] / cfg['lift_speed_m_s'], pad_fn=lambda u: grasp + (lift - grasp) * u)  # LIFT
    step_phase(0.5)                                                      # HOLD
    snap(out, renderer_box, model, data, case, 'lifted', frames)
    v = data.flexvert_xpos
    rise_near = float(np.max(v[near, 2] - verts0[near, 2]))
    rise_corner = float(v[corner, 2] - verts0[corner, 2])
    lifted_frac = float(np.mean(v[:, 2] - verts0[:, 2] > 0.03))
    contacts = sum(1 for i in range(data.ncon)
                   if (model.geom_bodyid[data.contact[i].geom1] > 0 and model.body(model.geom_bodyid[data.contact[i].geom1]).name.startswith('L_'))
                   or (model.geom_bodyid[data.contact[i].geom2] > 0 and model.body(model.geom_bodyid[data.contact[i].geom2]).name.startswith('L_')))
    held = rise_near > 0.7 * cfg['lift_m']
    return {**case, 'held': held, 'rise_under_pad_m': round(rise_near, 4), 'rise_corner_m': round(rise_corner, 4),
            'lifted_fraction': round(lifted_frac, 3), 'hand_contacts_after_hold': contacts,
            'closed_pull_m': round(float(np.max(np.linalg.norm(v_closed[near, :2] - verts0[near, :2], axis=1))), 4),
            'open_hand_lowest_minus_cloth_m': round(low - cloth_top, 4), 'pad_above_cloth_m': round(float(grasp[2] - cloth_top), 4)}


def snap(out, box, model, data, case, label, frames):
    if out is None or box is None:
        return
    if box.get('r') is None or box.get('model') is not model:
        if box.get('r') is not None:
            box['r'].close()
        box['r'] = mujoco.Renderer(model, 360, 480); box['model'] = model
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.05, -0.04, 0.75]; cam.distance = 0.55; cam.azimuth = 215; cam.elevation = -20
    r = box['r']; r.update_scene(data, camera=cam)
    from PIL import Image, ImageDraw
    im = Image.fromarray(r.render()); ImageDraw.Draw(im).text((6, 6), f"{case['id']} {label}", fill=(255, 255, 255))
    path = Path(out) / f"{case['id']}_{label}.png"; im.save(path); frames.append(path)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default='simulation/config/hand_grasp_probe.yaml')
    p.add_argument('--output', default='simulation/results/hand_grasp_probe')
    p.add_argument('--only', help='comma-separated case ids')
    args = p.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text())
    robot_cfg, _ = parse_inputs(cfg['robot_config'])
    out = Path(args.output); out.mkdir(parents=True, exist_ok=True)
    keys = ['orientation', 'placement', 'clearance_m', 'finger_friction', 'finger_torque']
    cases = [{**cfg['base_case'], **c} for c in cfg.get('cases', [])]
    sweep = cfg.get('sweep') or {}
    for i, values in enumerate(itertools.product(*(sweep[k] for k in sweep)) if sweep else []):
        cases.append({**cfg['base_case'], **dict(zip(sweep, values)), 'id': 's%02d' % i})
    if args.only:
        wanted = set(args.only.split(','))
        cases = [c for c in cases if c['id'] in wanted]
    box = {}
    results = []
    for case in cases:
        try:
            r = run_case(case, cfg, robot_cfg, out if case['id'] in cfg.get('render_ids', []) or args.only else None, box)
        except Exception as exc:  # report and continue the sweep
            r = {**case, 'held': None, 'error': f'{type(exc).__name__}: {exc}'}
        results.append(r)
        print(json.dumps({k: r.get(k) for k in ['id', *keys, 'held', 'rise_under_pad_m', 'rise_corner_m',
                                                 'lifted_fraction', 'closed_pull_m',
                                                 'open_hand_lowest_minus_cloth_m', 'pad_above_cloth_m', 'error'] if k in r or k == 'id'}),
              flush=True)
    (out / 'summary.json').write_text(json.dumps({'config': cfg, 'results': results}, indent=1))


if __name__ == '__main__':
    main()
