#!/usr/bin/env python3
"""Can the hand hold a cloth whose near edge hangs over the edge of the stand? (MuJoCo, SIMULATION ONLY)

One floating left hand, fingers forward, in one of two ways:
  roll 0    palm inward, as in the present pick: from the side, fingers beside and behind the cloth
  roll -90  palm up: from below, the lower end of the cloth comes to lie on the palm
It closes below the stand's top, pulls back until it is clear of the stand and lifts. Nothing fixes the
cloth to the hand. "Held" means that the cloth is still in the hand after the lift and a sideways shake.

  python3 simulation/hanging_edge_grasp.py                       every case of the sweep, in parallel
  python3 simulation/hanging_edge_grasp.py --case -90 0.16 0.12 -0.07 -0.15 --picture out.png

A case is: roll [deg], overhang, wrist-to-cloth distance (x), side edge of the cloth beside the wrist
(y, left positive), wrist below the stand's top (z), all in metres. Friction, finger force and the cloth's
stiffness are assumptions. With --accurate (friction without creep) the cloth is lost, see HANGING_EDGE_GRASP.md.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

os.environ.setdefault('MUJOCO_GL', 'egl')
import numpy as np  # noqa: E402

from cloth_physics import FINGERS, HERE, mujoco  # noqa: E402
from simulate_g1_cloth import parse_inputs, source_robot  # noqa: E402

TOP, BOARD = .70, .03                 # stand height, thickness of its top
# The left half of the cloth. Its full length: the part on the stand holds the hanging part.
LENGTH, WIDTH, SPACING, MASS = .56, .28, .028, .05     # 2 cm diverges at this time step
CLOSED = (.3, .6, 1.7, 1.7, 1.7, 1.7)
AXES = ('x', 'y', 'z')
CENTRE = .12                          # wrist -> middle of the palm


def build(overhang, roll=0., tilt=0., friction=.8, torque=1., young=None, leg=False, step=.0005, accurate=False):
    cfg, cloth = parse_inputs(HERE / 'config/g1_measured.yaml')
    mjcf, assets, _, _ = source_robot(cfg)
    c, hand = cloth['cloth'], mjcf.find(".//body[@name='L_hand_base_link']")
    root = ET.Element('mujoco', model='hanging_edge_grasp')
    ET.SubElement(root, 'compiler', angle='radian', fusestatic='false')
    ET.SubElement(root, 'option', timestep=str(step), integrator='implicitfast', solver='CG', iterations='40',
                  ls_iterations='10', **(dict(cone='elliptic', impratio='10') if accurate else {}))
    ET.SubElement(root, 'size', memory='200M')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'headlight', ambient='.4 .4 .4', diffuse='.4 .4 .4')
    root.append(mjcf.find('default')) if mjcf.find('default') is not None else None
    root.append(mjcf.find('asset'))
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', pos='-.5 .5 2', dir='.2 -.2 -1')
    wood = dict(type='box', friction='.5 .005 .0001', rgba='.35 .6 .35 1', contype='4', conaffinity='0')
    # The stand's near edge is x = 0, the cloth's left side edge y = 0; the robot stands at negative x.
    ET.SubElement(world, 'geom', size=f'.33 .25 {BOARD / 2}', pos=f'.33 -.20 {TOP - BOARD / 2}', **wood)
    if leg:
        ET.SubElement(world, 'geom', size=f'.02 .02 {(TOP - BOARD) / 2}', pos=f'.05 0 {(TOP - BOARD) / 2}', **wood)
    flex = ET.SubElement(world, 'flexcomp', name='cloth', type='grid', count=f'{round(LENGTH / SPACING) + 1} {round(WIDTH / SPACING) + 1} 1',
                         spacing=f'{SPACING} {SPACING} .1', mass=str(MASS), radius=str(c['radius']), dim='2',
                         pos=f'{LENGTH / 2 - overhang} {-WIDTH / 2} {TOP + c["radius"] + .001}', rgba='.16 .51 .92 1')
    ET.SubElement(flex, 'contact', selfcollide='none', friction=f'{c["friction"]} .005 .0001', solref='.01 1',
                  contype='1', conaffinity='7')
    ET.SubElement(flex, 'elasticity', young=str(young or c['young']), poisson=str(c['poisson']),
                  thickness=str(c['thickness']), damping=str(c['damping']), elastic2d='both')
    # The hand is moved like the arm would: exactly along its path, whatever it touches.
    wrist = ET.SubElement(world, 'body', name='mover')
    for name, axis in zip(AXES, ('1 0 0', '0 1 0', '0 0 1')):
        ET.SubElement(wrist, 'joint', name=name, type='slide', axis=axis, armature='10000')
    # Fingers tilted down around a point in the hand, which stays where it is.
    a = np.radians(tilt)
    wrist = ET.SubElement(wrist, 'body', name='tilted', euler=f'0 {a} 0',
                          pos=f'{CENTRE * (1 - np.cos(a))} 0 {CENTRE * np.sin(a)}')
    wrist = ET.SubElement(wrist, 'body', name='wrist', euler=f'{np.radians(roll)} 0 0')
    wrist.append(hand)
    for joint in hand.iter('joint'):
        joint.set('armature', '.0005'), joint.set('damping', '.01'), joint.set('frictionloss', '0')
    for geom in hand.iter('geom'):
        if geom.get('contype') != '0':
            geom.set('contype', '2'), geom.set('conaffinity', '4'), geom.set('friction', f'{friction} .005 .0001')
    equality, actuators = ET.SubElement(root, 'equality'), ET.SubElement(root, 'actuator')
    source = Path(cfg['model']['description_dir']).expanduser() / cfg['model']['urdf_name']
    for joint in ET.parse(source).getroot().findall('joint'):
        follow = joint.find('mimic')
        if follow is not None and joint.get('name').startswith('L_'):
            ET.SubElement(equality, 'joint', joint1=joint.get('name'), joint2=follow.get('joint'),
                          polycoef=f'0 {follow.get("multiplier", "1")} 0 0 0', solref='.01 1')
    for key in FINGERS:
        ET.SubElement(actuators, 'position', joint=f'L_{key}_joint', kp='3', kv='.08', forcelimited='true',
                      forcerange=f'{-torque} {torque}')
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'), assets)


def run(case, picture=None, **options):
    """Hold after lifting, for one case; optionally a strip of pictures."""
    roll, overhang, ahead, side, below = case
    m = build(overhang, roll, **options)
    d = mujoco.MjData(m)
    dofs = [m.joint(a).dofadr[0] for a in AXES]
    qpos = [m.joint(a).qposadr[0] for a in AXES]
    grasp = np.array([-.012 - ahead, -side, TOP + below])    # wrist when closing (cloth hangs ~1 cm before the edge)
    # Palm inward: forward beside the cloth, then inward. Palm up: forward below the cloth, then up.
    aside = np.array([0., 0., -.12]) if roll < -45 else np.array([0., .08, 0.])
    d.qpos[qpos] = grasp + aside + [-.25, 0., 0.]
    renderer, shots = (mujoco.Renderer(m, 360, 480), []) if picture else (None, [])
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = .65, 60., -8.

    def snap(label):
        if renderer:
            import cv2
            camera.lookat[:] = d.body('wrist').xpos + [.16, -.04, .02]
            renderer.update_scene(d, camera)
            image = renderer.render()[..., ::-1].copy()
            cv2.putText(image, label, (8, 22), 0, .6, (255, 255, 255), 1, cv2.LINE_AA)
            shots.append(image)

    def move(target, seconds, close=None):
        start, steps = d.qpos[qpos].copy(), round(seconds / m.opt.timestep)
        fingers = d.ctrl.copy()
        for i in range(steps):
            u = (i + 1) / steps
            d.qvel[dofs] = (start + (target - start) * u - d.qpos[qpos]) / m.opt.timestep
            if close is not None:
                d.ctrl[:] = fingers + (np.array(close) - fingers) * min(1., 1.3 * u)
            mujoco.mj_step(m, d)
        if d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
            raise FloatingPointError('the simulation diverged')

    def in_hand():
        """Cloth points inside the space between palm and fingers, and the distance to the nearest one."""
        local = (d.flexvert_xpos - d.body('wrist').xpos) @ d.body('wrist').xmat.reshape(3, 3)
        near = np.linalg.norm((local - [.16, -.03, 0.]) / [1., 1., 1.5], axis=1)
        return int((near < .035).sum()), float(near.min())

    move(d.qpos[qpos].copy(), .8)        # the cloth droops
    snap('hanging')
    move(grasp + aside, .8)
    move(grasp, .6)
    snap('at the cloth')
    move(grasp, 1.5, CLOSED)
    snap('closed')
    held_closed = in_hand()
    back = grasp + [-.22, 0., 0.]
    move(back, 1.2)
    snap('pulled back')
    move(back + [0., 0., .25], 1.5)
    for y in (.05, -.05, 0.):
        move(back + [0., y, .25], .4)
    move(back + [0., 0., .25], .5)
    snap('lifted and shaken')
    points, nearest = in_hand()
    result = {'case': list(case), **options, 'held': points >= 1 and nearest < .035, 'points_closed': held_closed[0],
              'points_lifted': points, 'nearest_m': round(nearest, 3),
              'off_stand': bool(d.flexvert_xpos[:, 0].max() < .0)}
    if picture:
        import cv2
        cv2.imwrite(str(picture), np.hstack(shots))
    return result


def attempt(job):
    case, options = job
    try:
        return run(case, **options)
    except Exception as exc:      # a diverged case is no result
        return {'case': list(case), **options, 'held': None, 'error': str(exc)}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--case', nargs=5, type=float, metavar=('ROLL', 'OVERHANG', 'AHEAD', 'SIDE', 'BELOW'))
    p.add_argument('--picture')
    p.add_argument('--friction', type=float, default=.8)
    p.add_argument('--torque', type=float, default=1.)
    p.add_argument('--tilt', type=float, default=0., help='fingers tilted down [deg]')
    p.add_argument('--young', type=float)
    p.add_argument('--leg', action='store_true', help='a leg of the stand right behind the corner of the cloth')
    p.add_argument('--accurate', action='store_true', help='friction model without creep')
    p.add_argument('--jobs', type=int, default=6)
    p.add_argument('--output', default='simulation/results/hanging_edge_grasp.json')
    args = p.parse_args()
    options = dict(tilt=args.tilt, friction=args.friction, torque=args.torque, young=args.young, leg=args.leg, accurate=args.accurate)
    if args.case:
        start = time.time()
        print(json.dumps(run(tuple(args.case), args.picture, **options)), f'{time.time() - start:.0f} s', flush=True)
        os._exit(0)      # the graphics context does not survive the normal shutdown
    # Around one position: hand misplaced, then other cloth, fingers and stand.
    base, jobs = (-90., .16, .12, .07, -.145), []
    for i, deltas in ((2, (-.04, -.02, 0., .02, .04)), (3, (-.04, -.02, .02)), (4, (-.03, -.015, .015, .03)),
                      (1, (-.05, -.03, .02))):
        jobs += [(tuple(round(v + d * (j == i), 4) for j, v in enumerate(base)), options) for d in deltas]
    jobs += [(base, {**options, **change}) for change in (
        dict(friction=.5), dict(friction=.3), dict(torque=.5), dict(torque=.25), dict(young=20000.),
        dict(young=100000., step=.00035), dict(leg=True), dict(friction=.5, torque=.5), dict(tilt=20.), dict(tilt=30.))]
    results = []
    with ProcessPoolExecutor(args.jobs, multiprocessing.get_context('spawn')) as pool:
        for r in pool.map(attempt, jobs):
            results.append(r)
            print(json.dumps(r), flush=True)
    Path(args.output).write_text(json.dumps(results, indent=1))
    print(f"held {sum(bool(r['held']) for r in results)} / {len(results)}")


if __name__ == '__main__':
    main()
