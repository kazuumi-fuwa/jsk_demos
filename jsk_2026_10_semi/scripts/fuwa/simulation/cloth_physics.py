"""MuJoCo physics for simulation/mock_world.py: a deformable cloth, contacts and moving fingers.

SIMULATION ONLY. The body is not simulated: base, waist and arms follow the commanded motion exactly
(no balance, no steps, no deflection). The cloth and the fingers are simulated. Cloth stiffness and
friction and the finger strength are assumptions, not measurements.
"""
import multiprocessing
from pathlib import Path
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
# MuJoCo from the simulation environment, everything else (numpy, ROS) from the system.
sys.path.extend(str(p) for p in HERE.glob('.venv/lib/python3*/site-packages'))
import mujoco  # noqa: E402
from camera_visibility import camera_xyaxes  # noqa: E402
from simulate_g1_cloth import ARM_NAMES, WAIST_NAMES, build_scene, parse_inputs  # noqa: E402

BASE = ('base_x', 'base_y', 'base_yaw')
SIDES = {'left': 'L', 'right': 'R'}
# Order of the hand controllers; the other finger joints follow these.
FINGERS = ('thumb_proximal_yaw', 'thumb_proximal_pitch', 'index_proximal', 'middle_proximal',
           'ring_proximal', 'pinky_proximal')
FOLLOW_S = .03          # lag of the body behind the commanded pose
GRIP_S = .5             # a fixed grip pulls the cloth to the pads within this time
IN_HAND = np.array([.16, -.03, 0.])     # left hand, wrist frame: where a scooped cloth lies in the closed hand
REACH_M = .06           # a scoop holds only cloth this close to that place
CLOTH_BIT, ROBOT_BIT, FURNITURE_BIT = 1, 2, 4
# Stable and faster than real time also while the cloth lies flat (most contacts). 13 x 13 points or
# 2 ms steps diverge. The cloth does not collide with itself.
GRID, STEP_S = 11, .0015
# Fine enough around the hands to look at a grip by the fingers alone (replay_fingers.py); more than ten
# times slower than real time.
FINE_M, FINE_STEP_S = .028, .0005


class Turnstile:
    """A lock for a thread that needs it nearly all the time and others that must not starve."""

    def __init__(self):
        self.lock, self.waiting = threading.Lock(), 0

    def __enter__(self):
        self.waiting += 1
        self.lock.acquire()
        self.waiting -= 1

    def __exit__(self, *_):
        self.lock.release()

    def let_others(self):
        end = time.monotonic() + .05
        while self.waiting and time.monotonic() < end:
            time.sleep(.0002)


def cloth_lines(length, width, inset_depth, inset_side, fine=False):
    """Positions of the grid lines along both directions, around the middle of the cloth (x: away from the
    robot). Coarse: a grid point lies exactly where each hand grips. Fine: dense where the hands scoop."""
    def line(size, inset):
        return np.array([-size / 2, *np.linspace(-size / 2 + inset, size / 2 - inset, GRID - 2), size / 2])
    if not fine:
        return line(length, inset_depth), line(width, inset_side)

    def dense(size, both):
        near = np.arange(8) * FINE_M
        end = size - (near[-1] if both else 0.)
        middle = np.linspace(near[-1], end, max(2, round((end - near[-1]) / (2 * FINE_M)) + 1))[1:]
        return np.array([*near, *middle, *(size - near[::-1][1:] if both else ())]) - size / 2
    return dense(length, False), dense(width, True)


def cloth_grid(rows, columns):
    """Points and triangles of a flat cloth."""
    points = [(x, y, 0.) for x in rows for y in columns]
    triangles, w = [], len(columns)
    for i in range(len(rows) - 1):
        for j in range(w - 1):
            a, b, c, d = i * w + j, (i + 1) * w + j, (i + 1) * w + j + 1, i * w + j + 1
            triangles += [(a, b, c), (a, c, d)]
    return points, triangles


def posed(model, data, qpos):
    """The shape only (no forces)."""
    data.qpos[:] = qpos
    for update in (mujoco.mj_kinematics, mujoco.mj_comPos, mujoco.mj_camlight, mujoco.mj_flex):
        update(model, data)


def show(model, qpos, text):
    """The MuJoCo window, in its own process: drawing would hold up the physics and the pictures."""
    import mujoco.viewer
    data = mujoco.MjData(model)
    posed(model, data, qpos[:])
    viewer = mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
    with viewer.lock():
        viewer.cam.lookat[:], viewer.cam.distance = (.45, -.45, .65), 3.6
        viewer.cam.azimuth, viewer.cam.elevation = 125., -22.
    try:
        while viewer.is_running():
            posed(model, data, qpos[:])
            lines = text.value.decode().split('\n', 1)
            viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              lines[0], lines[-1] if len(lines) > 1 else ''))
            viewer.sync()
            time.sleep(.033)
    except KeyboardInterrupt:
        pass
    viewer.close()


class ClothPhysics:
    """Runs in its own thread; every method may be called from another thread. `base` (x, y, yaw) is
    read at every step, so whoever owns it moves the robot."""

    def __init__(self, room, cloth_mid, cloth_yaw, cloth_z, size, inset, pelvis_z, grasp_offset, closed,
                 base=(0., 0., 0.), view=False, camera=None, start=True, fine=False, overhang=0.):
        # overhang: cloth_mid is the middle of the stand's edge; that much of the cloth hangs in front of it.
        cfg, cloth = parse_inputs(HERE / 'config/g1_measured.yaml')
        cfg['robot'].update(base_x_m=0., base_y_m=0., base_yaw_rad=0., pelvis_height_m=pelvis_z,
                            initial_arm_positions={})
        self.step_s = FINE_STEP_S if fine else STEP_S
        cloth['simulation']['timestep'] = self.step_s
        self.length, self.width = size
        self.offset, self.closed, self.base = np.array(grasp_offset, float), closed, base
        self.size_px = camera['size']
        c = cloth['cloth']
        mimic = {}
        source = Path(cfg['model']['description_dir']).expanduser() / cfg['model']['urdf_name']
        for joint in ET.parse(source).getroot().findall('joint'):
            follow = joint.find('mimic')
            if follow is not None and joint.get('name', '').startswith(('L_', 'R_')):
                mimic[joint.get('name')] = follow.get('joint'), follow.get('multiplier', '1')

        def edit(scene):
            option = scene.find('option')
            option.set('solver', 'CG'), option.set('iterations', '30'), option.set('ls_iterations', '10')
            # With the default friction model the cloth creeps off the stand although friction would hold it.
            option.set('cone', 'elliptic'), option.set('impratio', '10')
            world = scene.find('worldbody')
            for node in list(world):
                if node.tag == 'flexcomp' or node.get('name') == 'table':
                    world.remove(node)
            floor = world.find("geom[@name='floor']")
            floor.set('size', '10 10 .1')
            floor.set('contype', str(FURNITURE_BIT)), floor.set('conaffinity', '0')
            ET.SubElement(world, 'light', pos='-1 -2 3', dir='.3 .6 -1', diffuse='.4 .4 .4')
            for i, (centre, box, yaw, colour) in enumerate(room):
                ET.SubElement(world, 'geom', name=f'furniture_{i}', type='box',
                              pos=' '.join(map(str, centre)), size=' '.join(str(s / 2) for s in box),
                              euler=f'0 0 {yaw}', friction=f'{cloth["table"]["friction"]} .005 .0001',
                              rgba=' '.join(str(v / 255) for v in colour[::-1]) + ' 1',
                              contype=str(FURNITURE_BIT), conaffinity='0')
            pelvis = world.find("body[@name='pelvis']")
            for name, kind, axis in (('base_yaw', 'hinge', '0 0 1'), ('base_y', 'slide', '0 1 0'),
                                     ('base_x', 'slide', '1 0 0')):
                pelvis.insert(0, ET.Element('joint', name=name, type=kind, axis=axis))
            for joint in pelvis.iter('joint'):
                # The followed joints are as heavy as a wall: contacts cannot push them.
                finger = joint.get('name').startswith(('L_', 'R_'))
                joint.set('armature', '.0005' if finger else '10000')
                joint.set('frictionloss', '0'), joint.set('damping', '.01' if finger else '0')
            for body in pelvis.iter('body'):
                finger = body.get('name', '').startswith(('L_', 'R_'))
                for geom in body.findall('geom'):
                    if geom.get('contype') == '0':
                        continue
                    geom.set('contype', str(ROBOT_BIT))
                    # Fingers must not pass through the stand; the arms' collisions are MoveIt's job.
                    geom.set('conaffinity', str(FURNITURE_BIT) if finger else '0')
                    geom.set('friction', '.8 .005 .0001')
            torso = pelvis.find(".//body[@name='" + camera['parent'] + "']")
            ET.SubElement(torso, 'camera', name='head', pos=' '.join(map(str, camera['pos'])),
                          xyaxes=' '.join(map(str, camera_xyaxes(camera['pitch_deg']))))
            visual = scene.find('visual')
            visual = ET.SubElement(scene, 'visual') if visual is None else visual
            ET.SubElement(visual, 'map', znear='0.01', zfar='20')
            ET.SubElement(visual, 'headlight', ambient='.4 .4 .4', diffuse='.4 .4 .4')
            # The grid's x axis points away from the robot that faces the stand.
            self.rows, self.columns = cloth_lines(self.length, self.width, *inset, fine)
            points, triangles = cloth_grid(self.rows, self.columns)
            mid = np.array(cloth_mid) + np.array([np.cos(cloth_yaw), np.sin(cloth_yaw)]) * (self.length / 2 - overhang)
            flex = ET.SubElement(world, 'flexcomp', name='cloth', type='direct',
                                 point=' '.join(str(v) for p in points for v in p),
                                 element=' '.join(str(v) for t in triangles for v in t),
                                 pos=f'{mid[0]} {mid[1]} {cloth_z + c["radius"] + .001}', euler=f'0 0 {cloth_yaw}',
                                 mass=str(c['mass']), radius=str(c['radius']), dim='2', rgba='.16 .51 .92 1')
            ET.SubElement(flex, 'contact', selfcollide='none', solref='.01 1',
                          contype=str(CLOTH_BIT), conaffinity=str(CLOTH_BIT | ROBOT_BIT | FURNITURE_BIT),
                          friction=f'{c["friction"]} .005 .0001')
            ET.SubElement(flex, 'elasticity', young=str(c['young']), poisson=str(c['poisson']),
                          thickness=str(c['thickness']), damping=str(c['damping']), elastic2d='both')
            equality = ET.SubElement(scene, 'equality')
            for side in SIDES:
                ET.SubElement(equality, 'connect', name='grip_' + side, body1='cloth_0', active='false',
                              body2=f'{side}_wrist_yaw_link', anchor='0 0 0', solref='.01 1')
            for name, (parent, ratio) in mimic.items():
                ET.SubElement(equality, 'joint', name='mimic_' + name, joint1=name, joint2=parent,
                              polycoef=f'0 {ratio} 0 0 0', solref='.01 1')
            actuators = ET.SubElement(scene, 'actuator')
            for prefix in SIDES.values():
                for key in FINGERS:
                    name = f'{prefix}_{key}_joint'
                    ET.SubElement(actuators, 'position', name=name, joint=name, kp='3', kv='.08',
                                  forcelimited='true', forcerange='-1 1')

        self.model, self.data, _ = build_scene(cfg, cloth, True, True, edit, include_hands=True, extra_joints=BASE)
        m = self.model
        self.followed = (*BASE, *WAIST_NAMES, *ARM_NAMES)
        ids = [m.joint(n).id for n in self.followed]
        self.qadr, self.dadr = m.jnt_qposadr[ids], m.jnt_dofadr[ids]
        self.target = np.zeros(len(ids))
        self.actuators = {s: [m.actuator(f'{p}_{k}_joint').id for k in FINGERS] for s, p in SIDES.items()}
        self.finger_goal, self.finger_speed = np.zeros(m.nu), 1.
        self.grips = {s: m.equality('grip_' + s).id for s in SIDES}
        self.hands = {s: m.body(f'{s}_wrist_yaw_link').id for s in SIDES}
        self.vertex_body = m.flex_vertbodyid.copy()
        self.grid = np.arange(len(self.rows) * len(self.columns)).reshape(len(self.rows), -1)
        self.pull = {}          # side -> (start time, anchor when gripped)
        self.held, self.lock, self.stop = False, Turnstile(), False
        self.speed, self.fault, self.window, self.recording, self.label = 1., '', None, None, ''
        self.note = ''
        self.drawn = mujoco.MjData(m)
        self.renderers = None
        mujoco.mj_forward(m, self.data)
        if start:
            if view:
                context = multiprocessing.get_context('spawn')
                self.window = context.Array('d', m.nq), context.Array('c', 400)
                self.say('')
                self.window[0][:] = self.data.qpos
                context.Process(target=show, args=(self.model, *self.window), daemon=True).start()
            threading.Thread(target=self.run, daemon=True).start()

    # ---- what the room tells the physics
    def follow(self, joints):
        for i, name in enumerate(self.followed[3:], 3):
            self.target[i] = joints.get(name, self.target[i])

    def fingers(self, positions, duration_s):
        with self.lock:
            for side in SIDES:
                self.finger_goal[self.actuators[side]] = positions
            self.finger_speed = max(self.closed) / max(duration_s, .1)

    def pad(self, side):
        d, body = self.data, self.hands[side]
        return d.xpos[body] + d.xmat[body].reshape(3, 3) @ self.offset

    def save(self, path):
        """Everything needed to look at the motion again: model, and pose with step name at 10 Hz."""
        times, labels, poses = zip(*self.recording)
        mujoco.mj_saveModel(self.model, path + '.mjb')
        np.savez_compressed(path + '.npz', time_s=times, label=labels, qpos=np.array(poses, np.float32))

    def say(self, text):
        self.label = text.split('\n')[0]
        text += '\n' + self.note
        if self.window:
            self.window[1].value = text.encode('ascii', 'replace')[:390]

    def grip(self, scooped=False):
        """Fix the cloth to both hands: pulled to the pads (tape), or, scooped, where it lies in the closed
        hand. A pure finger grip needs no such help. Returns the hands that have no cloth in them."""
        missed = []
        with self.lock:
            for side, eq in self.grips.items():
                if self.data.eq_active[eq]:
                    continue
                vertices, body = self.data.flexvert_xpos, self.hands[side]
                R = self.data.xmat[body].reshape(3, 3)
                place = self.data.xpos[body] + R @ (IN_HAND * [1., 1. if side == 'left' else -1., 1.])
                distance = np.linalg.norm(vertices - (place if scooped else self.pad(side)), axis=1)
                near = int(np.argmin(distance))
                if scooped and distance[near] > REACH_M:
                    missed.append(side)
                    continue
                self.model.eq_obj1id[eq] = self.vertex_body[near]
                self.model.eq_data[eq, :3] = 0.
                self.model.eq_data[eq, 3:6] = R.T @ (vertices[near] - self.data.xpos[body])
                if not scooped:
                    self.pull[side] = self.data.time, self.model.eq_data[eq, 3:6].copy()
                self.data.eq_active[eq] = 1
            self.held = True
        return missed

    def hand_over(self):
        """Somebody brings the cloth: it hangs from both pads at once, its near edge up."""
        m, d = self.model, self.data
        with self.lock:
            left, right = self.pad('left'), self.pad('right')
            across = (left - right) / np.linalg.norm(left - right)
            x, y = np.meshgrid(self.rows, self.columns, indexing='ij')
            inset = self.rows[1] - self.rows[0]
            down = (x + self.length / 2 - inset).ravel()[:, None] * [0., 0., -1.]
            wanted = (left + right) / 2 + y.ravel()[:, None] * across + down
            for vertex, body in enumerate(self.vertex_body):
                joint = m.body_jntadr[body]
                axes = d.xaxis[joint:joint + 3]
                d.qpos[m.jnt_qposadr[joint]:][:3] += axes @ (wanted[vertex] - d.flexvert_xpos[vertex])
                d.qvel[m.jnt_dofadr[joint]:][:3] = 0.
            mujoco.mj_forward(m, d)
        self.grip()

    def release(self):
        with self.lock:
            self.data.eq_active[list(self.grips.values())] = 0
            self.pull, self.held = {}, False

    # ---- simulation
    def step(self):
        m, d = self.model, self.data
        self.target[:3] = self.base[:3]
        d.qvel[self.dadr] = np.clip((self.target - d.qpos[self.qadr]) / FOLLOW_S, -4., 4.)
        reach = self.finger_speed * m.opt.timestep
        d.ctrl[:] += np.clip(self.finger_goal - d.ctrl, -reach, reach)
        for side, (since, start) in self.pull.items():
            u = min(1., (d.time - since) / GRIP_S)
            m.eq_data[self.grips[side], 3:6] = start + u * (self.offset - start)
        mujoco.mj_step(m, d)

    def run(self):
        clock, mark = time.monotonic(), (time.monotonic(), 0.)
        while not self.stop:
            with self.lock:
                for _ in range(10):
                    self.step()
                if self.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
                    self.fault = 'the cloth simulation diverged'
            if self.window:
                self.window[0][:] = self.data.qpos
            now = time.monotonic()
            clock += 10 * self.step_s
            time.sleep(max(clock - now, .0002))
            self.lock.let_others()
            if now > clock + .1:
                clock = now         # too slow for real time: run slower, do not race afterwards
            if self.recording is not None and self.data.time > .1 * len(self.recording):
                self.recording.append((self.data.time, self.label, self.data.qpos.copy()))
            if now - mark[0] > 2.:
                self.speed, mark = (self.data.time - mark[1]) / (now - mark[0]), (now, self.data.time)

    def copy_to(self, data):
        with self.lock:
            qpos = self.data.qpos.copy()
        posed(self.model, data, qpos)

    # ---- what the room sees
    def vertices(self):
        with self.lock:
            return self.data.flexvert_xpos.copy()

    def triangles(self):
        return self.model.flex_elem.reshape(-1, 3)

    def corners(self):
        """Cloth corners (4, 3), around the edge."""
        g = self.grid
        return self.vertices()[[g[0, 0], g[0, -1], g[-1, -1], g[-1, 0]]]

    def finger_angles(self):
        """All finger joints, for the robot drawn in RViz."""
        m = self.model
        with self.lock:
            return {m.joint(j).name: float(self.data.qpos[m.jnt_qposadr[j]]) for j in range(m.njnt)
                    if m.joint(j).name.startswith(('L_', 'R_'))}

    def pictures(self, colour_f, depth_f):
        """(BGR, depth [m], camera pose in the map) from the head camera, with robot arms and cloth.
        Call from one thread only (it owns the graphics context)."""
        w, h = self.size_px
        if self.renderers is None:
            self.renderers = mujoco.Renderer(self.model, h, w)
        self.copy_to(self.drawn)
        cam, r = self.model.camera('head').id, self.renderers
        self.model.cam_fovy[cam] = np.degrees(2 * np.arctan(h / 2 / colour_f))
        r.update_scene(self.drawn, camera='head')
        image = r.render()[..., ::-1].copy()
        self.model.cam_fovy[cam] = np.degrees(2 * np.arctan(h / 2 / depth_f))
        r.enable_depth_rendering()
        r.update_scene(self.drawn, camera='head')
        depth = r.render().copy()
        r.disable_depth_rendering()
        T = np.eye(4)
        T[:3, :3] = self.drawn.cam_xmat[cam].reshape(3, 3) @ np.diag([1., -1., -1.])   # optical axes
        T[:3, 3] = self.drawn.cam_xpos[cam]
        return image, np.where(depth < 19., depth, 0.), T
