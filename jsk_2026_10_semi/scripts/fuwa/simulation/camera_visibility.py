#!/usr/bin/env python3
"""What does the head D435 see of the spread table during the spread sequence?

SIMULATION ONLY (MuJoCo, fixed pelvis, no ROS). The G1 arms/waist replay stage
endpoints recorded from a mock-MoveIt run; walking is reproduced by moving the
table toward the robot at the walk speed, so the table edge pushes the hanging
cloth as it would on the robot. A camera with the real robot's static TF
(torso_link -> d435_link) and D435 848x480 field of view renders RGB, depth and
segmentation at each snapshot.

For every snapshot it reports, for points on the table's near edge (and far
edge): outside the image / visible / hidden (by cloth or robot), and estimates
the near-edge distance from the depth image (exact and with depth noise).

Every snapshot is also saved as frames/<name>.npz (depth, intrinsics, camera pose,
true table pose) for simulation/validate_table_edge.py. --layouts repeats the run
with the table shifted sideways or turned (table_layouts in the config).

  MUJOCO_GL=egl simulation/.venv/bin/python simulation/camera_visibility.py \
      --config simulation/config/camera_visibility.yaml --output simulation/results/camera_visibility
"""
import argparse
import copy
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from simulate_cloth import load_config  # noqa: E402
from simulate_g1_cloth import build_scene, parse_inputs  # noqa: E402
from g1_ik import ARM_NAMES, WAIST_NAMES  # noqa: E402

ROBOT_JOINTS = ARM_NAMES + WAIST_NAMES
EDGE_SAMPLES = 25
SURFACE_INSET_M = 0.005   # sample the top surface just inside the edge (avoids edge aliasing)
OCCLUSION_TOL_M = 0.01
TABLE_GROUP = 3   # table geoms only; used to render a table-only depth image


# ------------------------------------------------------------------ pure geometry
def camera_xyaxes(pitch_deg):
    """MuJoCo camera axes (x right, y up; it looks along -z) for a ROS link
    (x forward, z up) pitched down by pitch_deg about its y axis."""
    p = math.radians(pitch_deg)
    return [0., -1., 0., math.sin(p), 0., math.cos(p)]


def intrinsics(width, height, fy):
    return {'fx': fy, 'fy': fy, 'cx': width / 2, 'cy': height / 2,
            'fovy_deg': math.degrees(2 * math.atan(height / 2 / fy))}


def project(point, cam_pos, cam_mat, k):
    """World point -> (u, v, z-depth). Depth <= 0 means behind the camera."""
    pc = cam_mat.T @ (np.asarray(point) - cam_pos)
    depth = -pc[2]
    if depth <= 1e-6:
        return None, None, depth
    return k['cx'] + k['fx'] * pc[0] / depth, k['cy'] - k['fy'] * pc[1] / depth, depth


def back_project(u, v, depth, cam_pos, cam_mat, k):
    """Pixel arrays + z-depth -> world points (N, 3)."""
    pc = np.stack([(u - k['cx']) * depth / k['fx'], -(v - k['cy']) * depth / k['fy'], -depth], axis=-1)
    return pc @ cam_mat.T + cam_pos


def table_edges(near, top, depth, front_w, rear_w, n=EDGE_SAMPLES):
    """Sample points on the top surface just inside the near and far edges (pelvis-centred world)."""
    ys = lambda w: np.linspace(-w / 2 + SURFACE_INSET_M, w / 2 - SURFACE_INSET_M, n)
    return {'near': [[near + SURFACE_INSET_M, y, top] for y in ys(front_w)],
            'far': [[near + depth - SURFACE_INSET_M, y, top] for y in ys(rear_w)]}


def table_pose(near, depth, y_m=0., yaw_rad=0.):
    """Top-surface centre (x, y) and 2x2 rotation. The near edge line always crosses y = 0 at x = near."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    rot = np.array([[c, -s], [s, c]])
    return np.array([near + y_m * math.tan(-yaw_rad), y_m]) + rot @ [depth / 2, 0.], rot


def optical_to_pelvis(cam_pos, cam_mat, pelvis_height):
    """4x4 pelvis <- ROS optical frame (x right, y down, z forward) from a MuJoCo camera
    (x right, y up, looks along -z). The pelvis is unrotated above the world origin."""
    out = np.eye(4)
    out[:3, :3] = np.asarray(cam_mat) @ np.diag([1., -1., -1.])
    out[:3, 3] = np.asarray(cam_pos) - [0., 0., pelvis_height]
    return out


def ros_intrinsics(k):
    """3x3 K for integer pixel centres (ROS); in `intrinsics` pixel (0, 0) is centred at (0.5, 0.5)."""
    return np.array([[k['fx'], 0., k['cx'] - .5], [0., k['fy'], k['cy'] - .5], [0., 0., 1.]])


def near_edge_estimate(points, top, y_half=0.2, z_tol=0.015, percentile=2.):
    """Near-edge x from back-projected table-top points: low percentile of x near the centre line."""
    if len(points) == 0:
        return None
    sel = points[(np.abs(points[:, 2] - top) < z_tol) & (np.abs(points[:, 1]) < y_half)]
    if len(sel) < 20:
        return None
    return float(np.percentile(sel[:, 0], percentile))


# ------------------------------------------------------------------ scene
def build(cfg, robot_cfg, cloth_cfg, with_cloth, grasp_world=None, corners=None):
    t = cloth_cfg['table']
    cam = cfg['camera']
    k = intrinsics(cam['width'], cam['height'], cam['fy_px'])
    c = cloth_cfg['cloth']

    def edit(scene):
        world = scene.find('worldbody')
        for node in list(world):
            if node.tag == 'flexcomp' or (node.tag == 'geom' and node.get('name') == 'table'):
                world.remove(node)
        vis = scene.find('visual')
        if vis is None:
            vis = ET.SubElement(scene, 'visual')
        ET.SubElement(vis, 'global', offwidth=str(cam['width']), offheight=str(cam['height']))
        ET.SubElement(vis, 'map', znear='0.01', zfar='20')
        # The camera looks over the far edge at floor more than 3 m away; it must not end before that.
        for node in world.iter('geom'):
            if node.get('type') == 'plane':
                node.set('size', '10 10 .1')
        # Movable table (mocap): body origin at the top-surface centre; near edge at -depth/2.
        body = ET.SubElement(world, 'body', name='table_body', mocap='true', pos=f'5 0 {t["height"]}')
        ET.SubElement(body, 'geom', name='table', type='mesh', mesh='table_mesh', pos=f'0 0 {-t["thickness"] / 2}',
                      friction=f'{t["friction"]} .005 .0001', rgba='.55 .38 .2 1', group=str(TABLE_GROUP))
        leg_h = t['height'] - t['thickness']
        for i, (x, w) in enumerate(((-t['depth'] / 2 + .03, t['front_width']), (t['depth'] / 2 - .03, t['rear_width']))):
            for s in (-1, 1):
                ET.SubElement(body, 'geom', name=f'table_leg_{i}{s}', type='box', size=f'.02 .02 {leg_h / 2}',
                              pos=f'{x} {s * (w / 2 - .03)} {-t["thickness"] - leg_h / 2}', rgba='.45 .3 .16 1',
                              group=str(TABLE_GROUP))
        torso = scene.find(".//body[@name='" + cam['parent'] + "']")
        ET.SubElement(torso, 'camera', name='d435', pos=' '.join(map(str, cam['pos'])),
                      xyaxes=' '.join(map(str, camera_xyaxes(cam['pitch_deg']))), fovy=str(k['fovy_deg']))
        if with_cloth:
            # Hang the cloth straight down from the grasp points; the held edge is the grid's x = -L/2 row.
            gx, gz = (grasp_world['left'][0] + grasp_world['right'][0]) / 2, (grasp_world['left'][2] + grasp_world['right'][2]) / 2
            flex = ET.SubElement(world, 'flexcomp', name='cloth', type='grid', count=f'{c["grid_x"]} {c["grid_y"]} 1',
                                 spacing=f'{c["length"] / (c["grid_x"] - 1)} {c["width"] / (c["grid_y"] - 1)} .1',
                                 pos=f'{gx} 0 {gz - c["length"] / 2}', euler=f'0 {math.pi / 2} 0', mass=str(c['mass']),
                                 radius=str(c['radius']), dim='2', rgba='.2 .55 .9 1')
            ET.SubElement(flex, 'contact', selfcollide=c['selfcollide'], friction=f'{c["friction"]} .005 .0001', solref='.01 1')
            ET.SubElement(flex, 'elasticity', young=str(c['young']), poisson=str(c['poisson']),
                          thickness=str(c['thickness']), damping=str(c['damping']), elastic2d='both')
            for side in ('left', 'right'):
                hand = ET.SubElement(world, 'body', name='grip_' + side, mocap='true',
                                     pos=' '.join(map(str, grasp_world[side])))
                ET.SubElement(hand, 'geom', type='sphere', size='.012', contype='0', conaffinity='0', rgba='1 .2 .1 1')
            if corners:
                eq = scene.find('equality')
                if eq is None:
                    eq = ET.SubElement(scene, 'equality')
                for side, body in corners.items():
                    ET.SubElement(eq, 'connect', name='grip_' + side, body1=body, body2='grip_' + side,
                                  anchor='0 0 0', solref='.01 1')
    model, data, info = build_scene(robot_cfg, cloth_cfg, include_cloth=with_cloth, include_waist=True, scene_editor=edit)
    return model, data, k


def attach_cloth(model, data):
    """Body names of the two top corners of the hanging cloth (left = +y)."""
    verts = data.flexvert_xpos
    top = np.flatnonzero(np.isclose(verts[:, 2], verts[:, 2].max(), atol=1e-6))
    corners = {'left': int(top[np.argmax(verts[top, 1])]), 'right': int(top[np.argmin(verts[top, 1])])}
    return {s: mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.flex_vertbodyid[i])) for s, i in corners.items()}


class Sim:
    def __init__(self, cfg, robot_cfg, cloth_cfg, with_cloth, pose, grasp_offset=None, layout=None):
        self.layout = {'name': 'nominal', 'y_m': 0., 'yaw_deg': 0., **(layout or {})}
        self.cfg, self.cloth_cfg, self.with_cloth = cfg, cloth_cfg, with_cloth
        self.t = cloth_cfg['table']
        self.offset = grasp_offset
        grasp = None
        if with_cloth:
            probe, pdata, _ = build(cfg, robot_cfg, cloth_cfg, False)
            set_joints(probe, pdata, pose)
            mujoco.mj_forward(probe, pdata)
            grasp = grasp_points(probe, pdata, grasp_offset)
        self.model, self.data, self.k = build(cfg, robot_cfg, cloth_cfg, with_cloth, grasp)
        if with_cloth:
            # Second build with the hanging cloth's top corners connected to the grip mocap bodies.
            corners = attach_cloth(self.model, self.data)
            self.model, self.data, self.k = build(cfg, robot_cfg, cloth_cfg, True, grasp, corners)
        self.qadr = {n: self.model.jnt_qposadr[self.model.joint(n).id] for n in ROBOT_JOINTS}
        self.dadr = {n: self.model.jnt_dofadr[self.model.joint(n).id] for n in ROBOT_JOINTS}
        self.table_mocap = self.model.body_mocapid[self.model.body('table_body').id]
        self.grips = ({s: self.model.body_mocapid[self.model.body('grip_' + s).id] for s in ('left', 'right')}
                      if with_cloth else {})
        self.pose = dict(pose)
        self.set_pose(pose)
        self.renderer = mujoco.Renderer(self.model, cfg['camera']['height'], cfg['camera']['width'])

    def set_pose(self, pose):
        for n, v in pose.items():
            self.data.qpos[self.qadr[n]] = v
            self.data.qvel[self.dadr[n]] = 0.
        mujoco.mj_forward(self.model, self.data)
        if self.with_cloth:
            g = grasp_points(self.model, self.data, self.offset)
            for s, mid in self.grips.items():
                self.data.mocap_pos[mid] = g[s]

    def set_table(self, near):
        self.near = near
        yaw = math.radians(self.layout['yaw_deg'])
        centre, _ = table_pose(near, self.t['depth'], self.layout['y_m'], yaw)
        self.data.mocap_pos[self.table_mocap] = [*centre, self.t['height']]
        self.data.mocap_quat[self.table_mocap] = [math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)]

    def shift_table_and_cloth(self, dx):
        """The robot walks away from a table with the released cloth on it. Moving only the table would
        pull it out from under the cloth: MuJoCo gives a mocap body no velocity, so it drags nothing."""
        self.set_table(self.near + dx)
        for body in np.unique(self.model.flex_vertbodyid):
            first = self.model.body_jntadr[body]
            for j in range(first, first + self.model.body_jntnum[body]):
                self.data.qpos[self.model.jnt_qposadr[j]] += self.data.xaxis[j][0] * dx
        mujoco.mj_forward(self.model, self.data)

    def run(self, seconds, pose_fn=None, near_fn=None):
        """Advance physics; the robot is kinematic (its joints are reset every step)."""
        n = max(1, int(round(seconds / self.model.opt.timestep)))
        for i in range(n):
            u = (i + 1) / n
            if near_fn:
                self.set_table(near_fn(u))
            pose = pose_fn(u) if pose_fn else self.pose
            mujoco.mj_step(self.model, self.data)
            self.set_pose(pose)
        self.pose = dict(pose)

    def snapshot(self, name, out_dir, rng, noise_ratio):
        cam = self.model.camera('d435').id
        cam_pos, cam_mat = self.data.cam_xpos[cam].copy(), self.data.cam_xmat[cam].reshape(3, 3).copy()
        r = self.renderer
        # MuJoCo segmentation cannot label flex (cloth), so occluders are told apart by depth images:
        # full scene, scene without cloth, and the table alone.
        full = mujoco.MjvOption(); full.geomgroup[TABLE_GROUP] = 1   # group 3 is hidden by default
        no_cloth = mujoco.MjvOption(); no_cloth.geomgroup[TABLE_GROUP] = 1; no_cloth.flexgroup[:] = 0
        table_only = mujoco.MjvOption(); table_only.flexgroup[:] = 0
        table_only.geomgroup[:] = 0; table_only.geomgroup[TABLE_GROUP] = 1
        def render(depth=False, opt=full):
            r.disable_depth_rendering()
            if depth: r.enable_depth_rendering()
            r.update_scene(self.data, camera='d435', scene_option=opt)
            out = r.render().copy()
            r.disable_depth_rendering()
            return out
        rgb = render()
        clean = lambda a: np.where(np.isfinite(a) & (a > 0) & (a < 19.), a, np.inf)
        depth = clean(render(depth=True))
        depth_nc = clean(render(depth=True, opt=no_cloth))
        depth_tab = clean(render(depth=True, opt=table_only))
        t = self.t
        edges = table_edges(self.near, t['height'], t['depth'], t['front_width'], t['rear_width'])
        yaw = math.radians(self.layout['yaw_deg'])
        centre, rot = table_pose(self.near, t['depth'], self.layout['y_m'], yaw)
        for pts in edges.values():
            for q in pts:
                q[:2] = centre + rot @ [q[0] - self.near - t['depth'] / 2, q[1]]
        h, w = depth.shape
        frames = Path(out_dir) / 'frames'; frames.mkdir(exist_ok=True)
        np.savez_compressed(frames / f'{name}.npz', depth_m=np.where(np.isfinite(depth), depth, 0.).astype(np.float32),
                            K=ros_intrinsics(self.k),
                            T_pelvis_optical=optical_to_pelvis(cam_pos, cam_mat, self.cfg['pelvis_height_m']),
                            near_m=self.near, table_y_m=self.layout['y_m'], table_yaw_rad=yaw,
                            table_depth_m=t['depth'], table_front_width_m=t['front_width'],
                            table_rear_width_m=t['rear_width'], table_height_m=t['height'],
                            pelvis_height_m=self.cfg['pelvis_height_m'])
        result = {'name': name, 'table_near_m': self.near, 'edges': {}}
        marks = []
        for edge, pts in edges.items():
            counts = {'outside_image': 0, 'visible': 0, 'hidden_by_cloth': 0, 'hidden_by_robot': 0, 'hidden_other': 0}
            for p in pts:
                u, v, d = project(p, cam_pos, cam_mat, self.k)
                if u is None or not (0 <= u < w and 0 <= v < h):
                    counts['outside_image'] += 1
                    continue
                iu, iv = int(u), int(v)
                if depth[iv, iu] >= d - OCCLUSION_TOL_M:
                    counts['visible'] += 1; marks.append((u, v, 'visible'))
                    continue
                kind = 'cloth' if depth_nc[iv, iu] >= d - OCCLUSION_TOL_M else 'robot'
                counts['hidden_by_' + kind if kind in ('cloth', 'robot') else 'hidden_other'] += 1
                marks.append((u, v, kind))
            result['edges'][edge] = counts
        # Near-edge distance from the depth image: table-top pixels (segmentation as an ideal mask).
        mask = np.isfinite(depth_tab) & (np.abs(depth - depth_tab) < 2e-3)   # visible table pixels
        vv, uu = np.nonzero(mask)
        est, far_est = {}, {}
        for label, d in (('exact', depth[vv, uu]),
                         ('noisy', depth[vv, uu] * (1 + noise_ratio * rng.standard_normal(len(vv))))):
            pts = back_project(uu.astype(float), vv.astype(float), d, cam_pos, cam_mat, self.k)
            e = near_edge_estimate(pts, t['height'])
            est[label] = None if e is None else round(float(e - self.near), 4)
            # Near edge inferred from the far edge and the known table depth.
            f = near_edge_estimate(np.column_stack([-pts[:, 0], pts[:, 1:]]), t['height']) if len(pts) else None
            far_est[label] = None if f is None else round(float(-f - t['depth'] - self.near), 4)
        result['near_edge_error_m'] = est
        result['near_from_far_edge_error_m'] = far_est
        result['table_top_pixels'] = int(mask.sum())
        save_images(rgb, depth, marks, result, Path(out_dir) / name)
        return result


def set_joints(model, data, pose):
    for n, v in pose.items():
        data.qpos[model.jnt_qposadr[model.joint(n).id]] = v


def grasp_points(model, data, offset):
    out = {}
    for side in ('left', 'right'):
        b = model.body(side + '_wrist_yaw_link').id
        out[side] = (data.xpos[b] + data.xmat[b].reshape(3, 3) @ np.asarray(offset[side])).tolist()
    return out


def calibrate_offset(cfg, robot_cfg, cloth_cfg, stage='LIFT'):
    """Wrist-frame grasp offset that reproduces the recorded grasp point at `stage`, then
    the error it gives at every other recorded stage (model consistency check)."""
    model, data, _ = build(cfg, robot_cfg, cloth_cfg, False)
    z0 = cfg['pelvis_height_m']

    def world(p):
        return np.asarray(p) + [0., 0., z0]
    set_joints(model, data, cfg['poses'][stage]['joints']); mujoco.mj_forward(model, data)
    offset = {}
    for side in ('left', 'right'):
        b = model.body(side + '_wrist_yaw_link').id
        offset[side] = (data.xmat[b].reshape(3, 3).T @ (world(cfg['poses'][stage]['grasp_pelvis_m'][side]) - data.xpos[b])).tolist()
    errors = {}
    for name, pose in cfg['poses'].items():
        set_joints(model, data, pose['joints']); mujoco.mj_forward(model, data)
        g = grasp_points(model, data, offset)
        errors[name] = round(max(float(np.linalg.norm(np.asarray(g[s]) - world(pose['grasp_pelvis_m'][s])))
                                 for s in ('left', 'right')), 4)
    return offset, errors


def save_images(rgb, depth, marks, result, stem):
    from PIL import Image, ImageDraw
    img = Image.fromarray(rgb)
    draw = ImageDraw.Draw(img)
    colors = {'visible': (40, 230, 40), 'cloth': (255, 60, 200), 'robot': (255, 60, 60),
              'table': (255, 200, 0), 'other': (255, 200, 0)}
    for u, v, kind in marks:
        draw.ellipse([u - 4, v - 4, u + 4, v + 4], outline=colors[kind], width=2)
    n, f = result['edges']['near'], result['edges']['far']
    lines = [f"{result['name']}  table near edge {result['table_near_m']:.2f} m",
             f"near edge: visible {n['visible']}/{EDGE_SAMPLES}, cloth {n['hidden_by_cloth']}, robot {n['hidden_by_robot']}, "
             f"out of image {n['outside_image']}",
             f"far edge: visible {f['visible']}/{EDGE_SAMPLES}, out of image {f['outside_image']}",
             f"near-edge distance from depth: error exact {result['near_edge_error_m']['exact']}, "
             f"noisy {result['near_edge_error_m']['noisy']} m"]
    draw.rectangle([0, 0, img.width, 16 * len(lines) + 6], fill=(0, 0, 0))
    for i, line in enumerate(lines):
        draw.text((6, 4 + 16 * i), line, fill=(255, 255, 255))
    img.save(str(stem) + '_rgb.png')
    d = np.clip(depth / 2.0, 0, 1)
    Image.fromarray((255 * (1 - d)).astype(np.uint8)).save(str(stem) + '_depth.png')


def montage(paths, out, cols=2, scale=.5):
    from PIL import Image
    imgs = [Image.open(p) for p in paths]
    w, h = int(imgs[0].width * scale), int(imgs[0].height * scale)
    rows = math.ceil(len(imgs) / cols)
    sheet = Image.new('RGB', (cols * w, rows * h), (0, 0, 0))
    for i, im in enumerate(imgs):
        sheet.paste(im.resize((w, h)), ((i % cols) * w, (i // cols) * h))
    sheet.save(out)


def lerp_pose(a, b):
    return lambda u: {n: a[n] + (b[n] - a[n]) * u for n in a}


def run_layout(cfg, robot_cfg, cloth_cfg, poses, offset, offset_err, layout, out, rng, noise):
    """Replay the whole sequence for one table layout and write its images, frames and summary."""
    out.mkdir(parents=True, exist_ok=True)
    near = cfg['table_near_m']; speed = cfg['walk_speed_m_s']
    results = []

    # A. Before holding the cloth: START pose, no cloth.
    sim = Sim(cfg, robot_cfg, cloth_cfg, False, poses['START'], layout=layout)
    sim.set_table(near['START']); sim.run(.01)
    results.append(sim.snapshot('A_start_no_cloth', out, rng, noise))
    sim.renderer.close()   # two live GL renderers in one thread corrupt the second one's images

    # B..F. Holding the cloth from LIFT on; walks move the table toward the robot.
    sim = Sim(cfg, robot_cfg, cloth_cfg, True, poses['LIFT'], offset, layout)
    sim.set_table(near['START']); sim.run(2.0)
    results.append(sim.snapshot('B_lift_holding_before_walk', out, rng, noise))
    # APPROACH walked in sweep steps; a snapshot after each step shows where the near edge disappears.
    sweep_dir = out / 'approach_sweep'; sweep_dir.mkdir(exist_ok=True)
    sweep = []
    stops = [round(x, 3) for x in np.arange(near['START'] - cfg['sweep_step_m'], near['APPROACH'], -cfg['sweep_step_m'])]
    a = near['START']
    for b in stops + [near['APPROACH']]:
        sim.run(abs(a - b) / speed, near_fn=lambda u, a=a, b=b: a + (b - a) * u); sim.run(0.5)
        r = sim.snapshot(f'walk_{b:.2f}', sweep_dir, rng, noise)
        sweep.append(r); a = b
    results.append(dict(sweep[-1], name='C_after_approach'))
    import shutil
    shutil.copy(sweep_dir / f"walk_{near['APPROACH']:.2f}_rgb.png", out / 'C_after_approach_rgb.png')
    sim.run(2.0, pose_fn=lerp_pose(poses['LIFT'], poses['LOWER'])); sim.run(1.0)
    results.append(sim.snapshot('D_after_lower', out, rng, noise))
    a, b = near['APPROACH'], near['DRAW']
    sim.run(abs(a - b) / speed, near_fn=lambda u: a + (b - a) * u); sim.run(1.0)
    results.append(sim.snapshot('E_after_draw', out, rng, noise))
    sim.run(2.0, pose_fn=lerp_pose(poses['LOWER'], poses['SPREAD'])); sim.run(1.0)
    results.append(sim.snapshot('F_after_spread', out, rng, noise))
    # G. Cloth released on the table, hands up, walked back. Stopping short or far of the planned
    # distance shows whether the camera can check that walk with the cloth on the table.
    for i in range(sim.model.neq):
        if (mujoco.mj_id2name(sim.model, mujoco.mjtObj.mjOBJ_EQUALITY, i) or '').startswith('grip_'):
            sim.data.eq_active[i] = 0
    sim.run(2.0)
    # RAISE lifts the hands straight up by 0.12 m; its joints were not recorded, this is about as high.
    raised = {n: v - (.2 if 'shoulder_pitch' in n else 0.) for n, v in poses['SPREAD'].items()}
    sim.run(1.0, pose_fn=lerp_pose(poses['SPREAD'], raised))
    a = near['DRAW']
    for b in cfg['walk_back_near_m']:
        sim.shift_table_and_cloth(b - a); sim.run(0.5)
        results.append(sim.snapshot(f'G_walk_back_{b:.2f}', out, rng, noise)); a = b

    sim.renderer.close()
    summary = {'camera': {**cfg['camera'], **sim.k}, 'grasp_offset_check_m': offset_err, 'table_layout': sim.layout,
               'depth_noise_ratio': noise, 'results': results, 'approach_sweep': sweep}
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    montage([out / f"{r['name']}_rgb.png" for r in results], out / 'montage.png')
    for r in results:
        n = r['edges']['near']
        print(f"{r['name']:<28} near {r['table_near_m']:.2f} m | near edge visible {n['visible']:2d}/{EDGE_SAMPLES} "
              f"cloth {n['hidden_by_cloth']:2d} robot {n['hidden_by_robot']:2d} out {n['outside_image']:2d} | "
              f"far visible {r['edges']['far']['visible']:2d} | depth est err {r['near_edge_error_m']}", flush=True)
    print('APPROACH sweep (holding the cloth in the LIFT pose):')
    for r in sweep:
        n = r['edges']['near']
        print(f"  near {r['table_near_m']:.2f} m: near edge visible {n['visible']:2d}/{EDGE_SAMPLES} "
              f"(cloth {n['hidden_by_cloth']:2d}, robot {n['hidden_by_robot']:2d}, out {n['outside_image']:2d}) "
              f"| far visible {r['edges']['far']['visible']:2d} | from near edge {r['near_edge_error_m']} "
              f"| from far edge {r['near_from_far_edge_error_m']}", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default='simulation/config/camera_visibility.yaml')
    p.add_argument('--output', default='simulation/results/camera_visibility')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--layouts', nargs='+', default=['nominal'], help="names from table_layouts, or 'all'")
    args = p.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text())
    robot_cfg, cloth_cfg = parse_inputs(cfg['robot_config'])
    cloth_cfg = load_config(cfg['cloth_config'])
    robot_cfg = copy.deepcopy(robot_cfg)
    robot_cfg['robot'].update(base_x_m=0., base_y_m=0., base_yaw_rad=0., pelvis_height_m=cfg['pelvis_height_m'])
    cloth_cfg['table']['position'] = [5., 0.]
    out = Path(args.output); out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    noise = cfg['camera']['depth_noise_ratio']
    poses = {k: {n: float(v) for n, v in p['joints'].items()} for k, p in cfg['poses'].items()}
    offset, offset_err = calibrate_offset(cfg, robot_cfg, cloth_cfg)
    layouts = cfg.get('table_layouts') or [{'name': 'nominal'}]
    wanted = [l['name'] for l in layouts] if args.layouts == ['all'] else args.layouts
    unknown = set(wanted) - {l['name'] for l in layouts}
    if unknown:
        p.error(f'unknown table layout: {sorted(unknown)}')
    for layout in layouts:
        if layout['name'] in wanted:
            print(f"== table layout {layout['name']}", flush=True)
            where = out if layout['name'] == 'nominal' else out / ('layout_' + layout['name'])
            run_layout(cfg, robot_cfg, cloth_cfg, poses, offset, offset_err, layout, where, rng, noise)
    print('grasp offset check (m):', offset_err)


if __name__ == '__main__':
    main()
