#!/usr/bin/env python3
"""How much can go wrong before the cloth no longer ends up spread on the table?

SIMULATION ONLY (MuJoCo, no ROS). Replays the recorded stage poses with cloth
physics (LIFT -> walk -> LOWER -> walk -> SPREAD -> release), changing one thing at
a time: where the walks stop, the table's sideways offset and yaw, the cloth, and
whether both hands let go together. The cloth is pinned to the hands (no finger
grasp), the pelvis is fixed and walking moves the table, as in camera_visibility.py.

  MUJOCO_GL=egl simulation/.venv/bin/python simulation/spread_robustness.py
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import copy
import json
import math
from multiprocessing import get_context
from pathlib import Path
import sys

import mujoco
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_visibility as cv  # noqa: E402
from evaluate_cloth import evaluate  # noqa: E402

# Provisional: as in config/g1_deployment_search.yaml (coverage 0.60, 75 % of the cloth near the top).
MIN_COVERAGE, MIN_ON_TABLE, NEAR_TOP_M = .60, .75, .025
CASES = [('baseline', {})]
CASES += [(f'DRAW stops {d * 100:+.0f} cm', {'draw': d}) for d in (-.08, -.05, -.03, .03, .05, .08, .12)]
CASES += [(f'APPROACH stops {d * 100:+.0f} cm', {'approach': d}) for d in (-.05, .05, .10)]
CASES += [(f'table {d * 100:+.0f} cm sideways', {'y': d}) for d in (-.10, -.05, .05, .10)]
CASES += [(f'table yaw {d:+.0f} deg', {'yaw': d}) for d in (-10, -5, 5, 10)]
CASES += [(f'cloth {k} x{f:g}', {k: f}) for k, fs in
          (('young', (.1, .3, 2)), ('friction', (.3, .6, 2)), ('mass', (.5, 2)), ('damping', (.3, 3))) for f in fs]
# Real cloth hardly stretches; the default cloth does. Stiffer cloth diverges without a smaller timestep.
CASES += [(f'stiff cloth x{f}, DRAW {d * 100:+.0f} cm', {'young': f, 'timestep': dt, 'draw': d})
          for f, dt, ds in ((5, .0005, (-.05, -.03, 0., .03, .05, .08)), (10, .00025, (-.03, 0., .05))) for d in ds]
CASES += [(f'one hand lets go {t} s later', {'late': t}) for t in (.5, 1.5)]


def run(job):
    name, change, config, picture = job
    cfg = yaml.safe_load(Path(config).read_text())
    robot, _ = cv.parse_inputs(cfg['robot_config'])
    robot = copy.deepcopy(robot)
    robot['robot'].update(base_x_m=0., base_y_m=0., base_yaw_rad=0., pelvis_height_m=cfg['pelvis_height_m'])
    cloth = cv.load_config(cfg['cloth_config'])
    cloth['table']['position'] = [5., 0.]
    offset, _ = cv.calibrate_offset(cfg, robot, cloth)
    for key in ('young', 'mass', 'damping', 'friction'):
        cloth['cloth'][key] *= change.get(key, 1.)
    cloth['table']['friction'] *= change.get('friction', 1.)   # a contact uses the larger of the two
    poses = {k: {n: float(v) for n, v in p['joints'].items()} for k, p in cfg['poses'].items()}
    near, t = cfg['table_near_m'], cloth['table']
    layout = {'y_m': change.get('y', 0.), 'yaw_deg': change.get('yaw', 0.)}
    sim = cv.Sim(cfg, robot, cloth, True, poses['LIFT'], offset, layout)
    sim.model.opt.timestep = change.get('timestep', sim.model.opt.timestep)
    edges = np.unique(np.sort(sim.model.flex_edge.reshape(-1, 2), axis=1), axis=0)
    length = lambda: np.linalg.norm(np.diff(sim.data.flexvert_xpos[edges], axis=1)[:, 0], axis=1)
    rest = length()
    out = {'name': name, 'change': change, 'stretch': 1.}

    def move(seconds, near_to=None, pose_to=None):
        n = max(1, round(seconds / .1))
        near_from, pose_from = sim.near, sim.pose
        for i in range(n):
            kw = {}
            if near_to is not None:
                kw['near_fn'] = lambda u, i=i: near_from + (near_to - near_from) * (i + u) / n
            if pose_to is not None:
                kw['pose_fn'] = lambda u, i=i: cv.lerp_pose(pose_from, pose_to)((i + u) / n)
            sim.run(.1, **kw)
            if any(w.number for w in sim.data.warning) or not np.isfinite(sim.data.flexvert_xpos).all():
                raise FloatingPointError('simulation diverged')
            out['stretch'] = max(out['stretch'], float((length() / rest).max()))
    try:
        sim.set_table(near['START'])
        move(2.)
        for stop, pose in ((near['APPROACH'] + change.get('approach', 0.), 'LOWER'),
                           (near['DRAW'] + change.get('draw', 0.), 'SPREAD')):
            move(abs(sim.near - stop) / cfg['walk_speed_m_s'], near_to=stop)
            move(1.)
            move(2., pose_to=poses[pose])
            move(1.)
        grips = [i for i in range(sim.model.neq)
                 if (mujoco.mj_id2name(sim.model, mujoco.mjtObj.mjOBJ_EQUALITY, i) or '').startswith('grip_')]
        assert len(grips) == 2
        sim.data.eq_active[grips[0]] = 0
        if change.get('late'):
            move(change['late'])
        sim.data.eq_active[grips[1]] = 0
        move(2.)
        v = sim.data.flexvert_xpos.copy()
        # Table frame of evaluate_cloth: x from the table centre, z in the world.
        centre, rot = cv.table_pose(sim.near, t['depth'], layout['y_m'], math.radians(layout['yaw_deg']))
        local = v.copy()
        local[:, :2] = (v[:, :2] - centre) @ rot
        half = (t['front_width'] + (t['rear_width'] - t['front_width']) * (local[:, 0] / t['depth'] + .5)) / 2
        on = (abs(local[:, 0]) <= t['depth'] / 2) & (abs(local[:, 1]) <= half) & \
            (abs(v[:, 2] - t['height']) < NEAR_TOP_M)
        out.update(coverage=float(cover(local, sim, t)), on_table=float(on.mean()),
                   far_gap_cm=float((t['depth'] / 2 - local[:, 0].max()) * 100),
                   near_overhang_cm=float((-t['depth'] / 2 - local[:, 0].min()) * 100),
                   lowest_cm=float((v[:, 2].min() - t['height']) * 100))
        out['pass'] = out['coverage'] >= MIN_COVERAGE and out['on_table'] >= MIN_ON_TABLE
        if picture:
            cam = mujoco.MjvCamera()
            cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [.35, 0, .75], 1.9, 125, -28
            opt = mujoco.MjvOption(); opt.geomgroup[cv.TABLE_GROUP] = 1
            sim.renderer.update_scene(sim.data, camera=cam, scene_option=opt)
            from PIL import Image, ImageDraw
            img = Image.fromarray(sim.renderer.render()).resize((424, 240))
            ImageDraw.Draw(img).text((6, 6), f"{name}: {'ok' if out['pass'] else 'FAIL'} {out['coverage']:.0%}", fill='white')
            img.save(picture)
    except (FloatingPointError, mujoco.FatalError) as exc:
        out.update(error=str(exc), **{'pass': False})
    sim.renderer.close()
    return out


def cover(local, sim, t):
    """Fraction of the (trapezoidal) table top under the cloth."""
    faces = sim.model.flex_elem.reshape(-1, 3)
    table = {**t, 'position': [0., 0.], 'width': t['rear_width']}
    return evaluate(local, faces, table, 0., height_tolerance=NEAR_TOP_M)['coverage_fraction']


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default='simulation/config/camera_visibility.yaml')
    p.add_argument('--output', type=Path, default=Path('simulation/results/spread_robustness'))
    p.add_argument('--jobs', type=int, default=8)
    p.add_argument('--only', help='run the cases whose name contains this')
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cases = [c for c in CASES if not args.only or args.only in c[0]]
    jobs = [(n, c, args.config, str(args.output / f'{i:02d}.png')) for i, (n, c) in enumerate(cases)]
    with ProcessPoolExecutor(args.jobs, mp_context=get_context('spawn')) as pool:
        rows = []
        print('| change | result | coverage | cloth on top | gap to far edge | lowest | stretch |\n|---|---|---|---|---|---|---|')
        for r in pool.map(run, jobs):
            rows.append(r)
            print(f"| {r['name']} | {r['error']} |" if 'error' in r else
                  f"| {r['name']} | {'ok' if r['pass'] else 'FAIL'} | {r['coverage']:.0%} | {r['on_table']:.0%} | "
                  f"{r['far_gap_cm']:+.1f} cm | {r['lowest_cm']:+.1f} cm | {r['stretch']:.2f} |", flush=True)
    (args.output / 'summary.json').write_text(json.dumps(rows, indent=1))
    cv.montage([j[3] for j in jobs if Path(j[3]).is_file()], args.output / 'montage.png', cols=5, scale=1.)


if __name__ == '__main__':
    main()
