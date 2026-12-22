#!/usr/bin/env python3
"""Replay a recorded run (mock_world.py --record) with a fine cloth held by the fingers alone. SIMULATION ONLY.

While somebody watches, the cloth is coarse and fixed to the closed hands, because the fine one is several times
slower than real time. This repeats the same motion of the robot with the fine cloth and nothing fixed, and
says whether the cloth is still in both hands at every step. Standing still is skipped.

  python3 simulation/replay_fingers.py /tmp/run1 /tmp/run1_fingers      reads and writes PATH.npz and PATH.mjb
"""
import argparse
import os
import time

os.environ.setdefault('MUJOCO_GL', 'egl')
import numpy as np
import yaml

from cloth_physics import IN_HAND, SIDES, ClothPhysics, mujoco
from mock_world import GRASP_OFFSET, furniture, rotz

SLACK_S = 1.      # kept of every pause, for the cloth to settle


def in_hands(physics):
    """Cloth points in each closed hand."""
    d, out = physics.data, []
    for side in SIDES:
        body = physics.hands[side]
        local = (d.flexvert_xpos - d.xpos[body]) @ d.xmat[body].reshape(3, 3)
        place = IN_HAND * [1., 1. if side == 'left' else -1., 1.]
        out.append(int((np.linalg.norm((local - place) / [1., 1., 1.5], axis=1) < .035).sum()))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('recording')
    p.add_argument('output')
    p.add_argument('--cloth-near', type=float, default=.80)
    p.add_argument('--table-near', type=float, default=.96)
    args = p.parse_args()
    m = yaml.safe_load(open('config/spread_measured.yaml'))['measured']
    pick = yaml.safe_load(open('config/spread_walk.yaml'))['pick']
    s, yaw = pick['scoop'], -np.pi / 2
    length, width = m['cloth_length_m'], m['cloth_width_m']
    edge = np.array([0., -args.cloth_near]) + .01 * rotz(yaw)[:2, 0]
    room = (furniture((args.table_near, 0.), 0., m['table_depth_m'], m['table_front_width_m'], m['table_height_m'], (60, 110, 160)) +
            furniture(edge, yaw, length + .10 - s['overhang_m'], width + .10, s['stand_height_m'], (90, 150, 90)))
    camera = {**yaml.safe_load(open('simulation/config/camera_visibility.yaml'))['camera'], 'size': (320, 240)}
    base = [0., 0., 0.]
    physics = ClothPhysics(room, edge, yaw, s['stand_height_m'], (length, width), (.03, .03), m['pelvis_height_m'],
                           GRASP_OFFSET, pick['hands']['positions'], base, camera=camera, start=False, fine=True,
                           overhang=s['overhang_m'])
    old, run = mujoco.MjModel.from_binary_path(args.recording + '.mjb'), np.load(args.recording + '.npz')
    names = physics.followed
    poses = run['qpos'][:, [old.joint(n).qposadr[0] for n in names]]
    finger = run['qpos'][:, old.joint('L_ring_proximal_joint').qposadr[0]] > .5 * pick['hands']['positions'][4]
    labels, times = run['label'], run['time_s']
    physics.target[:] = poses[0]
    base[:] = poses[0][:3].tolist()
    physics.data.qpos[physics.qadr] = poses[0]
    physics.recording, still, closed, stage, start = [], 0., False, '', time.time()
    for i in range(1, len(times)):
        dt = float(times[i] - times[i - 1])
        moving = np.abs(poses[i] - poses[i - 1]).max() > 2e-4 or finger[i] != closed
        still = 0. if moving else still + dt
        if still > SLACK_S:
            continue
        if finger[i] != closed:
            closed, still = bool(finger[i]), -1.5      # give the fingers time
            physics.fingers(pick['hands']['positions'] if closed else [0.] * 6, pick['hands']['duration_s'] if closed else 1.)
        steps = max(1, round(dt / physics.step_s))
        for k in range(steps):
            pose = poses[i - 1] + (poses[i] - poses[i - 1]) * (k + 1) / steps
            base[:] = pose[:3].tolist()
            physics.target[3:] = pose[3:]
            physics.step()
        if physics.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
            raise SystemExit('the cloth simulation diverged')
        physics.recording.append((physics.data.time, labels[i], physics.data.qpos.copy()))
        name = str(labels[i]).split()[0] if str(labels[i]).split() else ''
        if name != stage:
            stage = name
            print(f'{physics.data.time:6.1f} s  {stage:18s} fingers {"closed" if closed else "open"}  '
                  f'cloth points in left, right hand: {in_hands(physics)}  ({time.time() - start:.0f} s)', flush=True)
    top, near = m['table_height_m'], args.table_near
    points = physics.data.flexvert_xpos
    on = points[np.abs(points[:, 2] - top) < .03]
    print('end: cloth on the table from', np.round(on.min(0)[:2], 3) if len(on) else None, 'to',
          np.round(on.max(0)[:2], 3) if len(on) else None, f'(table x {near} to {near + m["table_depth_m"]}, '
          f'y -{m["table_front_width_m"] / 2} to {m["table_front_width_m"] / 2})')
    print('corners', physics.corners().round(3).tolist())
    physics.save(args.output)


if __name__ == '__main__':
    main()
