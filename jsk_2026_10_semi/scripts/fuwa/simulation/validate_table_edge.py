#!/usr/bin/env python3
"""Check perception/table_edge.py against the simulated frames of camera_visibility.py.

SIMULATION ONLY. Every saved frame (all table layouts) is estimated as rendered, with
depth noise, and with noise plus missing pixels, and compared with the true table
position. Exits with 1 if a criterion fails.

  MUJOCO_GL=egl simulation/.venv/bin/python simulation/camera_visibility.py --layouts all
  python3 simulation/validate_table_edge.py
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'perception'))
from table_edge import estimate_table_edges  # noqa: E402

MAX_ERROR_M = 0.015
CASES = [('exact', 0., 0.), ('noise 1%', .01, 0.), ('noise 2%', .02, 0.),
         ('noise 1% + 5% missing', .01, .05), ('noise 2% + 5% missing', .02, .05)]
# required: must be valid and accurate; forbidden: must be invalid; any: accurate if valid.
EXPECT = {'A_start_no_cloth': ('required', 'required'), 'B_lift_holding_before_walk': ('any', 'required'),
          'D_after_lower': ('forbidden', 'required'), 'E_after_draw': ('forbidden', 'required'),
          'F_after_spread': ('forbidden', 'forbidden')}


def expectation(name, near):
    if name in EXPECT:
        return EXPECT[name]
    if name.startswith('G_'):
        return 'required', 'any'             # cloth lies over the near edge: about 1 cm in front of it
    if near >= .555:
        return 'forbidden', 'required'
    return 'forbidden', ('any' if near >= .455 else 'forbidden')   # far edge partly hidden at 0.51, 0.46


def check(rule, valid, error):
    if rule == 'forbidden':
        return not valid
    return (rule == 'any' and not valid) or (valid and abs(error) <= MAX_ERROR_M)


def run(job):
    path, seeds, first = job
    f = np.load(path)
    table = {k: float(f[k]) for k in ('table_depth_m', 'table_height_m', 'pelvis_height_m')}
    near, yaw = float(f['near_m']), float(f['table_yaw_rad'])
    rules = expectation(path.stem, near)
    rows = []
    for case, noise, missing in CASES:
        for seed in range(first, first + (seeds if noise or missing else 1)):
            rng = np.random.default_rng(seed)
            depth = f['depth_m'] * (1 + noise * rng.standard_normal(f['depth_m'].shape))
            depth[rng.random(depth.shape) < missing] = 0.
            r = estimate_table_edges(depth, f['K'], f['T_pelvis_optical'], table)
            near_err = r['near_m'] - near if r['near_valid'] else None
            far_err = r['near_from_far_m'] - near if r['far_valid'] else None
            rows.append({'case': case, 'seed': seed, 'frame': path.stem, 'near_true_m': near,
                         'near_error_m': near_err, 'far_error_m': far_err,
                         'yaw_error_deg': None if r['yaw_rad'] is None else math.degrees(r['yaw_rad'] - yaw),
                         'pass': check(rules[0], r['near_valid'], near_err) and check(rules[1], r['far_valid'], far_err),
                         'rules': rules, 'estimate': r})
    return rows


def frame_files(root):
    files = []
    for base in [root, *sorted(root.glob('layout_*'))]:
        for sub in ('frames', 'approach_sweep/frames'):
            files += sorted((base / sub).glob('*.npz'))
    return files


def layout_of(path, root):
    first = path.relative_to(root).parts[0]
    return first[len('layout_'):] if first.startswith('layout_') else 'nominal'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--frames', type=Path, default=Path('simulation/results/camera_visibility'))
    p.add_argument('--seeds', type=int, default=3, help='random draws per noisy case')
    p.add_argument('--first-seed', type=int, default=0)
    p.add_argument('--jobs', type=int, default=4)
    args = p.parse_args()
    files = frame_files(args.frames)
    if not files:
        p.error(f'no frames under {args.frames}; run camera_visibility.py first')
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = []
        for path, part in zip(files, pool.map(run, [(f, args.seeds, args.first_seed) for f in files])):
            for r in part:
                r['layout'] = layout_of(path, args.frames)
            rows += part
    (args.frames / 'table_edge_validation.json').write_text(json.dumps(rows, indent=1))

    def show(values):
        got = [v for v in values if v is not None]
        if not got:
            return 'invalid'
        text = f'{min(got) * 100:+.1f}..{max(got) * 100:+.1f} cm'
        return text if len(got) == len(values) else f'{text} ({len(got)}/{len(values)} valid)'
    print('| frame | near | near edge error | far edge - depth error | pass |\n|---|---|---|---|---|')
    keys = sorted({(-r['near_true_m'], r['frame'][0] == 'w', r['frame']) for r in rows})
    for _, _, name in sorted(keys, key=lambda k: (k[0], k[2])):
        s = [r for r in rows if r['frame'] == name]
        print(f"| {name} | {s[0]['near_true_m']:.2f} m | {show([r['near_error_m'] for r in s])} | "
              f"{show([r['far_error_m'] for r in s])} | {sum(r['pass'] for r in s)}/{len(s)} |")
    print()
    for case, _, _ in CASES:
        s = [r for r in rows if r['case'] == case]
        far = [r['far_error_m'] for r in s if r['far_error_m'] is not None]
        yaw = [abs(r['yaw_error_deg']) for r in s if r['yaw_error_deg'] is not None]
        print(f"{case}: {sum(r['pass'] for r in s)}/{len(s)} pass, far-edge mean error {np.mean(far) * 100:+.2f} cm, "
              f'largest yaw error {max(yaw):.1f} deg')
    bad = [r for r in rows if not r['pass']]
    for r in bad[:40]:
        print(f"FAIL {r['layout']} / {r['frame']} / {r['case']} #{r['seed']}: near {r['near_error_m']} far {r['far_error_m']} "
              f"rules {r['rules']} | {r['estimate']['reason']}")
    print(f'{len(rows) - len(bad)}/{len(rows)} pass')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
