"""Distance to the spread table's edges from one head-camera depth image (no ROS).

The table top is fitted as a plane. Each edge is then the place where the
pixels stop agreeing with that plane, and its position is where that pixel's ray
meets the plane, not the extreme x of noisy 3D points: extreme points are
biased by depth noise, the ray is not.

An apparent edge is accepted only if the camera looks past it to something
below the table plane. If something above the plane (cloth, hand) starts there,
the real edge is hidden and no distance is given.

Frames: pelvis (x forward, y left, z up); optical (x right, y down, z forward);
K for integer pixel centres, as in ROS camera_info.
"""
import math

import numpy as np

X_RANGE_M = (0.1, 2.0)
Y_RANGE_M = 0.6
HEIGHT_SEARCH_M = 0.10        # around table_height_m - pelvis_height_m; the plane itself is measured
MAX_TILT_DEG = 10.0
PLANE_TOL_M = 0.015           # widened to 3 sigma for noisy depth
MAX_SIGMA_M = 0.02
MIN_PLANE_POINTS = 300
BLOCK_PX = 12                 # normals come from blocks: single-pixel normals drown in depth noise
BLOCK_TOL_M = 0.006
LOWER_M = 0.01                # level surfaces this far below another are a separate one
MIN_BLOCKS = 20
BIN_M = 0.02
Y_HALF_M = 0.20
OFF_CENTRE_M = 0.08           # a table further to one side than this is searched around its own middle
MIN_BIN_LENGTH_M = 0.03       # visible table needed in a bin to look for its edges
OUTSIDE_PX = (3, 8)           # rows beyond the edge that decide real / occluded
MIN_OUTSIDE_POINTS = 10
NEAR_BELOW_M = 0.005          # see _classify
FAR_BELOW_M = 0.05
VALID_RATIO = 0.6
LINE_TOL_M = 0.02
REFINE_M = 0.08
# Side edges (sideways position of the table), see _centre
MIN_SIDE_BINS = 4
SIDE_MARGIN_M = 0.03          # slices this far from the near and far edge: their corners are rounded or noisy
SIDE_BAND_M = (0.015, 0.06)   # beyond a side edge: must show something well below the table
WIDTH_TOL_M = 0.05


def estimate_table_edges(depth_m, K, T_pelvis_optical, table, stride=1, seed=0):
    """Edges of the table top at y = 0 in the pelvis frame.

    depth_m: (H, W) metres; 0, NaN and inf are missing.
    table: the `measured` section of config/spread_measured.yaml (table_depth_m,
        table_height_m and pelvis_height_m are used).
    stride: pixel thinning for the plane fit only; edges always use every pixel.
    Distances are None when they are not valid. near_from_far_m is where the near
    edge must be, given the far edge and the known table depth.
    centre_y_m is the pelvis y of the near edge's midpoint, from both side edges; it needs
    table_front_width_m and table_rear_width_m, and is None unless both sides are really seen.
    """
    depth = np.asarray(depth_m, dtype=float)
    K = np.asarray(K, dtype=float).reshape(3, 3)
    T = np.asarray(T_pelvis_optical, dtype=float).reshape(4, 4)
    out = {'near_m': None, 'near_valid': False, 'near_bins_ok': 0, 'near_bins_occluded': 0,
           'far_m': None, 'far_valid': False, 'far_bins_ok': 0, 'far_bins_occluded': 0,
           'near_from_far_m': None, 'centre_y_m': None, 'yaw_rad': None, 'plane_height_m': None,
           'n_table_points': 0, 'reason': ''}
    ok = np.isfinite(depth) & (depth > 0)
    v, u = np.indices(depth.shape)
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(depth.shape)], axis=-1)
    dirs = rays @ T[:3, :3].T
    cam = T[:3, 3]
    expected = table['table_height_m'] - table['pelvis_height_m']

    plane, sigma, n_points, level = _fit_plane(np.where(ok, depth, 0.), ok, rays, dirs, T[:3, :3], cam, expected,
                                               max(1, int(stride)), np.random.default_rng(seed))
    if plane is None:
        out['reason'] = 'no table plane'
        return out
    normal, offset = plane                         # normal . p = offset, normal z > 0
    out['n_table_points'] = n_points
    if sigma > MAX_SIGMA_M:
        out['reason'] = f'depth too noisy ({sigma * 100:.1f} cm)'
        return out
    tol = max(PLANE_TOL_M, 3 * sigma)

    # Where every pixel's ray meets the plane, and how high above it the pixel measured.
    cam_height = float(normal @ cam - offset)
    slope = dirs @ normal
    down = slope < -1e-6
    reach = np.where(down, -cam_height / np.where(down, slope, -1.), 0.)
    px, py = cam[0] + reach * dirs[..., 0], cam[1] + reach * dirs[..., 1]
    height = cam_height + np.where(ok, depth, 0.) * slope
    area = down & (px > cam[0] + .01) & (px < X_RANGE_M[1] + .5)

    n_bins = int(round(2 * Y_HALF_M / BIN_M))
    # Look for the near and far edge around the table's own middle, which may be to one side.
    on_table = down & ok & level & (np.abs(height) < tol)
    middle = float(np.median(py[on_table])) if on_table.any() else 0.
    middle = middle if abs(middle) > OFF_CENTRE_M else 0.
    area &= np.abs(py - middle) < Y_HALF_M
    index = np.where(area, np.floor((py - middle + Y_HALF_M) / BIN_M), -1).astype(int)
    order = np.argsort(index[area], kind='stable')
    flat = [a[area][order] for a in (index, px, height, ok, v, level)]
    cuts = np.searchsorted(flat[0], np.arange(n_bins + 1))
    image = _Image(K, T, depth.shape, plane)
    edges = {'near': [], 'far': []}
    for b in range(n_bins):
        x, h, valid, row, near_level = (a[cuts[b]:cuts[b + 1]] for a in flat[1:])
        y = middle - Y_HALF_M + (b + .5) * BIN_M
        span = _table_span(x, h, valid, near_level, tol)
        if span is None:
            continue
        ends = [_refine(side, rough, x, h, valid, tol, cam[0], cam_height)
                for side, rough in zip(('near', 'far'), span)]
        if ends[1] - ends[0] < MIN_BIN_LENGTH_M:
            continue
        for side, edge in zip(('near', 'far'), ends):
            edges[side].append((y, edge, _classify(side, edge, y, h, valid, row, sigma, image)))

    reasons, yaw = [], {}
    for side in ('near', 'far'):
        x0, yaw[side], n_ok, why = _fit_edge(edges[side], n_bins)
        out[side + '_bins_ok'] = n_ok
        out[side + '_bins_occluded'] = sum(e[2] == 'occluded' for e in edges[side])
        if x0 is None:
            reasons.append(f'{side} edge {why}')
        else:
            out[side + '_m'], out[side + '_valid'] = x0, True
    if out['far_valid']:
        out['near_from_far_m'] = out['far_m'] - table['table_depth_m'] / math.cos(yaw['far'])
    out['yaw_rad'] = yaw['near'] if out['near_valid'] else yaw['far']
    x0 = out['near_m'] if out['near_valid'] else out['near_from_far_m']
    if x0 is not None and table.get('table_front_width_m') and table.get('table_rear_width_m'):
        out['centre_y_m'] = _centre(x0, out['yaw_rad'], table, px, py, height, ok & down, level, tol)
    at = out['near_m'] if out['near_valid'] else (out['far_m'] if out['far_valid'] else 1.)
    out['plane_height_m'] = float((offset - normal[0] * at) / normal[2])
    out['reason'] = '; '.join(reasons)
    return out


# ------------------------------------------------------------------ plane
def _fit_plane(depth, ok, rays, dirs, R, cam, expected, stride, rng):
    """((normal, offset), height sigma, number of points, mask of pixels in or next to
    the plane's level blocks), or (None, None, 0, None)."""
    centres, corners = _level_blocks(depth, ok, dirs, cam, expected)
    plane, member = _ransac(centres, expected, rng)
    # Cloth lies on the table, never under it: prefer the lowest level surface.
    for _ in range(3):
        if plane is None:
            break
        below = np.flatnonzero(centres @ plane[0] - plane[1] < -LOWER_M)
        lower, _ = _ransac(centres[below], expected, rng, len(member) // 10)
        if lower is None:
            break
        plane, member = lower, np.flatnonzero(np.abs(centres @ lower[0] - lower[1]) < BLOCK_TOL_M)
    if plane is None:
        return None, None, 0, None
    pick, around = np.zeros(depth.shape, bool), np.zeros(depth.shape, bool)
    for row, col in corners[member]:
        pick[row:row + BLOCK_PX, col:col + BLOCK_PX] = True
        around[max(0, row - BLOCK_PX):row + 2 * BLOCK_PX, max(0, col - BLOCK_PX):col + 2 * BLOCK_PX] = True
    thin = np.zeros_like(pick)
    thin[::stride, ::stride] = True
    pick &= thin & ok
    z, r, d = depth[pick], rays[pick], dirs[pick]
    points = cam + z[:, None] * d
    need = max(30, MIN_PLANE_POINTS // stride ** 2)

    def spread(plane):
        h = points @ plane[0] - plane[1]
        close = np.abs(h[np.abs(h) < 3 * MAX_SIGMA_M])
        return h, 1.4826 * float(np.median(close)) if len(close) else math.inf
    h, sigma = spread(plane)
    for _ in range(4):
        # A plane is linear in inverse depth, where only the measured depth is noisy. Least squares
        # on x, y, z would tilt the plane because the noise moves points along slanted rays.
        inside = np.abs(h) < max(PLANE_TOL_M, 3 * sigma)
        if np.count_nonzero(inside) < need:
            return None, None, 0, None
        a = r[inside] * z[inside][:, None]
        plane = _from_inverse_depth(np.linalg.lstsq(a, np.ones(len(a)), rcond=None)[0], R, cam, expected)
        if plane is None:
            return None, None, 0, None
        h, sigma = spread(plane)
    return plane, sigma, int(np.count_nonzero(np.abs(h) < max(PLANE_TOL_M, 3 * sigma))), around


def _ransac(points, expected, rng, at_least=0):
    """(plane, member indices) of the plane through most block centres, or (None, None)."""
    at_least = max(at_least, MIN_BLOCKS)
    if len(points) < at_least:
        return None, None
    best, members, best_score = None, [], 0.
    for _ in range(150):
        a, b, c = points[rng.choice(len(points), 3, replace=False)]
        plane = _plane(np.cross(b - a, c - a), a, expected)
        if plane is None:
            continue
        # Weighted by closeness: a slightly tilted plane can graze both the table and the cloth
        # lying on it, and would win on the number of blocks alone.
        fit = 1 - ((points @ plane[0] - plane[1]) / BLOCK_TOL_M) ** 2
        score = fit[fit > 0].sum()
        if score > best_score:
            best, members, best_score = plane, np.flatnonzero(fit > 0), score
    return (best, members) if len(members) >= at_least else (None, None)


def _plane(normal, point, expected):
    """Oriented (normal, offset) if it is level enough and near the expected height, else None."""
    size = np.linalg.norm(normal)
    if size < 1e-9:
        return None
    normal = normal / size * (1. if normal[2] >= 0 else -1.)
    if normal[2] < math.cos(math.radians(MAX_TILT_DEG)):
        return None
    if abs(point[2] - expected) > HEIGHT_SEARCH_M:
        return None
    return normal, float(normal @ point)


def _from_inverse_depth(coef, R, cam, expected):
    """Pelvis-frame plane from 1/z = coef . ray, i.e. coef . p = 1 in the optical frame."""
    normal = R @ coef
    if abs(normal[2]) < 1e-9:
        return None
    # Its height where the table is expected, not at the camera.
    z = cam[2] + (1. - normal[0] * (1. - cam[0]) + normal[1] * cam[1]) / normal[2]
    return _plane(normal, np.array([1., 0., z]), expected)


def _level_blocks(depth, ok, dirs, cam, expected):
    """Centres (pelvis) and top-left pixels of half-overlapping pixel blocks that are
    level surfaces near the expected table height."""
    n, half = BLOCK_PX, BLOCK_PX // 2
    rows, cols = depth.shape[0] // half, depth.shape[1] // half

    def sums(a):
        a = a[:rows * half, :cols * half].reshape(rows, half, cols, half, -1).sum((1, 3))
        return (a[:-1, :-1] + a[1:, :-1] + a[:-1, 1:] + a[1:, 1:]).reshape((rows - 1) * (cols - 1), -1)
    p = dirs * depth[..., None]                             # camera-centred, zero where depth is missing
    count = sums(ok.astype(float))[:, 0]
    total = sums(p)
    centre = cam + total / np.maximum(count, 1)[:, None]
    keep = np.flatnonzero((count >= n * n / 2) & (centre[:, 0] > X_RANGE_M[0]) & (centre[:, 0] < X_RANGE_M[1])
                          & (np.abs(centre[:, 1]) < Y_RANGE_M)
                          & (np.abs(centre[:, 2] - expected) < HEIGHT_SEARCH_M))
    i, j = np.triu_indices(3)
    upper = sums(p[..., i] * p[..., j])[keep]
    ata = np.zeros((len(keep), 3, 3))
    ata[:, i, j] = ata[:, j, i] = upper
    # Inverse-depth plane of each block, normal . p = 1.
    normal = np.linalg.solve(ata + 1e-9 * np.eye(3), total[keep][..., None])[..., 0]
    level = np.abs(normal[:, 2]) > math.cos(math.radians(MAX_TILT_DEG)) * np.linalg.norm(normal, axis=1)
    keep = keep[level]
    return centre[keep], np.column_stack(np.divmod(keep, cols - 1)) * half


# ------------------------------------------------------------------ edges
class _Image:
    """Projects points of the table plane into the image."""

    def __init__(self, K, T, shape, plane):
        self.K, self.R, self.t, self.shape = K, T[:3, :3], T[:3, 3], shape
        self.normal, self.offset = plane

    def row(self, x, y):
        z = (self.offset - self.normal[0] * x - self.normal[1] * y) / self.normal[2]
        p = self.R.T @ (np.array([x, y, z]) - self.t)
        return float(self.K[1, 1] * p[1] / p[2] + self.K[1, 2]) if p[2] > 1e-6 else math.inf


def _table_span(x, h, valid, level, tol):
    """(near, far) ends of the longest stretch of x that is mostly table, or None.

    Being at table height is not enough: hanging cloth crosses that height too.
    """
    x, table = x[valid], (np.abs(h) < tol)[valid] & level[valid]
    if len(x) < 20:
        return None
    order = np.argsort(x, kind='stable')
    x = x[order]
    score = np.where(table[order], 1., -1.)
    total = np.concatenate([[0.], np.cumsum(score)])      # maximum-sum interval
    low = np.minimum.accumulate(total)
    end = int(np.argmax(total - low))
    start = int(np.argmin(total[:end + 1]))
    if end - start < 20 or x[end - 1] - x[start] < MIN_BIN_LENGTH_M:
        return None
    return float(x[start]), float(x[end - 1])


def _refine(side, rough, x, h, valid, tol, cam_x, cam_height):
    """Edge position that best splits the pixels around `rough` into table and not table.

    A table pixel costs its distance from the plane; any other pixel costs 0.5. Below the
    near edge the camera also sees the front face of the table top, which would pass as
    table for its first pixels, so pixels there may instead match a vertical face.
    """
    use = valid & (np.abs(x - rough) < REFINE_M)
    x, h = x[use], h[use]
    rows = np.unique(np.round(x, 4))
    splits = np.unique(np.concatenate([(rows[1:] + rows[:-1]) / 2, np.arange(rough - .06, rough + .06, .001)])) \
        if side == 'near' else (rows[1:] + rows[:-1]) / 2
    if len(splits) == 0:
        return rough
    table_cost = np.minimum(np.abs(h) / tol, 1.)
    beyond = splits[:, None] - x[None]                     # > 0: pixel is nearer than the split
    if side == 'near':
        face = -cam_height * beyond / (x - cam_x)
        other = np.minimum(np.abs(h - face) / tol, .5)
        cost = np.where(beyond > 0, other, table_cost).sum(1)
    else:
        cost = np.where(beyond > 0, table_cost, .5).sum(1)
    best = splits[cost <= cost.min() + 1e-9]
    return float((best[0] + best[-1]) / 2)


def _classify(side, edge, y, h, valid, row, sigma, image):
    """'ok', 'occluded', 'unknown' (missing or ambiguous depth) or 'outside' the image.

    The rows just beyond a real edge show something below the table plane: that ray
    crossed the plane without hitting the table. Beyond the far edge that is the floor,
    far below. Beyond the near edge the first rows show the front face of the table top,
    only 1-2 cm below the plane, so a 5 cm step there would reject real edges.
    """
    beyond = row - image.row(edge, y)
    if side == 'far':
        beyond = -beyond
    band = (beyond >= OUTSIDE_PX[0] - .5) & (beyond < OUTSIDE_PX[1] + .5)
    if np.count_nonzero(band) < MIN_OUTSIDE_POINTS:
        return 'outside'
    seen = band & valid
    n = np.count_nonzero(seen)
    if n < max(MIN_OUTSIDE_POINTS, np.count_nonzero(band) / 2):
        return 'unknown'
    level = float(np.median(h[seen]))
    margin = max(NEAR_BELOW_M, 5 * sigma / math.sqrt(n))
    if level > margin:
        return 'occluded'
    return 'ok' if level < -(margin if side == 'near' else FAR_BELOW_M) else 'unknown'


def _fit_edge(edges, n_bins):
    """Line through the real edge bins: (x at y = 0, table yaw, bins used, why not valid)."""
    real = np.array([(y, x) for y, x, kind in edges if kind == 'ok'])
    need = math.ceil(VALID_RATIO * n_bins)
    used = len(real)
    if used >= need:
        i, j = np.triu_indices(used, 1)
        slope = float(np.median((real[j, 1] - real[i, 1]) / (real[j, 0] - real[i, 0])))
        middle = float(np.median(real[:, 1] - slope * real[:, 0]))
        real = real[np.abs(real[:, 1] - slope * real[:, 0] - middle) < LINE_TOL_M]
        used = len(real)
        if used >= need:
            slope, x0 = np.polyfit(real[:, 0], real[:, 1], 1)
            return float(x0), float(-math.atan(slope)), used, ''
        return None, None, used, f'not straight ({used}/{n_bins} bins on a line)'
    kinds = [e[2] for e in edges]
    counts = {'occluded': kinds.count('occluded'), 'outside image': kinds.count('outside'),
              'depth unclear': kinds.count('unknown'), 'table not visible': n_bins - len(kinds)}
    worst = max(counts, key=counts.get)
    return None, None, used, f'{worst} ({counts[worst]}/{n_bins} bins)'


def _centre(x0, yaw, table, px, py, height, valid, level, tol):
    """Pelvis y of the near edge's midpoint, or None. The table is cut into slices parallel to its near
    edge; a slice counts only if both its ends are real edges and it has the known width there."""
    c, s = math.cos(yaw), math.sin(yaw)
    ahead, left = (px - x0) * c + py * s, -(px - x0) * s + py * c      # from where the near edge crosses y = 0
    front, rear, length = (table[k] for k in ('table_front_width_m', 'table_rear_width_m', 'table_depth_m'))
    first, last = SIDE_MARGIN_M, length - SIDE_MARGIN_M
    use = valid & (ahead > first) & (ahead < last)
    ahead, left, height, level = ahead[use], left[use], height[use], level[use]
    index = np.floor((ahead - first) / BIN_M).astype(int)
    order = np.argsort(index, kind='stable')
    index, left, height, level = index[order], left[order], height[order], level[order]
    n = int(math.ceil((last - first) / BIN_M))
    cuts, middles = np.searchsorted(index, np.arange(n + 1)), []
    for b in range(n):
        v, h, near_level = (a[cuts[b]:cuts[b + 1]] for a in (left, height, level))
        span = _table_span(v, h, np.ones(len(v), bool), near_level, tol)
        if span is None:
            continue
        width = front + (rear - front) * (first + (b + .5) * BIN_M) / length
        if abs(span[1] - span[0] - width) > WIDTH_TOL_M:
            continue
        beyond = [h[(v < span[0] - SIDE_BAND_M[0]) & (v > span[0] - SIDE_BAND_M[1])],
                  h[(v > span[1] + SIDE_BAND_M[0]) & (v < span[1] + SIDE_BAND_M[1])]]
        if all(len(q) >= MIN_OUTSIDE_POINTS and np.median(q) < -FAR_BELOW_M for q in beyond):
            middles.append((span[0] + span[1]) / 2)
    if len(middles) < MIN_SIDE_BINS:
        return None
    return float(np.median(middles)) * c
