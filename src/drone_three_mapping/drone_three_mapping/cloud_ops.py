"""Per-camera depth -> point-cloud operations (pure numpy/scipy, no ROS). Every function works in ONE frame and says which."""
import numpy as np


def depth_to_points(depth, fx, fy, cx, cy, stride=4, min_range=0.28, max_range=6.0, depth_scale=1.0):
    """Depth image -> (N,3) points in the camera OPTICAL frame (x right, y down, z forward).
    depth: float metres (NaN/inf/<=0 = no return) or integer raw units * depth_scale. Invalid pixels are REMOVED, never turned into
    zeros or far points (missing depth - e.g. on glass - must stay UNKNOWN, not become free or occupied).
    z is used as range gate (z is the D435i's depth definition). Returns (points, pixel_valid_fraction_of_sampled_pixels)."""
    d = np.asarray(depth)[::stride, ::stride].astype(np.float32) * np.float32(depth_scale)
    v, u = np.mgrid[0:d.shape[0], 0:d.shape[1]]
    u = u * stride
    v = v * stride
    with np.errstate(invalid='ignore'):
        ok = np.isfinite(d) & (d >= min_range) & (d <= max_range)
    n_ok = int(ok.sum())
    z = d[ok].astype(np.float64)
    x = (u[ok] - cx) * z / fx
    y = (v[ok] - cy) * z / fy
    return np.stack([x, y, z], 1), n_ok / max(d.size, 1)


def transform_points(pts, R, t):
    """p_out = R p + t. R (3,3) rotation, t (3,)."""
    return np.asarray(pts, np.float64) @ np.asarray(R, np.float64).T + np.asarray(t, np.float64)


def voxel_downsample(pts, res):
    """Centroid per voxel of size `res` (also removes duplicate points). Order is not preserved."""
    if len(pts) == 0:
        return pts
    k3 = np.floor(pts / res).astype(np.int64)
    k3 -= k3.min(axis=0)
    span = k3.max(axis=0) + 1
    if float(span[0]) * float(span[1]) * float(span[2]) < 2.0 ** 62:      # one int64 key per voxel: 1-D unique is several times faster than axis=0
        key = (k3[:, 0] * span[1] + k3[:, 1]) * span[2] + k3[:, 2]
        _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    else:
        _, inv, cnt = np.unique(k3, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    out = np.empty((len(cnt), 3))
    for a in range(3):
        out[:, a] = np.bincount(inv, weights=pts[:, a]) / cnt
    return out


def statistical_outlier_removal(pts, k=8, std_ratio=2.0):
    """PCL-style: drop points whose mean distance to their k neighbours exceeds mean + std_ratio*std of that statistic."""
    if len(pts) <= k + 1:
        return pts, np.ones(len(pts), bool)
    from scipy.spatial import cKDTree
    d, _ = cKDTree(pts).query(pts, k=k + 1)
    m = d[:, 1:].mean(axis=1)
    keep = m <= m.mean() + std_ratio * m.std()
    return pts[keep], keep


def ground_mask(pts_map, floor_z, band):
    """True for points that are NOT ground: z > floor_z + band (map frame, z up). Ground points still clear free space but never
    mark OCCUPIED; obstacles lower than `band` are therefore not mapped (documented limit)."""
    return pts_map[:, 2] > floor_z + band
