import numpy as np
from drone_three_mapping import cloud_ops as C


def test_depth_to_points_known_plane_and_invalid_removed():
    d = np.full((48, 64), 2.0, np.float32)
    d[0:10, :] = np.nan
    d[10:20, :] = 0.0
    d[20:24, :] = np.inf
    d[24:28, :] = 0.1          # below min range
    d[28:32, :] = 30.0         # beyond max range
    pts, vf = C.depth_to_points(d, 50, 50, 32, 24, stride=1, min_range=0.28, max_range=6.0)
    assert np.allclose(pts[:, 2], 2.0) and len(pts) == 64 * 16
    assert abs(vf - 16 / 48) < 1e-9
    i = np.argmin(np.abs(pts[:, 0] + 32 * 2 / 50) + np.abs(pts[:, 1] - (32 - 24) * 2 / 50))
    assert abs(pts[i, 0] - (0 - 32) * 2 / 50) < 1e-6          # u=0 -> x = (0-cx)*z/fx


def test_uint16_scale():
    d = np.full((8, 8), 2000, np.uint16)
    pts, _ = C.depth_to_points(d, 10, 10, 4, 4, stride=1, depth_scale=0.001)
    assert np.allclose(pts[:, 2], 2.0)


def test_voxel_downsample_dedup_centroid():
    p = np.array([[0.01, 0.01, 0.01], [0.03, 0.03, 0.03], [1.01, 0, 0]])
    q = C.voxel_downsample(p, 0.1)
    assert len(q) == 2 and any(np.allclose(r, [0.02, 0.02, 0.02]) for r in q)
    assert len(C.voxel_downsample(np.vstack([p, p]), 0.1)) == 2        # duplicates (camera overlap) merged


def test_outlier_removal_drops_isolated_points():
    rng = np.random.default_rng(1)
    plane = np.c_[rng.uniform(0, 1, (500, 2)), np.zeros(500)]
    out = np.array([[0.5, 0.5, 2.0], [3, 3, 3.0]])
    q, keep = C.statistical_outlier_removal(np.vstack([plane, out]), k=8, std_ratio=2.0)
    assert not keep[-2:].any() and keep[:500].mean() > 0.9


def test_ground_mask():
    p = np.array([[0, 0, 0.05], [0, 0, 0.5]])
    assert list(C.ground_mask(p, 0.0, 0.12)) == [False, True]
