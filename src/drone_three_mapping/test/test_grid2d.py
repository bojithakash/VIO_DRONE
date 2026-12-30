import numpy as np
from drone_three_mapping import grid2d
from drone_three_mapping.voxel_map import LocalVoxelMap, VoxelMapConfig


def mk():
    return LocalVoxelMap(VoxelMapConfig(resolution=0.1, size_m=(6, 4, 3), decay_time_constant_s=0), center=(0, 0, 1))


def block(x, y, z0, z1, n=15):
    zz = np.linspace(z0, z1, n)
    return np.array([[x, y, z] for z in zz])


def see(m, pts, times=3, o=(0, 0, 1.0)):
    for _ in range(times):
        m.integrate(np.array(o), pts)


def cell(grid, org, res, x, y):
    return grid[int((y - org[1]) / res), int((x - org[0]) / res)]


def test_orientation_and_values():
    m = mk(); see(m, block(2.0, 1.0, 0.9, 1.1))
    g, org, res = grid2d.project(m, 0.7, 1.3)
    assert g.shape == (m.shape[1], m.shape[0]) and abs(res - 0.1) < 1e-9
    assert cell(g, org, res, 2.0, 1.0) == 100, 'obstacle at x=2,y=1 (x is the column axis, y the row)'
    assert cell(g, org, res, 1.0, 0.5) == 0, 'ray-cleared air is free'
    assert cell(g, org, res, 2.0, -1.5) == -1, 'unobserved is unknown'
    assert cell(g, org, res, 2.5, 1.25) == -1, 'behind the obstacle is unknown, never free'


def test_height_band_selects_obstacles():
    m = mk()
    see(m, block(2.0, 0.0, 1.9, 2.1))                 # ceiling-height obstacle (above band)
    see(m, block(2.0, 1.0, 0.0, 0.2))                 # low obstacle (below band)
    see(m, block(2.0, -1.0, 0.9, 1.1))                # at flight height
    g, org, res = grid2d.project(m, 0.7, 1.3)
    assert cell(g, org, res, 2.0, -1.0) == 100
    assert cell(g, org, res, 2.0, 0.0) != 100 and cell(g, org, res, 2.0, 1.0) != 100
    g2, o2, r2 = grid2d.project(m, 1.7, 2.3)           # same map, other band: now the high one shows
    assert cell(g2, o2, r2, 2.0, 0.0) == 100 and cell(g2, o2, r2, 2.0, -1.0) != 100


def test_obstacle_wins_over_free_in_column():
    m = mk(); see(m, block(2.0, 0.0, 0.9, 1.1))
    g, org, res = grid2d.project(m, 0.0, 2.0)          # wide band includes free air above/below the obstacle
    assert cell(g, org, res, 2.0, 0.0) == 100


def test_band_outside_window_is_all_unknown_not_free():
    m = mk(); see(m, block(2.0, 0.0, 0.9, 1.1))
    g, _, _ = grid2d.project(m, 50.0, 51.0)
    assert (g == -1).all()


def test_factor_merge_and_metadata():
    m = mk(); see(m, block(2.0, 0.0, 0.9, 1.1))
    g, org, res = grid2d.project(m, 0.7, 1.3, factor=2)
    assert abs(res - 0.2) < 1e-9 and g.shape == (m.shape[1] // 2, m.shape[0] // 2)
    assert cell(g, org, res, 2.0, 0.0) == 100


def test_origin_follows_scrolling():
    m = mk(); m.recenter(np.array([30.0, 0, 1.0]))
    g, org, res = grid2d.project(m, 0.7, 1.3)
    assert abs(org[0] - m.bounds_min()[0]) < 1e-9 and org[0] > 25
    assert (g == -1).all()


def test_bad_band():
    import pytest
    with pytest.raises(ValueError):
        grid2d.project(mk(), 1.0, 1.0)
