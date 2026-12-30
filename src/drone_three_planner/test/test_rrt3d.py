"""RRT-Connect 3D global planner core on a synthetic copy of the two_rooms world (walls, one passage, a barrier across it at flight height)."""
import numpy as np

from drone_three_planner.rrt3d import OccupancyWorld, Rrt3DConfig, RrtConnect3D, project_on_path


def _box(x0, x1, y0, y1, z0, z1, r=0.1):
    g = [np.arange(a + r / 2, b, r) for a, b in ((x0, x1), (y0, y1), (z0, z1))]
    return np.stack(np.meshgrid(*g, indexing='ij'), -1).reshape(-1, 3)


def two_rooms(barrier=True):
    P = [_box(-10, 12, -4.1, -4, 0.2, 3), _box(-10, 12, 4, 4.1, 0.2, 3), _box(-10.1, -10, -4, 4, 0.2, 3), _box(12, 12.1, -4, 4, 0.2, 3)]
    for x in (-1.0, 3.0):                                                   # the two room walls with the passage mouth |y| < 0.8
        P += [_box(x - 0.1, x + 0.1, -4, -0.8, 0.2, 3), _box(x - 0.1, x + 0.1, 0.8, 4, 0.2, 3)]
    P += [_box(-1, 3, -0.95, -0.8, 0.2, 3), _box(-1, 3, 0.8, 0.95, 0.2, 3)]  # passage side walls
    if barrier:
        P.append(_box(0.9, 1.1, -0.8, 0.8, 0.7, 1.4))                           # as the 0.1 m voxel map sees the 0.75 .. 1.35 m barrier
    return np.vstack(P)


def _world(pts):
    w = OccupancyWorld(Rrt3DConfig(footprint_radius_m=0.36)); w.set_occupied(pts); return w


def test_straight_line_when_nothing_is_in_the_way():
    w = _world(two_rooms()); r = RrtConnect3D(w.cfg).plan(w, (-8.5, 0, 1.0), (-3.0, 2.0, 1.0))
    assert r.ok and r.straight and len(r.waypoints) == 2 and r.nodes == 0


def test_route_through_the_passage_goes_over_the_barrier_and_never_touches_anything():
    w = _world(two_rooms())
    for seed in range(5):
        cfg = Rrt3DConfig(footprint_radius_m=0.36, seed=seed); r = RrtConnect3D(cfg).plan(w, (-8.5, 0, 1.0), (7.0, 0.0, 1.0))
        assert r.ok, (seed, r.reason)
        W = np.array(r.waypoints); assert np.allclose(W[0], (-8.5, 0, 1.0)) and np.allclose(W[-1], (7.0, 0.0, 1.0))
        assert w.path_free(W), 'every edge is collision free'
        S = np.vstack([a + (b - a) * t for a, b in zip(W[:-1], W[1:]) for t in np.linspace(0, 1, 200)[:, None]])
        over = S[np.abs(S[:, 0] - 1.0) < 0.1]
        assert len(over) and (np.abs(over[:, 1]) < 0.8).all() and over[:, 2].min() > 1.4 + 0.2, 'crosses the barrier inside the passage, above it (z %.2f)' % over[:, 2].min()
        assert r.length_m < 1.35 * 15.5, 'pruned: not much longer than the straight distance (%.1f m)' % r.length_m
        assert len(W) <= 8, 'pruned to a few waypoints (%d)' % len(W)


def test_without_the_barrier_the_route_stays_level():
    w = _world(two_rooms(barrier=False)); r = RrtConnect3D(w.cfg).plan(w, (-8.5, 0, 1.0), (7.0, 0.0, 1.0))
    assert r.ok and r.straight


def test_failures_are_reported_never_a_path_through_an_obstacle():
    pts = np.vstack([two_rooms(), _box(-1, 3, -0.8, 0.8, 0.2, 3)])           # passage completely filled
    w = _world(pts); cfg = Rrt3DConfig(footprint_radius_m=0.36, rrt_max_runtime_s=0.4)
    r = RrtConnect3D(cfg).plan(w, (-8.5, 0, 1.0), (7.0, 0.0, 1.0)); assert not r.ok and r.code == 'NO_PATH' and r.waypoints == []
    r = RrtConnect3D(cfg).plan(w, (-8.5, 0, 1.0), (1.0, 0.0, 1.0)); assert not r.ok and r.code == 'GOAL_BLOCKED'
    r = RrtConnect3D(cfg).plan(w, (-8.5, 0, 1.0), (30.0, 0.0, 1.0)); assert not r.ok and r.code == 'GOAL_OUTSIDE'
    r = RrtConnect3D(cfg).plan(w, (-1.0, 2.0, 1.0), (-5.0, 0.0, 1.0)); assert not r.ok and r.code == 'START_BLOCKED'


def test_goal_next_to_a_wall_is_snapped_and_start_inside_the_inflation_can_leave():
    w = _world(two_rooms()); p = RrtConnect3D(w.cfg)
    r = p.plan(w, (-8.5, 0, 1.0), (-1.35, 2.0, 1.0)); assert r.ok and 0.0 < np.linalg.norm(np.array(r.goal_used) - (-1.35, 2.0, 1.0)) <= 0.8
    r = p.plan(w, (-1.4, 2.0, 1.0), (-5.0, 0.0, 1.0)); assert r.ok, 'hovering 0.3 m from a wall: the plan leads away from it'


def test_project_on_path():
    d, j, c = project_on_path([(0, 0, 1), (4, 0, 1), (4, 4, 1)], (4.5, 1.0, 1.0)); assert abs(d - 0.5) < 1e-9 and j == 1 and np.allclose(c, (4, 1, 1))
