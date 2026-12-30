"""2D navigation core (fixed flight height) + fixed-altitude MPPI rollouts (2026-11-10 user change)."""
import numpy as np
import pytest
from drone_three_planner import planner2d as P2
from drone_three_planner.local_mppi import LocalConfig, LocalPlanner
from drone_three_planner.profile import Limits

CFG = P2.Nav2DConfig(bounds_m=(-5.0, 5.0, -5.0, 5.0))


def local_grid(fill, n=100, origin=(-5.0, -5.0)):
    g = np.full((n, n), fill, np.int8)            # rows = y, cols = x (OccupancyGrid layout)
    return g, origin


def gm_with(free_all=True, wall_x=None, gap=None):
    gm = P2.GlobalMap2D(CFG)
    g, o = local_grid(0 if free_all else -1)
    if wall_x is not None:
        ix = int((wall_x + 5.0) / 0.1)
        g[:, ix:ix + 2] = 100
        if gap is not None:
            y0, y1 = (int((v + 5.0) / 0.1) for v in gap); g[y0:y1, ix:ix + 2] = 0
    gm.update(g, o, 0.1)
    return gm


def test_update_latest_wins_unknown_never_overwrites_and_moving_tracks_are_not_burnt_in():
    gm = P2.GlobalMap2D(CFG)
    g, o = local_grid(100); gm.update(g, o, 0.1)
    assert (gm.s == P2.OCC).all()
    g2, _ = local_grid(-1); gm.update(g2, o, 0.1)
    assert (gm.s == P2.OCC).all(), 'unknown must not erase'
    g3, _ = local_grid(0); gm.update(g3, o, 0.1)
    assert (gm.s == P2.FREE).all(), 'a newer free observation wins'
    gm.update(np.full((100, 100), 100, np.int8), o, 0.1, dynamic=[(0.0, 0.0, 0.3)])
    c = gm.world_to_cell((0.0, 0.0)); far = gm.world_to_cell((3.0, 3.0))
    assert gm.s[c] == P2.FREE and gm.s[far] == P2.OCC, 'occupied returns at a moving track are not stored'
    with pytest.raises(ValueError):
        gm.update(g, o, 0.2)


def test_plan_goes_through_the_gap_keeps_clearance_and_flies_at_the_fixed_altitude():
    gm = gm_with(wall_x=0.0, gap=(1.0, 2.6))
    r = P2.plan(gm, CFG, (-3.0, -3.0), (3.0, -3.0))
    assert r.ok, r.reason
    W = np.array(r.waypoints)
    assert np.allclose(W[:, 2], CFG.flight_altitude_m)
    S = np.concatenate([a + (b - a) * t[:, None] for a, b in zip(W[:-1], W[1:]) for t in [np.linspace(0, 1, 50)]])   # densified path
    near = S[np.abs(S[:, 0]) < 0.25]
    assert len(near) and (near[:, 1] > 1.0).all() and (near[:, 1] < 2.6).all(), 'crosses the wall only inside the gap'
    occ = np.argwhere(gm.s == P2.OCC) * 0.1 + gm.origin + 0.05
    assert min(np.min(np.hypot(occ[:, 0] - q[0], occ[:, 1] - q[1])) for q in S[::5]) > 0.25, 'keeps clearance (gap 1.6 m, body 0.77 m)'
    assert r.length_m > 6.0


def test_unknown_space_is_traversable_but_costlier_and_enclosed_goal_fails():
    gm = gm_with(free_all=False)
    r = P2.plan(gm, CFG, (-3.0, 0.0), (3.0, 0.0))
    assert r.ok and r.unknown_fraction > 0.9, 'goal in unexplored space is plannable'
    gm2 = gm_with(wall_x=0.0)                                  # full wall, no gap
    assert P2.plan(gm2, CFG, (-3.0, 0.0), (3.0, 0.0)).code == 'NO_PATH'


def test_goal_inside_inflation_snaps_occupied_start_refused_outside_bounds_refused():
    gm = gm_with(wall_x=0.0, gap=(1.0, 2.6))
    r = P2.plan(gm, CFG, (-3.0, -3.0), (-0.2, -3.0))           # 0.2 m from the wall face: inside the inflation radius
    assert r.ok and abs(r.waypoints[-1][0] - (-0.2)) > 0.2
    assert P2.plan(gm, CFG, (0.05, -3.0), (3.0, -3.0)).code == 'START_BLOCKED'
    assert P2.plan(gm, CFG, (-3.0, -3.0), (9.0, 0.0)).code == 'GOAL_OUTSIDE'
    assert P2.plan(P2.GlobalMap2D(CFG), CFG, (0, 0), (1, 1)).code == 'NO_MAP'


def test_start_bubble_lets_a_drone_hovering_near_a_wall_escape():
    gm = gm_with(wall_x=0.0)
    r = P2.plan(gm, CFG, (-0.35, 0.0), (-3.0, 0.0))            # inside inflation (0.59 m) but not in the wall
    assert r.ok, r.reason


def test_frontiers_are_free_cells_next_to_unknown_with_clearance():
    gm = P2.GlobalMap2D(CFG)
    g, o = local_grid(-1); g[:, :50] = 0                         # left half explored (x < 0), right half unknown
    gm.update(g, o, 0.1)
    fr = P2.frontiers(gm, CFG)
    assert len(fr) == 1 and abs(fr[0]['goal'][0] - (-0.05)) < 0.15
    g[:, :] = 0; gm.update(g, o, 0.1)
    assert P2.frontiers(gm, CFG) == [], 'fully explored => no frontier'


def test_fixed_altitude_rollouts_hold_the_height_whatever_the_sampled_vertical_command():
    lim = Limits(max_horizontal_speed=1.0, max_vertical_speed=1.0, max_acceleration=2.0, max_deceleration=2.0, min_corner_speed=0.3)
    lp = LocalPlanner(LocalConfig(fixed_altitude_m=1.0, horizon_steps=60), lim)
    U = np.random.default_rng(0).normal(0, 3.0, (64, 60, 3))
    P, V, A = lp.rollout(np.array([0.0, 0.0, 0.8]), np.zeros(3), U, 1.0)
    assert np.all(np.abs(P[:, -1, 2] - 1.0) < 0.05), 'all samples converge to 1.0 m'
    assert np.all(np.abs(P[:, :, 2] - 1.0) <= 0.2 + 1e-6), 'never leaves the band it started in'
    P0, _, _ = LocalPlanner(LocalConfig(horizon_steps=60), lim).rollout(np.array([0.0, 0.0, 0.8]), np.zeros(3), U, 1.0)
    assert np.ptp(P0[:, -1, 2]) > 0.3, 'without the setting vertical motion is free (unchanged behaviour)'


def test_glass_overlay_blocks_now_but_is_not_stored_in_the_map():
    gm = gm_with()
    glass = np.array([[0.0, y, 1.0] for y in np.arange(-5.0, 5.0, 0.05)])          # a full-height glass line across the room at x=0
    assert P2.plan(gm, CFG, (-3.0, 0.0), (3.0, 0.0), extra_occ_xy=glass).code == 'NO_PATH'
    assert (gm.s == P2.OCC).sum() == 0, 'the overlay never enters the persistent map'
    assert P2.plan(gm, CFG, (-3.0, 0.0), (3.0, 0.0)).ok, 'once the detection is gone the way is open again'


def _lp_path():
    from drone_three_planner.local_mppi import PathRef
    lim = Limits(max_horizontal_speed=1.0, max_vertical_speed=1.0, max_acceleration=2.0, max_deceleration=2.0, min_corner_speed=0.3)
    return LocalPlanner(LocalConfig(fixed_altitude_m=1.0, yaw_policy='path', yaw_min_speed=0.5), lim), PathRef, lim


def test_path_yaw_faces_the_route_even_when_slow_and_turns_in_place_first():
    """2026-11-10 'drone should go front facing': at a 0.35 m/s planned speed the velocity policy never turned the nose."""
    from drone_three_planner.field import DistanceField
    from drone_three_planner.grid import PlannerConfig, build_grid
    lp, PathRef, lim = _lp_path()
    st = np.ones((120, 120, 40), np.uint8)
    f = DistanceField(build_grid(st, (0, 0, 0), 0.1, PlannerConfig(), start_xyz=(2, 6, 1.0)))
    ref = PathRef([(2, 6, 1.0), (2, 10, 1.0)], lim)                                 # route goes +y (ENU yaw +90 deg)
    r = lp.plan(f, ref, np.array([2.0, 6.0, 1.0]), np.zeros(3), 0.0, 0.5)           # nose points +x: 90 deg off
    assert 'turning' in r.reason and np.linalg.norm(r.positions[-1, :2] - [2, 6]) < 0.05, 'turns in place, no translation'
    assert r.yaws[-1] > r.yaws[0] + 0.5, 'yaw turns toward +90 deg'
    r2 = lp.plan(f, ref, np.array([2.0, 6.0, 1.0]), np.zeros(3), np.pi / 2, 0.5)    # already facing the route
    assert 'turning' not in r2.reason and r2.positions[-1, 1] > 6.2, 'then flies forward'
    assert np.all(np.abs(((r2.yaws - np.pi / 2) + np.pi) % (2 * np.pi) - np.pi) < 0.2), 'keeps the nose on the route while slow'
    lpv = LocalPlanner(LocalConfig(fixed_altitude_m=1.0, yaw_policy='velocity', yaw_min_speed=0.5), lim)
    r3 = lpv.plan(f, ref, np.array([2.0, 6.0, 1.0]), np.zeros(3), 0.0, 0.5)
    assert abs(r3.yaws[-1]) < 0.05, 'old velocity policy below yaw_min_speed holds the wrong heading (the bug)'


def test_turn_in_place_has_hysteresis_no_stop_go_at_the_threshold():
    from drone_three_planner.field import DistanceField
    from drone_three_planner.grid import PlannerConfig, build_grid
    from drone_three_planner.local_mppi import PathRef
    lim = Limits(max_horizontal_speed=1.0, max_vertical_speed=1.0, max_acceleration=2.0, max_deceleration=2.0, min_corner_speed=0.3)
    lp = LocalPlanner(LocalConfig(fixed_altitude_m=1.0, yaw_policy='path', yaw_align_deg=45.0, yaw_resume_deg=15.0), lim)
    f = DistanceField(build_grid(np.ones((120, 120, 40), np.uint8), (0, 0, 0), 0.1, PlannerConfig(), start_xyz=(2, 6, 1.0)))
    ref = PathRef([(2, 6, 1.0), (2, 10, 1.0)], lim); p = np.array([2.0, 6.0, 1.0]); r = lambda deg: lp.plan(f, ref, p, np.zeros(3), np.radians(90 - deg), 0.5).reason
    assert 'turning' not in r(30), 'below 45 deg: flies on'
    assert 'turning' in r(60), 'above 45 deg: turns in place'
    assert 'turning' in r(30), 'once turning, keeps turning until within 15 deg'
    assert 'turning' not in r(10), 'resumes flight'


def test_overlay_covering_the_start_does_not_trap_the_drone_and_fine_cells_give_the_shorter_route():
    import time
    gm = gm_with()
    near = np.array([[x, y, 1.0] for x in np.arange(-3.4, -2.6, 0.05) for y in np.arange(-0.4, 0.4, 0.05)])    # a glass slab around the start (-3, 0)
    wall = np.array([[0.0, y, 1.0] for y in np.arange(-5.0, 5.0, 0.05)])
    r = P2.plan(gm, CFG, (-3.0, 0.0), (-3.0, 3.0), extra_occ_xy=near)
    assert r.ok, 'start inside an overlay slab can still plan out: %s' % r.reason
    assert P2.plan(gm, CFG, (-3.0, 0.0), (3.0, 0.0), extra_occ_xy=np.vstack([near, wall])).code == 'NO_PATH', 'overlay beyond the start bubble still blocks'
    # thin 1.2 m doorway: 0.1 m planning cells must not be longer than 0.2 m cells
    g = P2.GlobalMap2D(CFG); a, o = local_grid(0); a[:, 50:52] = 100; a[44:56, 50:52] = 0; g.update(a, o, 0.1)
    fine = P2.plan(g, P2.Nav2DConfig(bounds_m=CFG.bounds_m, planning_resolution_m=0.10), (-3.0, -1.0), (3.0, 1.0))
    coarse = P2.plan(g, P2.Nav2DConfig(bounds_m=CFG.bounds_m, planning_resolution_m=0.20), (-3.0, -1.0), (3.0, 1.0))
    assert fine.ok and (not coarse.ok or fine.length_m <= coarse.length_m + 0.1), 'fine cells never give a longer route (1 cm differences are rounding); on the live map 0.2 m cells made it 1.9x longer'
    t = time.time(); big = P2.GlobalMap2D(P2.Nav2DConfig()); big.update(np.zeros((400, 400), np.int8), (-20.0, -20.0), 0.1); P2.plan(big, P2.Nav2DConfig(planning_resolution_m=0.10), (-15, -15), (15, 15)); dt = time.time() - t
    assert dt < 8.0, 'one plan across the whole 40 x 40 m map at 0.1 m cells took %.1f s (runs in a background thread)' % dt
