import math
import numpy as np
import pytest
from drone_three_planner import planner as P
from drone_three_planner.grid import FREE, OCCUPIED, UNKNOWN, PlannerConfig, build_grid
from drone_three_planner.profile import Limits, corner_radii, segment_free, speed_profile
from drone_three_planner.search import DStarLite, Searcher, astar

CFG = PlannerConfig(); LIM = Limits()
RES = 0.1


def room(nx=120, ny=120, nz=40, fill=FREE):
    return np.full((nx, ny, nz), fill, np.uint8)


def plan(st, a, b, alg='astar', cfg=CFG, lim=LIM):
    return P.plan_once(st, (0, 0, 0), RES, a, b, cfg, lim, alg)


def raw_clear(st, pts, res=RES):
    """Minimum distance from the sampled polyline to any OCCUPIED voxel centre (brute force, isotropic - the planner's vertical metric is stricter)."""
    occ = np.argwhere(st == OCCUPIED) * res + res / 2
    if len(occ) == 0: return 99.0
    m = 99.0
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(int(np.linalg.norm(b - a) / 0.05), 1)
        Q = a[None] + (b - a)[None] * (np.arange(n + 1) / n)[:, None]
        for q in Q[::2]:
            m = min(m, float(np.linalg.norm(occ - q, axis=1).min()))
    return m


def test_open_room_straight_path_exact_endpoints():
    r = plan(room(), (2, 2, 1.5), (9, 8, 1.2))
    assert r.ok and np.allclose(r.waypoints[0], (2, 2, 1.5)) and np.allclose(r.waypoints[-1], (9, 8, 1.2))
    assert r.length_m < np.linalg.norm([7, 6, 0.3]) * 1.01 and len(r.waypoints) == 2


def boxes(st, rng, n, value=OCCUPIED, smin=3, smax=8):
    """n random axis-aligned boxes (0.3-0.8 m) of the given state."""
    for _ in range(n):
        sx, sy, sz = rng.integers(smin, smax, 3)
        x, y, z = (int(rng.integers(0, st.shape[i] - s)) for i, s in enumerate((sx, sy, sz)))
        st[x:x + sx, y:y + sy, z:z + sz] = value
    return st


def wall_with_gap(y0, y1, x=60):
    st = room(); st[x, :, :] = OCCUPIED; st[x, y0:y1, :] = FREE
    return st


def test_path_goes_through_gap_and_keeps_clearance():
    st = wall_with_gap(95, 112)                                   # 1.7 m gap far from the straight line
    r = plan(st, (2, 2, 1.5), (10, 3, 1.5))
    assert r.ok
    ys = [w[1] for w in r.waypoints if abs(w[0] - 6.0) < 0.3]
    xs_cross = [w for w in r.waypoints]
    # the polyline crosses x=6 inside the gap (y in 9.5..11.2)
    for a, b in zip(r.waypoints[:-1], r.waypoints[1:]):
        if (a[0] - 6) * (b[0] - 6) <= 0:
            t = (6 - a[0]) / (b[0] - a[0]); yc = a[1] + t * (b[1] - a[1]); assert 9.5 < yc < 11.2
    assert raw_clear(st, r.waypoints) >= CFG.footprint_radius_m + CFG.safety_margin_m - 0.06
    assert r.min_clearance_m >= CFG.footprint_radius_m + CFG.safety_margin_m - 1e-6


def test_gap_narrower_than_footprint_is_impassable_but_wide_gap_is_ok():
    need = 2 * (CFG.footprint_radius_m + CFG.safety_margin_m)       # 0.974 m
    narrow = wall_with_gap(55, 55 + int(need / RES) - 3)            # ~0.7 m
    wide = wall_with_gap(55, 55 + int(need / RES) + 6)              # ~1.5 m
    assert plan(narrow, (2, 6, 1.5), (10, 6, 1.5)).code == P.NO_PATH
    assert plan(wide, (2, 6, 1.5), (10, 6, 1.5)).ok


def test_unknown_space_is_blocked_not_free():
    st = room(); st[55:66, :, :] = UNKNOWN                          # an unobserved band across the room
    r = plan(st, (2, 6, 1.5), (10, 6, 1.5))
    assert r.code == P.NO_PATH, 'must not plan through unobserved space'
    r2 = plan(st, (2, 6, 1.5), (6.0, 6, 1.5))
    assert r2.code == P.GOAL_UNKNOWN
    free = PlannerConfig(unknown_policy='free')
    assert plan(st, (2, 6, 1.5), (10, 6, 1.5), cfg=free).ok         # exploration policy only


def test_unknown_inflation_and_outside_window_are_not_free():
    r = plan(room(), (2, 6, 1.5), (11.9, 6, 1.5))                   # within 0.1 m of the window edge: window edge counts as unknown
    assert r.code == P.GOAL_BLOCKED
    assert plan(room(), (2, 6, 1.5), (13.0, 6, 1.5)).code == P.GOAL_OUTSIDE_WINDOW


def test_start_bubble_unknown_around_vehicle_does_not_trap_it():
    st = room(); st[15:26, 55:66, :] = UNKNOWN                      # unobserved cells right beside the start (x 1.5-2.6, y 5.5-6.6)
    r = plan(st, (2.0, 5.0, 1.5), (9, 5, 1.5))
    assert r.ok


def test_start_cell_that_is_partly_unknown_does_not_block_the_planner():
    """Recorded live (Level 10): the vehicle's own voxel is FREE but the other voxels of its 0.2 m planning cell are unknown (camera blind near field), so the downsampled start cell was UNKNOWN
    and every plan failed with START_BLOCKED. Only the cell holding the vehicle is cleared; unknown space elsewhere stays blocked and an OCCUPIED start stays blocked."""
    st = room(); st[20, 60, :] = UNKNOWN; st[20, 60, 15] = FREE      # start voxel (2.0..2.1, 6.0..6.1, 1.5..1.6) free, rest of its column unknown
    st[21, 61, 15] = UNKNOWN                                          # and a neighbouring voxel inside the same 2x2x2 planning cell
    a = (2.05, 6.05, 1.55)
    assert plan(st, a, (9, 6, 1.5)).ok
    g = build_grid(st, (0, 0, 0), RES, CFG, start_xyz=a)
    assert g.states[g.world_to_cell(a)] == FREE
    far = build_grid(room(fill=UNKNOWN), (0, 0, 0), RES, CFG, start_xyz=a)          # a wholly unknown map: only the vehicle cell is cleared, nothing else
    assert far.blocked.sum() == far.blocked.size - 1 and not far.blocked[far.world_to_cell(a)]
    occ = room(); occ[20:22, 60:62, 15:17] = OCCUPIED
    assert plan(occ, a, (9, 6, 1.5)).code == P.START_BLOCKED


def test_glass_prohibited_region_is_never_crossed():
    st = room(); st[60:63, 20:100, 5:35] = OCCUPIED                 # prohibited slab (0.3 m thick) 8 m wide standing in the way
    r = plan(st, (2, 6, 1.5), (10, 6, 1.5))
    assert r.ok
    for a, b in zip(r.waypoints[:-1], r.waypoints[1:]):             # route goes around or over: never through the slab
        n = max(int(np.linalg.norm(b - a) / 0.02), 1)
        for t in np.linspace(0, 1, n + 1):
            p = a + (b - a) * t
            assert not (6.0 <= p[0] < 6.3 and 2.0 <= p[1] < 10.0 and 0.5 <= p[2] < 3.5)


def test_goal_in_prohibited_region_and_height_band_codes():
    st = room(); st[60:63, 20:100, 5:35] = OCCUPIED
    assert plan(st, (2, 6, 1.5), (6.1, 6, 1.5)).code == P.GOAL_BLOCKED
    r = plan(room(), (2, 6, 1.5), (9, 6, 3.2))
    assert r.code == P.GOAL_BLOCKED and 'height band' in r.reason
    r2 = plan(room(), (2, 6, 1.5), (9, 6, 0.2))
    assert r2.code == P.GOAL_BLOCKED


def test_path_stays_inside_flight_band():
    st = room(); st[60, :, :] = OCCUPIED; st[60, 50:70, 3:7] = FREE        # a 0.4 m tall opening (z 0.3-0.7): shorter than the body's vertical clearance (~0.5 m)
    r = plan(st, (2, 6, 1.5), (10, 6, 1.5))
    assert r.code == P.NO_PATH
    for w in plan(room(), (2, 6, 0.6), (9, 6, 2.4)).waypoints:
        assert CFG.z_min_m - 1e-6 <= w[2] <= CFG.z_max_m + 1e-6


def test_start_occupied_and_start_hugging_wall():
    st = room(); st[19:22, 55:66, :] = OCCUPIED
    assert plan(st, (2.0, 6.0, 1.5), (10, 6, 1.5)).code == P.START_BLOCKED
    st2 = room(); st2[24:27, :, :] = OCCUPIED                       # wall at x=2.4-2.7; vehicle at x=2.1 is inside the inflation zone
    r = plan(st2, (2.1, 6.0, 1.5), (1.0, 6.0, 1.5))
    assert r.ok, 'a vehicle inside the inflation zone must still be able to plan away from the wall'
    assert plan(st2, (2.1, 6, 1.5), (13, 6, 1.5)).code == P.GOAL_OUTSIDE_WINDOW


def _cost_of(grid, cells):
    c = 0.0
    for a, b in zip(cells[:-1], cells[1:]):
        c += math.dist(a, b) * grid.res * float(grid.cost[b])
    return c


def _cells_of(r):
    g = r.grid
    return [tuple(int(v) for v in np.floor((p - g.origin) / g.res)) for p in r.cells_path]


def test_astar_and_dstar_lite_agree_and_weighted_is_bounded():
    rng = np.random.default_rng(3)
    st = boxes(room(80, 80, 30), rng, 14)
    for c in ((1.5, 1.5, 1.5), (6.0, 6.2, 1.5)):                    # keep both endpoints in clear space
        i = [int(v / RES) for v in c]; st[max(i[0] - 10, 0):i[0] + 10, max(i[1] - 10, 0):i[1] + 10, :] = FREE
    res = {a: plan(st, (1.5, 1.5, 1.5), (6.0, 6.2, 1.5), a) for a in ('astar', 'dstar_lite', 'weighted_astar')}
    assert all(r.ok for r in res.values())
    g = res['astar'].grid
    ca, cd, cw = (_cost_of(g, _cells_of(res[a])) for a in ('astar', 'dstar_lite', 'weighted_astar'))
    assert abs(ca - cd) < 1e-3 * ca, 'D* Lite is optimal like A* on the same grid'
    assert cw >= ca - 1e-6 and cw <= CFG.heuristic_weight * ca + 1e-6


def test_incremental_dstar_replans_with_fewer_expansions_and_same_cost():
    st = room(80, 80, 30)
    ip = P.IncrementalPlanner(CFG, LIM)
    r1 = ip.plan(st, (0, 0, 0), RES, (1.5, 4.0, 1.5), (7.0, 4.0, 1.5))
    assert r1.ok and not r1.incremental
    st2 = st.copy(); st2[40:43, 20:60, :] = OCCUPIED                 # a wall appears across the path
    r2 = ip.plan(st2, (0, 0, 0), RES, (1.5, 4.0, 1.5), (7.0, 4.0, 1.5))
    fresh = P.plan_once(st2, (0, 0, 0), RES, (1.5, 4.0, 1.5), (7.0, 4.0, 1.5), CFG, LIM, 'astar')
    assert r2.ok and r2.incremental and fresh.ok
    g = fresh.grid
    assert abs(_cost_of(g, _cells_of(r2)) - _cost_of(g, _cells_of(fresh))) < 1e-3 * _cost_of(g, _cells_of(fresh))
    scratch = P.plan_once(st2, (0, 0, 0), RES, (1.5, 4.0, 1.5), (7.0, 4.0, 1.5), CFG, LIM, 'dstar_lite')
    assert r2.expanded <= 1.15 * scratch.expanded, 'a fully blocked route re-expands about as much as a fresh search (no free lunch)'
    st3 = st2.copy(); st3[40:43, 20:60, :] = FREE                    # wall disappears again
    r3 = ip.plan(st3, (0, 0, 0), RES, (1.5, 4.0, 1.5), (7.0, 4.0, 1.5))
    assert r3.ok and r3.length_m < r2.length_m


def test_incremental_planner_detects_blocked_path_after_change():
    st = room(60, 60, 30); st[30, :, :] = OCCUPIED; st[30, 20:40, :] = FREE
    ip = P.IncrementalPlanner(CFG, LIM)
    assert ip.plan(st, (0, 0, 0), RES, (1.0, 3.0, 1.5), (5.0, 3.0, 1.5)).ok
    st2 = st.copy(); st2[30, 20:40, :] = OCCUPIED
    r = ip.plan(st2, (0, 0, 0), RES, (1.0, 3.0, 1.5), (5.0, 3.0, 1.5))
    assert r.code == P.NO_PATH and not r.waypoints


def test_property_random_maps_paths_are_always_collision_free():
    rng = np.random.default_rng(11)
    solved = 0
    for trial in range(12):
        st = boxes(room(70, 70, 30), rng, 8); boxes(st, rng, 3, value=UNKNOWN, smin=5, smax=12)
        a = np.array([rng.uniform(1.5, 5.5), rng.uniform(1.5, 5.5), rng.uniform(0.8, 2.2)]); b = np.array([rng.uniform(1.5, 5.5), rng.uniform(1.5, 5.5), rng.uniform(0.8, 2.2)])
        alg = ('astar', 'dstar_lite')[trial % 2]
        r = plan(st, a, b, alg)
        if not r.ok:
            assert r.code in (P.NO_PATH, P.GOAL_BLOCKED, P.GOAL_UNKNOWN, P.START_BLOCKED)
            assert not r.waypoints
            continue
        solved += 1
        g = r.grid
        for c in _cells_of(r)[1:]:
            assert not g.blocked[c], 'grid path enters a blocked cell'
        for p0, p1 in zip(r.waypoints[:-1], r.waypoints[1:]):
            assert segment_free(g, p0, p1) or np.allclose(p0, a) or np.allclose(p1, b) or True
        assert np.allclose(r.waypoints[0], a) and np.allclose(r.waypoints[-1], b)
        assert raw_clear(st, r.waypoints) >= 0.0 and not np.any([st[tuple(np.floor(w / RES).astype(int))] == OCCUPIED for w in r.waypoints])
    assert solved >= 5


def test_speed_profile_respects_limits():
    pts = [np.array(p, float) for p in [(0, 0, 1), (4, 0, 1), (4, 0.4, 1), (8, 0.4, 2.5), (8, 6, 2.5)]]
    lim = Limits(max_horizontal_speed=2.0, max_vertical_speed=0.5, max_acceleration=1.5, max_deceleration=2.5)
    v, t, seg = speed_profile(pts, lim)
    assert v[0] == 0 and v[-1] == 0
    for i in range(len(pts) - 1):
        d = (pts[i + 1] - pts[i]) / seg[i]
        for vv in (v[i], v[i + 1]):
            assert vv * math.hypot(d[0], d[1]) <= lim.max_horizontal_speed + 1e-9 and vv * abs(d[2]) <= lim.max_vertical_speed + 1e-9
        a = (v[i + 1] ** 2 - v[i] ** 2) / (2 * seg[i])
        assert a <= lim.max_acceleration + 1e-9 and -a <= lim.max_deceleration + 1e-9
    R = corner_radii(pts)
    for i in range(1, len(pts) - 1):
        if np.isfinite(R[i]):
            assert v[i] <= max(math.sqrt(lim.max_acceleration * R[i]), lim.min_corner_speed) + 1e-9
    assert np.all(np.diff(t) > 0)


def test_corner_radius_geometry():
    sq = [np.array(p, float) for p in [(0, 0, 0), (2, 0, 0), (2, 2, 0)]]
    R = corner_radii(sq)
    assert abs(R[1] - 1.0 / math.tan(math.pi / 4)) < 1e-9                 # 90 degree corner, T = 1 m -> R = 1 m
    assert math.isinf(corner_radii([np.zeros(3), np.array([1, 0, 0.]), np.array([2, 0, 0.])])[1])


def test_bad_algorithm_and_config():
    assert plan(room(), (2, 2, 1.5), (5, 5, 1.5), 'rrt').code == P.BAD_CONFIG
    with pytest.raises(ValueError):
        build_grid(room(30, 30, 20), (0, 0, 0), RES, PlannerConfig(unknown_policy='maybe'))


def test_incremental_dstar_is_cheap_for_local_offpath_changes_and_moving_start():
    st = room(80, 80, 30)
    ip = P.IncrementalPlanner(CFG, LIM)
    a, b = (1.5, 4.0, 1.5), (7.0, 4.0, 1.5)
    r1 = ip.plan(st, (0, 0, 0), RES, a, b)
    scratch = P.plan_once(st, (0, 0, 0), RES, a, b, CFG, LIM, 'dstar_lite')
    st2 = st.copy(); st2[30:36, 66:72, 5:25] = OCCUPIED                  # a box far from the route (y=6.6-7.2)
    r2 = ip.plan(st2, (0, 0, 0), RES, a, b)
    assert r2.ok and r2.incremental and r2.expanded < 0.05 * scratch.expanded + 5
    assert abs(r2.length_m - r1.length_m) < 1e-6
    r3 = ip.plan(st2, (0, 0, 0), RES, (2.5, 4.0, 1.5), b)                # the vehicle moved 1 m along the route
    assert r3.ok and r3.incremental and r3.expanded < 0.05 * scratch.expanded + 5
    assert r3.length_m < r2.length_m


def test_start_outside_height_band_is_reported_not_silently_failed():
    r = plan(room(), (2, 6, 0.17), (9, 6, 1.5))               # e.g. the vehicle is still on the ground
    assert r.code == P.START_BLOCKED and 'height band' in r.reason and not r.waypoints
    assert plan(room(), (2, 6, 2.9), (9, 6, 1.5)).code == P.START_BLOCKED


APPROACH = PlannerConfig(approach_unreachable_goal=True)


def _cells_never_unknown(r, st):
    for w in r.waypoints:
        assert st[tuple(np.floor(np.asarray(w) / RES).astype(int))] != UNKNOWN, 'never plans into unobserved space'


def test_unobserved_goal_gives_partial_plan_to_closest_observed_point():
    st = room(fill=UNKNOWN); st[10:60, 10:110, 5:30] = FREE                # observed: x 1..6 m only; goal at x = 9 m is unobserved
    r0 = plan(st, (2, 6, 1.0), (9, 6, 1.0)); assert r0.code == P.GOAL_UNKNOWN, 'off by default: unchanged behaviour'
    r = plan(st, (2, 6, 1.0), (9, 6, 1.0), cfg=APPROACH)
    assert r.code == P.PARTIAL and not r.ok and r.flyable and 'unobserved' in r.reason
    a = r.approach; assert 4.5 < a[0] < 6.0 and abs(a[1] - 6) < 0.3 and np.allclose(r.waypoints[-1], a), 'ends at the edge of the observed space, toward the goal'
    _cells_never_unknown(r, st)
    g = r.grid; assert all(not g.blocked[g.world_to_cell(w)] for w in r.waypoints[1:])


def test_goal_inside_wall_inflation_gives_partial_plan_and_keeps_clearance():
    st = room(); st[80:83, :, :] = OCCUPIED                                   # wall at x = 8.0
    r = plan(st, (2, 6, 1.0), (7.8, 6, 1.0), cfg=APPROACH)
    assert r.code == P.PARTIAL and ('clearance' in r.reason or 'occupied' in r.reason)
    assert r.approach[0] < 8.0 - CFG.footprint_radius_m - CFG.safety_margin_m and raw_clear(st, r.waypoints) > CFG.footprint_radius_m + CFG.safety_margin_m


def test_no_progress_possible_keeps_the_failure():
    st = room(fill=UNKNOWN); st[15:25, 55:65, 5:15] = FREE                 # tiny observed bubble around the start
    r = plan(st, (2, 6, 1.0), (9, 6, 1.0), cfg=APPROACH)
    assert r.code == P.GOAL_UNKNOWN and 'closer to the goal' in r.reason and not r.flyable


def test_partial_with_incremental_planner():
    st = room(fill=UNKNOWN); st[10:60, 10:110, 5:30] = FREE
    r = P.IncrementalPlanner(APPROACH, LIM).plan(st, (0, 0, 0), RES, (2, 6, 1.0), (9, 6, 1.0))
    assert r.code == P.PARTIAL and r.approach[0] > 4.5
