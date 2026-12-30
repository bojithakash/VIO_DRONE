import math
import numpy as np
import pytest
from drone_three_planner.field import DistanceField
from drone_three_planner.governor import GovernorConfig, GovernorInputs, SpeedGovernor
from drone_three_planner.grid import PlannerConfig, build_grid
from drone_three_planner.local_mppi import LocalConfig, LocalPlanner, PathRef
from drone_three_planner.profile import Limits
from drone_three_planner.sim import simulate

LIM = Limits(max_horizontal_speed=3.0, max_vertical_speed=1.5, max_acceleration=4.0, max_deceleration=4.0, min_corner_speed=0.3)
LC = LocalConfig()
FOOT = LC.footprint_radius_m


def world(fill=1):
    return np.full((120, 120, 40), fill, np.uint8)


def mk(st, start=(2, 6, 1.5), lim=LIM, cfg=None, wps=None):
    g = build_grid(st, (0, 0, 0), 0.1, PlannerConfig(), start_xyz=start)
    f = DistanceField(g)
    lp = LocalPlanner(cfg or LC, lim)
    ref = PathRef(wps, lim) if wps is not None else None
    return g, f, lp, ref


def true_clear(st):
    occ = np.argwhere(st == 2) * 0.1 + 0.05
    def d(P):
        if len(occ) == 0: return np.full(len(P), 99.0)
        return np.array([np.linalg.norm(occ - q, axis=1).min() - 0.05 for q in P])
    return d


def test_free_flight_reaches_cap_and_stops_within_limits():
    st = world(); g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (10, 6, 1.5)])
    log = simulate(lp, f, ref, (2, 6, 1.5), (0, 0, 0), T=12.0, v_cap=3.0)
    sp = np.linalg.norm(log['v'], axis=1)
    assert sp.max() > 2.6 and sp.max() <= 3.0 + 0.1
    assert log['status'][-1] == 'GOAL_REACHED' and np.linalg.norm(log['p'][-1] - np.array([10, 6, 1.5])) < 0.5
    assert np.linalg.norm(log['a'], axis=1).max() <= LIM.max_acceleration * 1.05


def test_never_enters_wall_when_reference_goes_through_it_and_stops_with_margin():
    st = world(); st[80:83, :, :] = 2                                 # wall at x = 8.0-8.3; the (wrong) reference runs straight through it
    g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (12, 6, 1.5)])
    log = simulate(lp, f, ref, (2, 6, 1.5), (0, 0, 0), T=14.0, v_cap=3.0, true_dist=true_clear(st), stop_on_goal=False)
    assert log['dist'].min() >= FOOT, 'body never touches the wall (true geometry)'
    assert log['p'][:, 0].max() < 8.0 - FOOT
    assert np.linalg.norm(log['v'][-1]) < 0.3, 'comes to rest in front of the wall'
    assert set(log['status']) <= {'OK', 'BRAKING', 'GOAL_REACHED', 'STATE_UNSAFE'}


def test_does_not_fly_blind_into_unknown_space():
    st = world(); st[70:, :, :] = 0                                    # everything beyond x = 7.0 is unobserved
    g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (11, 6, 1.5)])
    log = simulate(lp, f, ref, (2, 6, 1.5), (0, 0, 0), T=14.0, v_cap=3.0, stop_on_goal=False)
    assert log['p'][:, 0].max() < 7.0 + 1e-6, 'must not enter unknown space'
    assert np.linalg.norm(log['v'][-1]) < 0.3


def test_braking_distance_invariant_property():
    """Random obstacle maps, positions and speeds: whenever the planner returns an OK trajectory, a full brake from EVERY step of it (with the reaction time) ends
    clear of the true obstacles. Independent brute-force geometry."""
    rng = np.random.default_rng(4)
    checked = 0
    for trial in range(14):
        st = world()
        for _ in range(6):
            s = rng.integers(4, 12, 3); p = [int(rng.integers(30, 120 - v)) for v in s]
            st[p[0]:p[0] + s[0], p[1]:p[1] + s[1], p[2]:p[2] + s[2]] = 2
        p0 = np.array([rng.uniform(1.5, 3.0), rng.uniform(4, 8), 1.5]); st[:25, :, :] = np.where(st[:25] == 2, 1, st[:25])
        g, f, lp, ref = mk(st, start=p0, wps=[tuple(p0), (11, float(rng.uniform(3, 9)), 1.5)], cfg=LocalConfig(seed=trial))
        v0 = np.array([rng.uniform(0, 3.0), rng.uniform(-0.5, 0.5), 0.0])
        r = lp.plan(f, ref, p0, v0, 0.0, 3.0)
        if r.status != 'OK':
            continue
        td = true_clear(st)
        for k in range(len(r.positions)):
            pk, vk = r.positions[k], r.velocities[k]; sp = np.linalg.norm(vk)
            if sp < 0.05: continue
            u = vk / sp; ds = sp * sp / (2 * LIM.max_deceleration) + sp * LC.reaction_time_s
            for fr in (0.5, 1.0):
                q = pk + u * ds * fr
                assert td(q[None])[0] >= FOOT - 0.02, 'a full brake from step %d would hit an obstacle (trial %d)' % (k, trial)
            checked += 1
    assert checked > 100


def test_trajectory_is_dynamically_feasible_and_smooth():
    st = world(); g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (9, 6, 1.5), (9, 10, 1.5)])
    r = lp.plan(f, ref, (2, 6, 1.5), (1.0, 0, 0), 0.0, 3.0)
    assert r.status == 'OK'
    assert np.linalg.norm(r.accelerations, axis=1).max() <= LIM.max_acceleration + 1e-6
    sp = np.hypot(r.velocities[:, 0], r.velocities[:, 1]); assert sp.max() <= 3.0 + 1e-6 and np.abs(r.velocities[:, 2]).max() <= LIM.max_vertical_speed + 1e-6
    dt = LC.dt
    p = r.positions; v = r.velocities; a = r.accelerations
    assert np.allclose(p[1:] - p[:-1], v[:-1] * dt + 0.5 * a * dt * dt, atol=1e-9), 'positions are the integral of the commanded accelerations'
    w = np.diff(r.yaws) / dt
    assert np.abs(w).max() <= LC.max_yaw_rate + 1e-6 and np.abs(np.diff(w) / dt).max() <= LC.max_yaw_accel + 1e-3


def test_gentle_corner_stays_within_envelope_and_sharp_corner_is_taken_slowly():
    st = world()
    wps = [(2, 3, 1.5), (9, 3, 1.5), (9, 9, 1.5)]                      # 90 degrees, long segments: the largest fillet allows more than the cap -> no slowing needed
    g, f, lp, ref = mk(st, start=(2, 3, 1.5), wps=wps)
    log = simulate(lp, f, ref, (2, 3, 1.5), (0, 0, 0), T=16.0, v_cap=3.0)
    cross, _ = ref.project(log['p'])
    assert cross.max() < 1.2 and log['status'][-1] == 'GOAL_REACHED'
    assert np.linalg.norm(log['a'], axis=1).max() <= LIM.max_acceleration * 1.05 and np.linalg.norm(log['v'], axis=1).max() <= 3.0 + 0.05
    hair = [(2, 3, 1.5), (8, 3, 1.5), (3, 4.0, 1.5)]                   # ~170 degree turn: fillet radius ~0.3 m -> corner speed floor
    g2, f2, lp2, ref2 = mk(st, start=(2, 3, 1.5), wps=hair)
    assert ref2.vlim[1] < 1.1, "fillet radius ~0.25 m -> sqrt(a R) = 1.0 m/s"
    log2 = simulate(lp2, f2, ref2, (2, 3, 1.5), (0, 0, 0), T=30.0, v_cap=3.0)
    near = np.linalg.norm(log2['p'] - np.array([8, 3, 1.5]), axis=1) < 1.0
    assert near.any() and np.linalg.norm(log2['v'][near], axis=1).min() < 1.0, 'slows for the hairpin'
    assert np.linalg.norm(log2['a'], axis=1).max() <= LIM.max_acceleration * 1.05


def test_moving_obstacle_is_avoided():
    st = world(); g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (10, 6, 1.5)])
    def dyn(t):                                                        # a 0.3 m object crossing the route from y=9.5 towards y=2.5 at 1.8 m/s, arriving at x=6 around t=2.5 s
        return dict(pos=np.array([[6.0, 9.5 - 1.8 * t, 1.5]]), vel=np.array([[0.0, -1.8, 0.0]]), pos_std=np.array([0.1]), vel_std=np.array([0.2]), radius=np.array([0.3]))
    log = simulate(lp, f, ref, (2, 6, 1.5), (0, 0, 0), T=10.0, v_cap=3.0, dyn_fn=dyn, stop_on_goal=False)
    assert log['dyn_sep'].min() > FOOT * 0.8, 'keeps clear of the moving object (separation between surfaces, true motion)'
    assert np.linalg.norm(log['p'][-1] - np.array([10, 6, 1.5])) < 1.5, 'still makes progress to the goal afterwards'


def test_hovering_at_the_goal_still_evades_a_moving_object():
    """Regression 2026-11-11: GOAL_REACHED used to return before any planning, so a person walking into the hovering drone was never avoided (0.65 m centre distance, contact 0.61)."""
    st = world(); g, f, lp, ref = mk(st, start=(6, 6, 1.5), wps=[(5.9, 6, 1.5), (6, 6, 1.5)])      # the drone sits at its goal
    def dyn(t):                                                        # a 0.3 m person walks along x=6.4 from y=0 to y=12 at 1.0 m/s: passes 0.4 m beside the hovering drone around t=6 s
        return dict(pos=np.array([[6.4, 0.0 + 1.0 * t, 1.5]]), vel=np.array([[0.0, 1.0, 0.0]]), pos_std=np.array([0.1]), vel_std=np.array([0.1]), radius=np.array([0.3]))
    log = simulate(lp, f, ref, (6, 6, 1.5), (0, 0, 0), T=12.0, v_cap=3.0, dyn_fn=dyn, stop_on_goal=False)
    assert log['dyn_sep'].min() > FOOT * 0.8, 'keeps clear of the person walking past the hovering drone (surface separation)'


def test_two_moving_obstacles_do_not_crash_and_are_avoided():
    """Regression (2026-11-10 SITL exploration): with TWO tracked objects feasibility() raised 'operands could not be broadcast (512,1) (2,1)'
    and the local planner node died mid-flight. Two objects crossing the route from opposite sides."""
    st = world(); g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (10, 6, 1.5)])
    def dyn(t):
        return dict(pos=np.array([[6.0, 9.5 - 1.8 * t, 1.5], [7.5, 2.5 + 1.5 * t, 1.5]]), vel=np.array([[0.0, -1.8, 0.0], [0.0, 1.5, 0.0]]),
                    pos_std=np.array([0.1, 0.1]), vel_std=np.array([0.2, 0.2]), radius=np.array([0.3, 0.3]))
    log = simulate(lp, f, ref, (2, 6, 1.5), (0, 0, 0), T=10.0, v_cap=3.0, dyn_fn=dyn, stop_on_goal=False)
    assert log['dyn_sep'].min() > FOOT * 0.8, 'keeps clear of both moving objects'
    assert np.linalg.norm(log['p'][-1] - np.array([10, 6, 1.5])) < 1.5, 'still makes progress to the goal afterwards'


def test_cap_zero_brakes_to_stop_and_state_unsafe_is_reported():
    st = world(); g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (10, 6, 1.5)])
    log = simulate(lp, f, ref, (2, 6, 1.5), (2.5, 0, 0), T=3.0, v_cap=0.0, stop_on_goal=False)
    assert np.linalg.norm(log['v'][-1]) < 0.15 and 'SENSOR_STOP' in set(log['status'])
    st2 = world(); st2[24:28, :, :] = 2                                # wall right next to the vehicle (inside the clearance radius)
    g2, f2, lp2, ref2 = mk(st2, start=(2.1, 6, 1.5), wps=[(2.1, 6, 1.5), (10, 6, 1.5)])
    r = lp2.plan(f2, ref2, np.array([2.1, 6, 1.5]), np.array([1.0, 0, 0]), 0.0, 3.0)
    assert r.status in ('STATE_UNSAFE', 'BRAKING')


def test_no_reference_brakes():
    st = world(); g, f, lp, _ = mk(st)
    r = lp.plan(f, None, np.array([2, 6, 1.5]), np.array([2.0, 0, 0]), 0.0, 3.0)
    assert r.status == 'NO_REFERENCE' and np.linalg.norm(r.velocities[-1]) < 0.3


def test_speed_ramp_respects_every_cap():
    st = world(); g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (11, 6, 1.5)])
    for cap in (1.0, 2.0, 3.0):
        lp.reset()
        log = simulate(lp, f, ref, (2, 6, 1.5), (0, 0, 0), T=14.0, v_cap=cap)
        sp = np.linalg.norm(log['v'], axis=1)
        assert sp.max() <= cap + 0.12, 'cap %.1f exceeded: %.2f' % (cap, sp.max())
        assert sp.max() >= 0.8 * cap


def test_yaw_faces_direction_of_travel_and_holds_when_slow():
    lp = LocalPlanner(LC, LIM)
    V = np.zeros((26, 3)); V[:, 1] = 2.0                                # moving +y while the vehicle faces +x
    y = lp.plan_yaw(V, 0.0)
    assert abs(y[-1] - math.pi / 2) < 0.05 and np.abs(np.diff(y) / LC.dt).max() <= LC.max_yaw_rate + 1e-6
    assert np.allclose(lp.plan_yaw(np.zeros((26, 3)), 0.7), 0.7)


# ---------------------------------------------------------------- governor
def G(**k):
    return GovernorInputs(**k)


def test_governor_each_required_limiter():
    gv = SpeedGovernor(GovernorConfig(v_max=3.0))
    assert gv.target(G())[0] == 3.0
    cap, why = gv.target(G(min_clearance_ahead_m=0.3)); assert cap < 1.5 and 'obstacle_near' in why
    cap, why = gv.target(G(glass_near=True)); assert cap == 1.0 and 'glass_suspected' in why
    cap, why = gv.target(G(vio_quality=0.5)); assert 0 < cap < 3.0 and 'vio_confidence_low' in why
    cap, why = gv.target(G(vio_quality=0.1)); assert cap == 0.0 and 'vio_lost' in why
    cap, why = gv.target(G(front_camera='STALE')); assert cap == 0.0 and 'front_camera_stale' in why
    cap, why = gv.target(G(rear_camera='LOST')); assert cap == 1.5 or cap < 3.0
    cap, why = gv.target(G(front_camera='DEGRADED')); assert cap == 1.5 and 'camera_degraded' in why
    cap, why = gv.target(G(corridor_width_m=1.0)); assert cap == 0.8 and 'narrow_passage' in why
    cap, why = gv.target(G(risk_level=2)); assert cap == 1.5 and 'collision_risk_medium' in why
    cap, why = gv.target(G(risk_level=3)); assert abs(cap - 0.6) < 1e-9 and 'collision_risk_high' in why
    cap, why = gv.target(G(vio_required=True)); assert cap == 0.0 and 'vio_quality_unavailable' in why
    cap, why = gv.target(G(front_camera='LOST', rear_camera='LOST', front_required=False)); assert cap == 0.0 and 'both_cameras_lost' in why


def test_governor_decreases_at_once_and_rises_slowly():
    gv = SpeedGovernor(GovernorConfig(v_max=3.0, rise_rate=0.5))
    assert gv.update(0.1, G(glass_near=True))[0] == 1.0
    c = gv.update(0.1, G())[0]
    assert abs(c - 1.05) < 1e-9
    for _ in range(100): c = gv.update(0.1, G())[0]
    assert c == 3.0
    assert gv.update(0.1, G(front_camera='LOST'))[0] == 0.0


def test_a_lowered_cap_brakes_at_the_deceleration_limit_never_beyond_it():
    st = world(); g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (11, 6, 1.5)])
    r = lp.plan(f, ref, (4, 6, 1.5), (3.0, 0, 0), 0.0, 0.5)             # moving at 3 m/s when the cap suddenly drops to 0.5
    assert np.linalg.norm(r.accelerations, axis=1).max() <= max(LIM.max_acceleration, LIM.max_deceleration) + 1e-6
    assert r.velocities[1, 0] >= 3.0 - LIM.max_deceleration * LC.dt - 1e-6, 'speed falls no faster than the deceleration limit'
    r2 = lp.plan(f, ref, (4, 6, 1.5), (300.0, 0, 0), 0.0, 0.5)            # absurd (noisy) velocity estimate: still bounded
    assert np.linalg.norm(r2.accelerations, axis=1).max() <= max(LIM.max_acceleration, LIM.max_deceleration) + 1e-6


def test_calm_hover_at_the_stop_line_with_noisy_delayed_state():
    st = world(); st[80:83, :, :] = 2
    g, f, lp, ref = mk(st, wps=[(2, 6, 1.5), (12, 6, 1.5)])
    log = simulate(lp, f, ref, (2, 6, 1.5), (0, 0, 0), T=20.0, v_cap=2.0, true_dist=true_clear(st), stop_on_goal=False, v_noise=0.15, delay_steps=2)
    tail = slice(len(log['t']) // 2, None); P = log['p'][tail]; sp = np.linalg.norm(log['v'][tail], axis=1)
    assert np.ptp(P[:, 0]) < 0.6 and np.ptp(P[:, 1]) < 0.5 and sp.mean() < 0.3, 'hover is calm despite velocity noise (0.15 m/s) and 0.1 s latency'
    assert np.nanmin(log['dist']) >= FOOT + 0.3
