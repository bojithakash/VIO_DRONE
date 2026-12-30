import math
import numpy as np
import pytest
from drone_three_control.setpoints import (FOLLOW, HOLD, IDLE, TAKEOFF, ControlConfig, SetpointGenerator, Trajectory, Vehicle, sample_trajectory, validate_trajectory)

CFG = ControlConfig()


def veh(p=(0, 0, 1.5), v=(0, 0, 0), yaw=0.0):
    return Vehicle(np.array(p, float), np.array(v, float), float(yaw))


def line(stamp, v=1.0, n=26, dt=0.08, status=0, yaw=0.0, p0=(0, 0, 1.5)):
    t = np.arange(n) * dt
    pos = np.array(p0, float)[None] + np.stack([v * t, 0 * t, 0 * t], 1)
    vel = np.tile([v, 0, 0], (n, 1)).astype(float)
    return Trajectory(stamp, dt, pos, vel, np.zeros((n - 1, 3)), np.full(n, yaw), status)


def test_sampling_interpolates_wraps_yaw_and_never_extrapolates():
    tr = line(0.0, v=1.0)
    p, v, a, y = sample_trajectory(tr, 0.04)
    assert np.allclose(p, [0.04, 0, 1.5]) and np.allclose(v, [1, 0, 0])
    assert sample_trajectory(tr, 25 * 0.08 + 1e-6) is None
    tr.yaw[:] = [3.1, -3.1] + [-3.1] * 24                                            # crosses +-pi: the short way is 0.083 rad, not 6.2
    assert abs(sample_trajectory(tr, 0.04)[3]) > 3.0


def test_follow_tracks_a_fresh_trajectory_with_lookahead():
    g = SetpointGenerator(CFG); v = veh(); g.set_mode(FOLLOW, 10.0, v)
    sp = g.update(10.05, v, line(10.0, v=1.0))
    assert sp.fault == '' and sp.mode == 'FOLLOW'
    assert np.allclose(sp.pos, [1.0 * (0.05 + CFG.lookahead_s), 0, 1.5], atol=1e-6) and np.allclose(sp.vel, [1, 0, 0])


@pytest.mark.parametrize('mk,why', [(lambda now: None, 'no trajectory'), (lambda now: line(now - 0.5), 'stale'), (lambda now: line(now - 3.0), 'stale'),
                                    (lambda now: line(now, status=2), 'not followable'), (lambda now: line(now, status=4), 'not followable'),
                                    (lambda now: line(now + 5.0), 'future')])
def test_unusable_trajectory_brakes_and_holds_never_follows(mk, why):
    g = SetpointGenerator(CFG); v = veh(v=(1.5, 0, 0)); g.set_mode(FOLLOW, 10.0, v)
    sp = g.update(10.0, v, mk(10.0))
    assert why in sp.fault
    assert np.allclose(sp.vel, 0) and np.allclose(sp.acc, 0)
    brake = 1.5 * 1.5 / (2 * CFG.brake_deceleration)                                    # v^2 / 2a ahead of the vehicle
    assert np.allclose(sp.pos, [brake, 0, 1.5], atol=1e-6)
    sp2 = g.update(10.05, veh(p=(0.3, 0, 1.5), v=(0.8, 0, 0)), mk(10.05))
    assert np.allclose(sp2.pos, sp.pos), 'the hold point is captured once, not chased'


def test_exhausted_nan_and_malformed_trajectories_are_refused():
    g = SetpointGenerator(CFG); v = veh(); g.set_mode(FOLLOW, 100.0, v)
    CFG2 = ControlConfig(trajectory_max_age_s=10.0); g2 = SetpointGenerator(CFG2); g2.set_mode(FOLLOW, 0.0, v)
    assert 'exhausted' in g2.update(5.0, v, line(0.0)).fault
    bad = line(0.0); bad.pos[3, 0] = np.nan
    assert 'non-finite' in validate_trajectory(bad)
    assert 'malformed' in validate_trajectory(Trajectory(0.0, 0.08, np.zeros((1, 3)), np.zeros((1, 3)), np.zeros((0, 3)), np.zeros(1)))
    assert g.update(1.0, Vehicle(np.array([np.nan, 0, 1.0]), np.zeros(3), 0.0), None) is None, 'a non-finite vehicle state yields no setpoint'


def test_envelope_clamp_property_random_trajectories():
    rng = np.random.default_rng(0); c = ControlConfig()
    for _ in range(300):
        n = 26; dt = 0.08
        tr = Trajectory(5.0, dt, rng.normal(0, 30, (n, 3)), rng.normal(0, 12, (n, 3)), rng.normal(0, 40, (n - 1, 3)), rng.uniform(-4, 4, n), 0)
        v = veh(p=rng.normal(0, 3, 3), v=rng.normal(0, 1, 3)); g = SetpointGenerator(c); g.set_mode(FOLLOW, 5.0, v)
        sp = g.update(5.0 + rng.uniform(0, 1.0), v, tr)
        assert sp is not None and all(np.all(np.isfinite(x)) for x in (sp.pos, sp.vel, sp.acc)) and math.isfinite(sp.yaw)
        assert np.hypot(*sp.vel[:2]) <= c.max_horizontal_speed + 1e-9 and abs(sp.vel[2]) <= c.max_vertical_speed + 1e-9
        assert np.linalg.norm(sp.acc) <= c.max_acceleration + 1e-9 and np.linalg.norm(sp.pos - v.pos) <= c.max_lead_m + 1e-9


def test_clamp_flags_name_the_limits_that_acted():
    g = SetpointGenerator(CFG); v = veh(); g.set_mode(FOLLOW, 0.0, v)
    tr = line(0.0, v=9.0); tr.acc[:] = [30, 0, 0]
    sp = g.update(0.0, v, tr)
    assert {'horizontal_speed', 'acceleration'} <= set(sp.clamped)
    far = line(0.0, v=0.0, p0=(50, 0, 1.5)); sp = SetpointGenerator(CFG)
    sp.set_mode(FOLLOW, 0.0, v); out = sp.update(0.0, v, far)
    assert 'lead_distance' in out.clamped and np.linalg.norm(out.pos - v.pos) <= CFG.max_lead_m + 1e-9


def test_takeoff_ramp_holds_xy_reaches_target_and_latches_done_only_when_there():
    g = SetpointGenerator(CFG); v = veh(p=(2.0, 3.0, 0.17)); g.set_mode(TAKEOFF, 0.0, v, takeoff_altitude_m=1.5)
    zs = []
    for k in range(1, 40):
        t = k * 0.1; sp = g.update(t, veh(p=(2.0, 3.0, min(0.17 + 0.6 * t, 1.67))), None)
        zs.append(sp.pos[2]); assert np.allclose(sp.pos[:2], [2.0, 3.0]) and not sp.clamped
        if t < 2.4: assert not sp.takeoff_done
    assert all(b >= a - 1e-12 for a, b in zip(zs, zs[1:])) and abs(zs[-1] - 1.67) < 1e-9 and sp.takeoff_done and sp.vel[2] == 0.0
    assert abs(zs[4] - (0.17 + 0.6 * 0.5)) < 1e-9, 'constant climb rate'


def test_takeoff_not_done_while_vehicle_is_not_there():
    g = SetpointGenerator(CFG); g.set_mode(TAKEOFF, 0.0, veh(p=(0, 0, 0.17)), takeoff_altitude_m=1.5)
    sp = g.update(10.0, veh(p=(0, 0, 0.5)), None)
    assert sp.pos[2] == pytest.approx(1.67) and not sp.takeoff_done and np.linalg.norm(sp.pos - np.array([0, 0, 0.5])) <= CFG.max_lead_m + 1e-9


def test_hold_brakes_to_the_stopping_point_and_stays():
    g = SetpointGenerator(CFG); g.set_mode(HOLD, 0.0, veh()); v = veh(p=(1, 1, 1.5), v=(2.0, 0, 0))
    sp = g.update(1.0, v, None)
    assert np.allclose(sp.pos, [1 + 4 / (2 * CFG.brake_deceleration), 1, 1.5]) and np.allclose(sp.vel, 0)
    assert np.allclose(g.update(1.1, veh(p=(1.2, 1, 1.5), v=(1.5, 0, 0)), None).pos, sp.pos)


def test_idle_holds_current_position_and_yaw_slews_at_the_rate_limit_the_short_way():
    g = SetpointGenerator(CFG); v = veh(p=(1, 2, 3), yaw=3.0); sp = g.update(0.0, v, None)
    assert sp.mode == 'IDLE' and np.allclose(sp.pos, [1, 2, 3])
    g.set_mode(FOLLOW, 0.0, v); tr = line(0.0, yaw=-3.0, p0=(1, 2, 3)); yaws = [sp.yaw]
    for k in range(1, 8):
        s = g.update(k * 0.05, v, tr_k := line(k * 0.05, yaw=-3.0, p0=(1, 2, 3))); yaws.append(s.yaw)
    steps = [abs(((b - a + math.pi) % (2 * math.pi)) - math.pi) for a, b in zip(yaws, yaws[1:])]
    assert max(steps) <= CFG.max_yaw_rate * 0.05 + 1e-9 and all(abs(s) < 0.2 for s in steps), 'goes through +-pi (0.28 rad apart), not the long way round'


def test_hold_point_never_latches_below_the_minimum_hold_height():
    """Regression (2026-11-10 SITL): a FOLLOW fault while the vehicle dipped to 0.3 m latched the hold at 0.3 m; the planner refuses starts below its
    0.5 m band, so no trajectory came back and the drone stayed low for good. With min_hold_z_m the hold point is lifted, xy unchanged."""
    cfg = ControlConfig(min_hold_z_m=0.7)
    g = SetpointGenerator(cfg); v = veh(p=(1.0, 2.0, 0.3)); g.set_mode(FOLLOW, 10.0, v)
    sp = g.update(10.0, v, None)                                                   # no trajectory -> fault -> brake-and-hold
    assert sp.fault and sp.pos[2] == pytest.approx(0.7) and np.allclose(sp.pos[:2], [1.0, 2.0])
    g2 = SetpointGenerator(cfg); v2 = veh(p=(0, 0, 0.4)); g2.set_mode(HOLD, 0.0, v2)
    assert g2.update(0.0, v2, None).pos[2] == pytest.approx(0.7)
    g3 = SetpointGenerator(cfg); v3 = veh(p=(0, 0, 1.5)); g3.set_mode(HOLD, 0.0, v3)    # above the floor: unchanged
    assert g3.update(0.0, v3, None).pos[2] == pytest.approx(1.5)
    g4 = SetpointGenerator(CFG); v4 = veh(p=(0, 0, 0.3)); g4.set_mode(HOLD, 0.0, v4)    # default: no floor (unchanged behaviour)
    assert g4.update(0.0, v4, None).pos[2] == pytest.approx(0.3)


def test_feedforward_is_smoothed_and_jerk_limited_position_velocity_untouched():
    """2026-11-10 flight log: raw MPPI acceleration (changing ~1.2 m/s^2 RMS per cycle) rocked the vehicle in pitch."""
    cfg = ControlConfig(acc_ff_gain=0.5, acc_ff_tau_s=0.3, max_jerk=4.0)
    g = SetpointGenerator(cfg); v = veh(); g.set_mode(FOLLOW, 0.0, v)
    rng = np.random.default_rng(0); out = []
    for i in range(200):                                                        # 20 Hz, alternating +-1.5 m/s^2 noisy feed-forward
        t = i * 0.05; tr = line(t, v=0.5)
        tr.acc[:] = np.array([1.5 * (-1) ** i + rng.normal(0, 0.3), 0.0, 0.0])
        sp = g.update(t, v, tr); out.append(sp.acc[0])
        assert np.allclose(sp.vel, [0.5, 0, 0]), 'velocity setpoint untouched'
    a = np.array(out); d = np.abs(np.diff(a))
    assert d.max() <= 4.0 * 0.05 + 1e-9, 'jerk limit'
    assert np.std(a[20:]) < 0.15, 'flicker suppressed (raw input std ~1.5)'
    g0 = SetpointGenerator(CFG); g0.set_mode(FOLLOW, 0.0, v); tr = line(0.0); tr.acc[:] = [1.0, 0, 0]
    assert g0.update(0.0, v, tr).acc[0] == pytest.approx(1.0), 'defaults keep the old behaviour'
