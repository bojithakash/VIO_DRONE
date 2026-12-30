import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from drone_three_camera.health import (CameraHealthMonitor, STARTING, OK, DEGRADED, STALE, LOST, RECOVERING)  # noqa: E402

LAT = 0.005          # sensor stamp is 5 ms older than the receive time (normal pipeline latency)


class Feed:
    """Synthetic camera feeding a monitor; evaluates every 0.1 s like the node's report timer."""
    def __init__(self, mon, hz=30.0, t=0.0):
        self.mon, self.hz, self.t, self.last = mon, hz, t, None
        self.n = 0
        self.hist = []                                   # every evaluation, in order

    def advance(self, dur, color=True, depth=True, imu=False, valid=0.5, skip=(), imu_hz=200.0, hz=None, pair_skew=None, depth_lat=LAT):
        hz = hz or self.hz
        end = self.t + dur
        step = 1.0 / hz
        nxt_eval = self.t + 0.1
        while self.t < end - 1e-9:
            self.t += step
            self.n += 1
            if self.n not in skip:
                if color:
                    self.mon.on_color(self.t, self.t - LAT)
                if depth:
                    self.mon.on_depth(self.t, self.t - depth_lat, valid)
                if pair_skew is not None and color and depth:
                    self.mon.on_pair(pair_skew, self.t)
            if imu:
                for k in range(int(imu_hz * step)):
                    self.mon.on_imu(self.t, self.t - LAT)
            if self.t >= nxt_eval:
                self.last = self.mon.evaluate(self.t)
                self.hist.append(self.last)
                nxt_eval += 0.1
        self.last = self.mon.evaluate(self.t)
        return self.last


def test_starting_then_lost_if_no_frames_ever():
    m = CameraHealthMonitor()
    assert m.evaluate(1.0).state == STARTING
    r = m.evaluate(9.0)
    assert r.state == LOST and 'no frames since start' in r.reason


def test_normal_flow_is_ok_and_reports_rates():
    f = Feed(CameraHealthMonitor())
    r = f.advance(3.0)
    assert r.state == OK and r.reason == '' and r.data_flowing
    assert abs(r.color_fps - 30) < 1.5 and abs(r.depth_fps - 30) < 1.5
    assert r.color_dropped == r.depth_dropped == 0 and r.stale_events == 0


def test_stale_then_lost_then_recovering_then_ok():
    m = CameraHealthMonitor()
    f = Feed(m)
    assert f.advance(3.0).state == OK
    r = f.advance(0.7, depth=False)                      # depth silent 0.7 s > stale_timeout 0.5
    assert r.state == STALE and 'depth' in r.reason and not r.depth_ok and r.color_ok
    r = f.advance(2.0, depth=False)                      # silent 2.7 s > lost_timeout 2.0
    assert r.state == LOST
    assert r.stale_events == 1                           # one outage = one event, however long
    r = f.advance(0.5)                                   # data is back: NOT ok yet
    assert r.state == RECOVERING and not r.data_flowing and r.recovery_remaining > 1.0
    r = f.advance(1.0)
    assert r.state == RECOVERING
    r = f.advance(1.2)                                   # hold of 2 s has elapsed
    assert r.state == OK and r.stale_events == 1


def test_relapse_during_recovery_restarts_the_hold():
    m = CameraHealthMonitor()
    f = Feed(m)
    f.advance(3.0)
    f.advance(2.6, color=False)                          # LOST
    assert f.advance(1.0).state == RECOVERING
    assert f.advance(0.7, color=False).state == STALE    # fails again 1 s into the hold
    assert f.advance(0.5).state == RECOVERING
    assert f.advance(1.5).state == RECOVERING            # only 1.5 s of clean data since the relapse
    assert f.advance(1.0).state == OK


def test_dropped_frames_degrade_then_clear_after_the_window():
    m = CameraHealthMonitor()
    f = Feed(m)
    f.advance(3.0)
    n = f.n
    r = f.advance(1.0, skip=set(range(n + 5, n + 10)))   # 5 consecutive colour+depth frames lost (0.17 s: far below stale)
    assert r.state == DEGRADED and 'dropped' in r.reason
    assert r.color_dropped >= 5 and r.depth_dropped >= 5
    r = f.advance(6.0)                                   # drop_window_s = 5 s
    assert r.state == OK


def test_low_frame_rate_is_degraded():
    f = Feed(CameraHealthMonitor())
    f.advance(3.0)
    r = f.advance(3.0, hz=15.0)
    assert r.state == DEGRADED and 'rate' in r.reason


def test_non_monotonic_stamp_is_an_anomaly():
    m = CameraHealthMonitor()
    f = Feed(m)
    f.advance(3.0)
    m.on_color(f.t, f.t - 0.5)                           # stamp jumps backwards
    r = m.evaluate(f.t)
    assert r.anomalies == 1 and r.state == DEGRADED and 'timestamp' in r.reason
    assert f.advance(6.0).state == OK                    # forgotten after anomaly_window_s


def test_stamp_from_the_future_or_far_past_is_an_anomaly():
    m = CameraHealthMonitor()
    f = Feed(m)
    f.advance(3.0)
    m.on_depth(f.t, f.t + 1.0, 0.5)                      # future
    assert m.evaluate(f.t).anomalies >= 1
    m2 = CameraHealthMonitor()
    f2 = Feed(m2)
    f2.advance(3.0)
    m2.on_color(f2.t, f2.t - 5.0 + LAT)                  # looks like a 5 s old frame (also non-monotonic)
    assert m2.evaluate(f2.t).anomalies >= 1


def test_blind_depth_is_degraded_but_unknown_is_not():
    f = Feed(CameraHealthMonitor())
    assert f.advance(3.0, valid=0.5).state == OK
    r = f.advance(1.0, valid=0.01)
    assert r.state == DEGRADED and 'blind' in r.reason and abs(r.valid_depth_fraction - 0.01) < 1e-6
    assert f.advance(1.0, valid=0.5).state == OK
    f2 = Feed(CameraHealthMonitor())
    assert f2.advance(3.0, valid=None).state == OK       # depth content not measured -> no claim


def test_sync_skew_degrades():
    m = CameraHealthMonitor()
    f = Feed(m)
    assert f.advance(3.0, pair_skew=0.005).state == OK
    r = f.advance(1.0, pair_skew=0.06)
    assert r.state == DEGRADED and 'skew' in r.reason
    assert f.advance(1.0, pair_skew=0.004).state == OK and m.pairs > 50


def test_required_imu_loss_is_stale_and_optional_imu_is_only_degraded():
    req = CameraHealthMonitor(dict(imu_required=True))
    f = Feed(req)
    assert f.advance(3.0, imu=True).state == OK
    assert f.advance(0.8, imu=False).state == STALE
    opt = CameraHealthMonitor(dict(imu_required=False))
    g = Feed(opt)
    assert g.advance(3.0, imu=True).state == OK
    r = g.advance(0.8, imu=False)
    assert r.state == DEGRADED and 'IMU' in r.reason
    never = CameraHealthMonitor(dict(imu_required=True))
    assert Feed(never).advance(9.0, imu=False).state == LOST     # IMU never came up: LOST after startup_timeout


def test_two_cameras_are_judged_independently():
    front, rear = CameraHealthMonitor(), CameraHealthMonitor()
    ff, fr = Feed(front), Feed(rear)
    ff.advance(3.0), fr.advance(3.0)
    assert ff.advance(2.5, color=False, depth=False).state == LOST
    assert fr.advance(2.5).state == OK                   # rear unaffected


def test_property_never_ok_while_silent_and_never_lost_to_ok_directly():
    """Random outage schedules: safety invariants must hold at EVERY evaluation, not just at step boundaries."""
    rng = random.Random(1234)
    checked = 0
    for trial in range(60):
        m = CameraHealthMonitor(dict(imu_required=rng.random() < 0.5))
        f = Feed(m)
        for _ in range(rng.randint(5, 12)):
            mode = rng.choice(['ok', 'ok', 'no_depth', 'no_color', 'none', 'slow'])
            dur = rng.choice([0.2, 0.4, 0.7, 1.5, 2.6, 3.0])
            f.advance(dur, color=mode not in ('no_color', 'none'), depth=mode not in ('no_depth', 'none'), imu=True,
                      hz=15.0 if mode == 'slow' else None)
        prev = None
        for r in f.hist:
            checked += 1
            req_ages = [r.color_age, r.depth_age] + ([r.imu_age] if r.imu_required else [])
            if r.state in (OK, DEGRADED):
                assert max(req_ages) <= m.cfg['stale_timeout_s'] + 1e-6, (trial, r)       # data flows only if every required stream is fresh
            started = all(x < float('inf') for x in req_ages)
            if started and max(req_ages) > m.cfg['lost_timeout_s']:
                assert r.state == LOST, (trial, r)                                          # once running, silence > lost_timeout is LOST
            if r.state == RECOVERING:
                assert not r.data_flowing
            if prev in (STALE, LOST):
                assert r.state not in (OK, DEGRADED), (trial, prev, r)                      # must pass through RECOVERING
            prev = r.state
    assert checked > 5000


def test_an_outage_is_not_also_counted_as_dropped_frames_in_the_window():
    f = Feed(CameraHealthMonitor())
    f.advance(3.0)
    f.advance(2.7, depth=False)
    r = f.advance(2.5)                                    # recovered and held 2 s
    assert r.state in (OK,), r.reason
    assert r.depth_dropped > 50 and r.drops_in_window == 0   # cumulative keeps the truth, the quality window does not double count


def test_streams_flowing_but_never_paired_is_degraded_when_pairs_are_required():
    m = CameraHealthMonitor(dict(require_pairs=True, pair_timeout_s=1.0))
    f = Feed(m)
    r = f.advance(0.5)
    assert r.state == STARTING                             # still measuring: never OK on a handful of frames
    r = f.advance(2.0)                                     # colour + depth flow, but not one matched pair
    assert r.state == DEGRADED and 'not synchronised' in r.reason
    r = f.advance(1.0, pair_skew=0.004)                    # pairs appear
    assert r.state == OK


def test_pairs_that_stop_while_streams_flow_are_degraded():
    m = CameraHealthMonitor(dict(require_pairs=True, pair_timeout_s=1.0))
    f = Feed(m)
    assert f.advance(3.0, pair_skew=0.004).state == OK
    assert f.advance(2.0).state == DEGRADED                # pairing stopped (e.g. stamps drifted apart beyond the match window)


def test_pairs_not_required_keeps_old_behaviour():
    assert Feed(CameraHealthMonitor()).advance(4.0).state == OK


def test_never_ok_before_one_rate_window_of_data():
    m = CameraHealthMonitor()
    f = Feed(m)
    assert f.advance(0.5).state == STARTING and 'measuring rates' in f.last.reason
    assert f.advance(0.4).state == STARTING
    assert f.advance(1.5).state == OK                      # fps_window_s = 2 s of observation elapsed


def test_constant_stamp_offset_between_colour_and_depth_is_caught_by_latency():
    """A constant offset re-pairs frames with small skew, so pair skew cannot see it; the latency comparison does (both signs)."""
    for off in (0.15, -0.05 + 0.005 - 0.2):                      # depth stamps 150 ms older / 200 ms newer than they should be
        f = Feed(CameraHealthMonitor(dict(max_stamp_future_s=1.0)))
        assert f.advance(3.0).state == OK
        r = f.advance(3.0, depth_lat=LAT + off)
        assert r.state == DEGRADED and 'latency' in r.reason, (off, r.reason)
        r = f.advance(7.0)                                          # removing the offset makes the stamps jump (anomalies/drops): allow the 5 s windows to clear
        assert r.state == OK, r.reason


def test_equal_latency_is_ok_even_if_large():
    m = CameraHealthMonitor(dict(max_stamp_age_s=5.0))
    f = Feed(m)
    class Slow(Feed):
        pass
    for _ in range(90):
        f.t += 1 / 30
        m.on_color(f.t, f.t - 0.3)
        m.on_depth(f.t, f.t - 0.3, 0.5)
        r = m.evaluate(f.t)
    assert r.state == OK                                          # a slow but consistent pipeline is not a sync fault
