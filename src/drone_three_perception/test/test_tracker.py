import numpy as np
from drone_three_perception.tracker import CONFIRMED, TENTATIVE, MultiObjectTracker, TrackerConfig, cluster_points


def blob(c, n=40, s=0.12, seed=0):
    return np.asarray(c) + np.random.default_rng(seed).normal(0, s, (n, 3))


def test_clustering_separates_and_drops_small():
    p = np.vstack([blob([0, 0, 1], seed=1), blob([3, 0, 1], seed=2), [[10, 10, 1.0]]])
    cl = cluster_points(p, 0.25, 5)
    assert len(cl) == 2 and all(len(c) >= 35 for c in cl) and 10 not in {len(c) for c in cl}
    assert cluster_points(np.empty((0, 3)), 0.25, 3) == []


def run(vel, T=3.0, dt=1 / 15, noise=0.05, start=(0, 0, 1.0), seed=3, **kw):
    tr = MultiObjectTracker(TrackerConfig(**kw)); rng = np.random.default_rng(seed); t = 0.0
    while t < T:
        z = np.asarray(start) + np.asarray(vel) * t + rng.normal(0, noise, 3)
        tr.update(t, [(z, 0.25)]); t += dt
    return tr


def test_velocity_converges_and_confirms_moving():
    tr = run((0.9, 0.0, 0.0))
    assert len(tr.tracks) == 1
    k = tr.tracks[0]
    assert k.state == CONFIRMED and abs(k.vel[0] - 0.9) < 0.15 and abs(k.vel[1]) < 0.15
    assert tr.is_moving(k)
    assert k.vel_std().max() < 0.4


def test_stationary_confirmed_but_not_moving():
    tr = run((0, 0, 0))
    k = tr.tracks[0]
    assert k.state == CONFIRMED and k.speed < 0.15 and not tr.is_moving(k)


def test_one_scan_is_not_enough_and_tentative_expires():
    tr = MultiObjectTracker(); tr.update(0.0, [(np.array([1, 0, 1.0]), 0.2)])
    assert tr.tracks[0].state == TENTATIVE and not tr.is_moving(tr.tracks[0])
    tr.update(1.0, [])
    assert tr.tracks == []


def test_confirmed_coasts_then_dies_by_time():
    tr = run((0.9, 0, 0), T=2.0)
    t = 2.0
    tr.update(t + 0.6, []); assert len(tr.tracks) == 1 and tr.tracks[0].pos_std().max() > 0.1
    tr.update(t + 1.8, []); assert tr.tracks == []


def test_two_crossing_objects_keep_identity():
    tr = MultiObjectTracker(); t = 0.0; ids = {}
    while t < 3.0:
        a = np.array([-1.5 + 0.8 * t, 0.0, 1.0]); b = np.array([1.5 - 0.8 * t, 0.6, 1.0])
        tr.update(t, [(a, .25), (b, .25)]); t += 1 / 15
    conf = [k for k in tr.tracks if k.state == CONFIRMED]
    assert len(conf) == 2
    va = sorted(k.vel[0] for k in conf)
    assert va[0] < -0.5 and va[1] > 0.5


def test_out_of_order_stamp_does_not_break():
    tr = run((0.5, 0, 0), T=1.0)
    tr.update(0.5, [(np.array([0.3, 0, 1.0]), .2)])        # older stamp: no negative prediction
    assert np.all(np.isfinite(tr.tracks[0].P))


def test_sparse_evidence_keeps_moving_track():
    tr = MultiObjectTracker(); rng = np.random.default_rng(5)
    t = 0.0
    while t < 3.0:
        z = np.array([0.9 * t, 0, 1.0]) + rng.normal(0, .05, 3)
        tr.update(t, [(z, .25, int(t * 15) % 5 == 0)]); t += 1 / 15       # evidence only on every 5th scan
    k = tr.tracks[0]
    assert k.state == CONFIRMED and tr.is_moving(k) and abs(k.vel[0] - 0.9) < 0.15 and k.ev_hits >= 2


def test_cluster_without_any_evidence_is_never_moving_and_expires():
    tr = MultiObjectTracker(); rng = np.random.default_rng(6); t = 0.0
    while t < 2.5:                                            # a jittering static cluster, apparent motion from partial views
        tr.update(t, [(np.array([1.0 + 0.4 * np.sin(5 * t), 0, 1.0]) + rng.normal(0, .05, 3), .25, False)]); t += 1 / 15
        assert not any(tr.is_moving(k) for k in tr.tracks) and all(k.ev_hits == 0 for k in tr.tracks)
    tr.update(4.0, [(np.array([1.0, 0, 1.0]), .25, False)])
    assert all(k.t_first >= 3.9 for k in tr.tracks), 'old evidence-free tracks are dropped (fresh one may spawn)'


def test_motion_flag_expires_when_evidence_stops():
    tr = MultiObjectTracker(); rng = np.random.default_rng(7); t = 0.0
    while t < 2.0:
        tr.update(t, [(np.array([0.9 * t, 0, 1.0]) + rng.normal(0, .05, 3), .25, True)]); t += 1 / 15
    assert tr.is_moving(tr.tracks[0])
    while t < 6.5:                                            # the object stops: clusters keep coming, no evidence
        tr.update(t, [(np.array([1.8, 0, 1.0]) + rng.normal(0, .03, 3), .25, False)]); t += 1 / 15
    assert not any(tr.is_moving(k) for k in tr.tracks)
