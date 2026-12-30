import math
import numpy as np
from drone_three_perception import risk as R

CFG = R.RiskConfig()
OBJ = lambda **k: dict(id=1, pos=[3, 0, 1.5], vel=[0, 0, 0], pos_std=[.1] * 3, vel_std=[.1] * 3, radius=.25) | k


def a(ego_v, ego_valid=True, objs=None):
    return R.assess([0, 0, 1.5], ego_v, ego_valid, objs if objs is not None else [OBJ()], 0.387, CFG)


def test_head_on_stationary_object_gives_high_with_ttc():
    r = a([2.0, 0, 0])
    assert r['level'] == R.HIGH and 0.5 < r['ttc'] < 1.5 and r['min_sep'] < 0


def test_ttc_matches_geometry():
    r = a([2.0, 0, 0]); need = (3.0 - 0.387 - 0.25 - CFG.safety_margin_m) / 2.0
    assert abs(r['ttc'] - need) <= CFG.step_s + 1e-9


def test_object_crossing_into_path():
    r = a([0, 0, 0], objs=[OBJ(pos=[0.8, -2.0, 1.5], vel=[0, 1.5, 0])])      # crosses 0.8 m from the hovering drone
    assert r['level'] >= R.MEDIUM and math.isfinite(r['ttc'])
    far = a([0, 0, 0], objs=[OBJ(pos=[2.5, -2.0, 1.5], vel=[0, 1.5, 0])])    # crosses 2.5 m away: safe
    assert far['level'] <= R.LOW


def test_diverging_and_far_is_none():
    assert a([-1.0, 0, 0])['level'] == R.NONE
    assert a([0, 0, 0], objs=[OBJ(pos=[8, 5, 1.5])])['level'] == R.NONE


def test_hover_with_nearby_object_is_low_not_none():
    r = a([0, 0, 0], objs=[OBJ(pos=[1.4, 0, 1.5])])
    assert r['level'] >= R.LOW


def test_uncertainty_raises_risk():
    near = dict(pos=[2.0, 1.0, 1.5])
    lo = a([0, 0, 0], objs=[OBJ(**near, pos_std=[.05] * 3, vel_std=[.05] * 3)])
    hi = a([0, 0, 0], objs=[OBJ(**near, pos_std=[.4] * 3, vel_std=[1.0] * 3)])
    assert hi['probability'] > lo['probability']


def test_unknown_ego_velocity_is_reported():
    assert 'ego velocity unknown' in a([0, 0, 0], ego_valid=False)['reason'] or a([0, 0, 0], ego_valid=False)['level'] == R.NONE
    r = a([0, 0, 0], ego_valid=False, objs=[OBJ(pos=[1.2, 0, 1.5])])
    assert 'ego velocity unknown' in r['reason']


def test_no_objects():
    r = a([1, 0, 0], objs=[])
    assert r['level'] == R.NONE and r['n'] == 0 and math.isinf(r['ttc'])


def test_worst_object_wins():
    r = a([2.0, 0, 0], objs=[OBJ(id=1, pos=[8, 4, 1.5]), OBJ(id=2)])
    assert r['id'] == 2 and r['level'] == R.HIGH


def test_ego_velocity_estimate():
    e = R.EgoVelocity()
    for i in range(10):
        e.add(i * 0.05, [1.0 + 2.0 * i * 0.05, 0, 1.5])
    v, ok = e.estimate()
    assert ok and abs(v[0] - 2.0) < 1e-6
    e2 = R.EgoVelocity(); e2.add(0, [0, 0, 0]); assert not e2.estimate()[1]
