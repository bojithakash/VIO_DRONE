import math
import os

import yaml
from conftest import CONFIG
from drone_three_control import setpoints as S
from drone_three_px4_bridge.logic import NAV_OFFBOARD, BridgeLogic, Command, Px4State
from drone_three_px4_bridge.sonar_guard import FRONT, REAR, GuardConfig, Reading, SonarGuard

NOW = 100.0


def rd(r, age=0.0):
    return Reading(NOW - age, r, math.isfinite(r))


NONE = rd(math.inf)


def guard(**kw):
    return SonarGuard(GuardConfig(**kw))


def test_glass_ahead_stops_a_forward_moving_drone():
    g = guard()
    assert g.update(NOW, rd(0.6), NONE, 0.7) != ''          # trip distance at 0.7 m/s = 0.48 + 0.175 + 0.245 = 0.90 m


def test_far_obstacle_does_not_trip():
    assert guard().update(NOW, rd(3.0), NONE, 0.7) == ''


def test_trip_distance_grows_with_speed_and_includes_the_nose():
    g = guard()
    assert g.trip_distance(0.0) == 0.18 + 0.30
    assert g.trip_distance(1.2) > g.trip_distance(0.7) > g.trip_distance(0.0)
    assert math.isclose(g.trip_distance(1.0), 0.48 + 0.25 + 0.5)


def test_moving_away_from_the_obstacle_is_not_stopped_but_stays_latched_until_release():
    g = guard()
    assert g.update(NOW, rd(0.6), NONE, 0.7)                 # tripped
    assert g.update(NOW, rd(0.6), NONE, 0.0) != ''           # stationary: STILL latched (no creep into the glass)
    assert g.update(NOW, rd(0.7), NONE, -0.3) != ''          # backing off, still inside release distance
    assert g.update(NOW, rd(0.9), NONE, -0.3) == ''          # beyond 0.48 + 0.30 = 0.78 m: released


def test_rear_sonar_guards_backward_motion_only():
    g = guard()
    assert g.update(NOW, NONE, rd(0.6), -0.7) != ''
    g = guard()
    assert g.update(NOW, NONE, rd(0.6), 0.7) == ''           # flying forward away from the rear obstacle


def test_too_close_is_an_obstacle_not_free_space():
    g = guard()
    assert 'minimum range' in g.update(NOW, rd(-math.inf), NONE, 0.0)


def test_no_echo_is_not_a_stop():
    assert guard().update(NOW, NONE, NONE, 1.0) == ''


def test_stale_or_faulty_sensor_stops_a_fast_approach_but_not_a_slow_one():
    g = guard()
    assert 'stale' in g.update(NOW, rd(2.0, age=1.0), NONE, 0.8)
    assert 'fault' in guard().update(NOW, rd(math.nan), NONE, 0.8)
    assert guard().update(NOW, rd(2.0, age=1.0), NONE, 0.2) == ''
    assert guard().update(NOW, rd(2.0, age=1.0), NONE, -0.8) == ''     # moving away from that sensor


def test_missing_sensors_can_be_declared_not_required_but_range_check_stays():
    g = guard(require_sensors=False)
    assert g.update(NOW, rd(2.0, age=5.0), NONE, 0.8) == ''
    assert g.update(NOW, rd(0.6), NONE, 0.7) != ''


def test_stale_reading_clears_the_latch_into_the_blindness_rule():
    g = guard()
    g.update(NOW, rd(0.6), NONE, 0.7)
    assert g.latched[FRONT]
    assert g.update(NOW, rd(0.6, age=2.0), NONE, 0.0) == ''
    assert not g.latched[FRONT]


def test_bridge_holds_instead_of_following_when_sonar_trips():
    L = BridgeLogic(yaml.safe_load(open(os.path.join(CONFIG, 'flight_controller.yaml')))['px4_bridge'])
    px = Px4State(connected=True, armed=True, landed=False, nav_state=NAV_OFFBOARD, preflight_ok=True, local_valid=True)
    cmd = Command(mode=S.FOLLOW, stamp=NOW)
    assert L.decide(NOW, px, cmd).mode == S.FOLLOW
    d = L.decide(NOW, px, cmd, sonar_stop='front sonar STOP: obstacle at 0.60 m')
    assert d.mode == S.HOLD and 'sonar' in d.watchdog
    assert L.decide(NOW, px, Command(mode=S.LAND, stamp=NOW), sonar_stop='x').mode == S.LAND     # landing is never blocked by the guard


def test_config_nose_extent_matches_the_airframe():
    cfgd = yaml.safe_load(open(os.path.join(CONFIG, 'drone_three.yaml')))
    ext = yaml.safe_load(open(os.path.join(CONFIG, 'camera_extrinsics.yaml')))
    a = cfgd['airframe']
    tip = a['motor_radius_from_center_m'] / math.sqrt(2) + a['propeller_diameter_m'] / 2          # front prop tip along x
    need = tip - ext['front_sonar']['xyz'][0]
    sg = yaml.safe_load(open(os.path.join(CONFIG, 'flight_controller.yaml')))['px4_bridge']['sonar_guard']
    assert sg['nose_extent_m'] >= need - 1e-3, 'nose_extent_m must cover the propeller tips ahead of the sonar'
    assert abs(ext['rear_sonar']['xyz'][0]) == abs(ext['front_sonar']['xyz'][0])


def test_user_mode_trips_at_fixed_25cm_clear_of_props_and_never_latches():
    sg = yaml.safe_load(open(os.path.join(CONFIG, 'flight_controller.yaml')))['px4_bridge']['sonar_guard']
    g = SonarGuard(GuardConfig(**{k: v for k, v in sg.items() if k != 'enabled'}))
    assert math.isclose(g.trip_distance(1.0), 0.18 + 0.25) and g.trip_distance(0.1) == g.trip_distance(1.5)     # speed does not move the trip distance
    assert g.update(NOW, rd(1.0), NONE, 0.7) == ''                      # no early hesitation at 1 m
    assert g.update(NOW, rd(0.40), NONE, 0.7) != ''                     # 0.40 m of sonar range < 0.43 m: brake
    assert g.update(NOW, rd(0.40), NONE, 0.0) == ''                     # stopped: released at once, the planner's new path continues
    assert not g.latched[FRONT]
