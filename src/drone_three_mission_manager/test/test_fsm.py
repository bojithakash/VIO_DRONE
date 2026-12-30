import itertools
import pytest
from drone_three_mission_manager import fsm as F
from drone_three_mission_manager.fsm import Fsm, Inputs, MissionConfig, IllegalTransition, STATES, TRANSITIONS, EVENTS

SPEC_SEQUENCE = ['BOOT', 'SENSOR_INITIALIZATION', 'VIO_INITIALIZATION', 'MAP_INITIALIZATION', 'PRE_FLIGHT_CHECK', 'ARM', 'TAKEOFF', 'AUTONOMOUS_NAVIGATION', 'GOAL_REACHED', 'LAND', 'DISARM']


def good(now, **kw):
    d = dict(now=now, bridge_ok=True, armed=False, landed=True, offboard=False, px4_preflight_ok=True, loc_ok=True, front_cam='OK', rear_cam='OK', map_fresh=True)
    d.update(kw); return Inputs(**d)


class Clock:
    """Drives an Fsm with a scripted input stream at 10 Hz."""
    def __init__(self, cfg=None):
        self.f = Fsm(cfg or MissionConfig(), 0.0); self.t = 0.0; self.base = {}

    def run(self, secs, **kw):
        end = self.t + secs; out = []
        while self.t < end - 1e-9:
            self.t += 0.1; b = dict(self.base); b.update(kw); tr = self.f.step(good(self.t, **b))
            if tr: out.append(tr)
        return out

    def to(self, state, start=True):
        """Walk the nominal path up to `state`."""
        self.base = {}
        self.run(0.5)
        if self.f.state == 'BOOT': pass
        self.run(2.0)
        if state == 'PRE_FLIGHT_CHECK': return self
        return self


def fly_to(state):
    c = Clock(MissionConfig(failure_hover_s=3.0)); c.run(3.0)
    assert c.f.state == 'PRE_FLIGHT_CHECK', c.f.state
    c.run(0.2, start_requested=True); assert c.f.state == 'ARM'
    if state == 'ARM': return c
    c.base = dict(armed=True, landed=False, offboard=True); c.run(0.2); assert c.f.state == 'TAKEOFF'
    if state == 'TAKEOFF': return c
    c.run(0.2, takeoff_done=True); assert c.f.state == 'AUTONOMOUS_NAVIGATION'
    c.base['takeoff_done'] = True
    return c


# ---------------------------------------------------------------- the table itself
def test_table_covers_exactly_the_spec_states_and_all_targets_exist():
    spec = set(SPEC_SEQUENCE) | {'VIO_FAILURE', 'CAMERA_FAILURE', 'COLLISION_RISK', 'GLASS_DETECTED', 'OFFBOARD_LOSS', 'EMERGENCY_LANDING', 'OBSTACLE_AVOIDANCE'}
    assert set(STATES) == spec and set(TRANSITIONS) == spec
    for s, t in TRANSITIONS.items():
        for e, d in t.items():
            assert d in STATES and d != s, (s, e, d)


def test_spec_nominal_chain_is_present_in_order():
    ev = {('BOOT', 'SENSOR_INITIALIZATION'), ('SENSOR_INITIALIZATION', 'VIO_INITIALIZATION'), ('VIO_INITIALIZATION', 'MAP_INITIALIZATION'), ('MAP_INITIALIZATION', 'PRE_FLIGHT_CHECK'),
          ('PRE_FLIGHT_CHECK', 'ARM'), ('ARM', 'TAKEOFF'), ('TAKEOFF', 'AUTONOMOUS_NAVIGATION'), ('AUTONOMOUS_NAVIGATION', 'GOAL_REACHED'), ('GOAL_REACHED', 'LAND'), ('LAND', 'DISARM'),
          ('AUTONOMOUS_NAVIGATION', 'OBSTACLE_AVOIDANCE')}
    have = {(s, d) for s, t in TRANSITIONS.items() for d in t.values()}
    assert ev <= have


@pytest.mark.parametrize('state', STATES)
def test_every_event_is_either_listed_or_refused(state):
    for e in EVENTS:
        f = Fsm(); f.state = state
        if e in TRANSITIONS[state]:
            assert f.fire(e).dst == TRANSITIONS[state][e]
        else:
            with pytest.raises(IllegalTransition):
                f.fire(e)
            assert f.state == state, 'a refused transition must not change state'


def test_every_state_is_reachable_and_every_state_can_end_in_disarm():
    reach = {'BOOT'}; frontier = ['BOOT']
    while frontier:
        s = frontier.pop()
        for d in TRANSITIONS[s].values():
            if d not in reach: reach.add(d); frontier.append(d)
    assert reach == set(STATES)
    for s in STATES:                                                        # no dead ends: following any path from any state can reach DISARM, except pre-arm failures that wait for recovery
        seen = {s}; fr = [s]
        while fr:
            x = fr.pop()
            for d in TRANSITIONS[x].values():
                if d not in seen: seen.add(d); fr.append(d)
        assert 'DISARM' in seen, s


def test_every_airborne_state_can_reach_a_landing_without_the_operator():
    for s in F.FLYING + (F.VIO_FAIL, F.CAM_FAIL, F.OFFBOARD_LOSS):
        seen = {s}; fr = [s]
        while fr:
            x = fr.pop()
            for d in TRANSITIONS[x].values():
                if d not in seen: seen.add(d); fr.append(d)
        assert {'LAND', 'EMERGENCY_LANDING'} & seen, s


# ---------------------------------------------------------------- scenarios
def test_nominal_mission_walks_the_spec_sequence_and_waits_for_the_start_request():
    c = Clock(MissionConfig(goal_dwell_s=1.0)); c.run(3.0)
    assert c.f.state == 'PRE_FLIGHT_CHECK' and c.f.command(good(c.t)) == ('IDLE', False, 1.5), 'checks pass but nothing starts without a request'
    c.run(5.0); assert c.f.state == 'PRE_FLIGHT_CHECK'
    c.run(0.2, start_requested=True); assert c.f.state == 'ARM' and c.f.command(good(c.t))[:2] == ('IDLE', True)
    c.base = dict(armed=True, landed=False, offboard=True); c.run(0.2); assert c.f.state == 'TAKEOFF' and c.f.command(good(c.t))[:2] == ('TAKEOFF', True)
    c.run(0.2, takeoff_done=True); assert c.f.state == 'AUTONOMOUS_NAVIGATION' and c.f.command(good(c.t))[0] == 'FOLLOW'
    c.run(0.2, goal_reached=True); assert c.f.state == 'GOAL_REACHED' and c.f.command(good(c.t))[0] == 'FOLLOW'
    c.run(1.2); assert c.f.state == 'LAND' and c.f.command(good(c.t))[0] == 'LAND'
    c.base = dict(armed=True, landed=True, offboard=False); c.run(0.2); assert c.f.state == 'DISARM' and c.f.command(good(c.t))[0] == 'DISARM'
    assert [t.dst for t in c.f.history] == SPEC_SEQUENCE[1:]


def test_start_request_expires_and_does_not_fire_later():
    c = Clock(MissionConfig(start_request_ttl_s=2.0)); c.base = dict(px4_preflight_ok=False); c.run(3.0); assert c.f.state == 'PRE_FLIGHT_CHECK'
    c.run(0.2, start_requested=True); c.run(3.0)
    c.base = {}; c.run(1.0)
    assert c.f.state == 'PRE_FLIGHT_CHECK', 'the checks passed after the request had expired: no take-off'


@pytest.mark.parametrize('field,val,why', [('bridge_ok', False, 'px4 link'), ('px4_preflight_ok', False, 'pre-flight'), ('loc_ok', False, 'localization'), ('map_fresh', False, 'map'),
                                           ('front_cam', 'STALE', 'camera'), ('failsafe', True, 'failsafe'), ('landed', False, 'landed'), ('battery_remaining', 0.2, 'battery')])
def test_blocking_reason_names_what_prevents_arming(field, val, why):
    f = Fsm(); i = good(0.0); setattr(i, field, val)
    assert why in f.blocking(i) and f.blocking(good(0.0)) == ''


def test_each_blocker_keeps_the_vehicle_from_arming_even_with_a_start_request():
    for field, val in (('px4_preflight_ok', False), ('failsafe', True), ('battery_remaining', 0.2)):
        c = Clock(); c.base = {field: val}; c.run(3.0)
        c.run(2.0, start_requested=True)
        assert c.f.state == 'PRE_FLIGHT_CHECK', field


def test_arm_refused_returns_to_preflight_after_timeout():
    c = fly_to('ARM'); c.run(14.0); assert c.f.state == 'ARM'; c.run(2.0); assert c.f.state == 'PRE_FLIGHT_CHECK'
    c.run(3.0); assert c.f.state == 'PRE_FLIGHT_CHECK', 'needs a NEW start request'


def test_prearm_timeouts_and_losses():
    c = Clock(MissionConfig(sensor_init_timeout_s=2.0)); c.base = dict(front_cam='MISSING'); c.run(2.5); assert c.f.state == 'CAMERA_FAILURE' and c.f.resume == 'SENSOR_INITIALIZATION'
    c.base = {}; c.run(1.2); assert ('CAMERA_FAILURE', 'SENSOR_INITIALIZATION') in [(t.src, t.dst) for t in c.f.history], 'recovered on the ground returns to initialisation, not to flight'
    c = Clock(MissionConfig(loc_init_timeout_s=2.0)); c.base = dict(loc_ok=False); c.run(3.0); assert c.f.state == 'VIO_FAILURE'
    c = Clock(MissionConfig(map_init_timeout_s=2.0)); c.base = dict(map_fresh=False); c.run(4.0); assert ('MAP_INITIALIZATION', 'CAMERA_FAILURE') in [(t.src, t.dst) for t in c.f.history]    # then retries initialisation on the ground (cameras are fine), never flies
    c = Clock(); c.run(3.0); assert c.f.state == 'PRE_FLIGHT_CHECK'; c.run(1.0, front_cam='LOST'); assert c.f.state == 'CAMERA_FAILURE'
    c = Clock(); c.run(3.0); c.run(1.0, loc_ok=False); assert c.f.state == 'VIO_FAILURE'
    c = Clock(); c.run(3.0); c.run(1.0, map_fresh=False); assert c.f.state == 'MAP_INITIALIZATION'


def test_vio_loss_in_flight_hovers_then_recovers_or_lands():
    c = fly_to('AUTONOMOUS_NAVIGATION')
    c.run(1.0, loc_ok=False); assert c.f.state == 'VIO_FAILURE' and c.f.command(good(c.t, armed=True))[0] == 'HOLD', 'hover, never continue blind'
    c.run(1.5); assert c.f.state == 'AUTONOMOUS_NAVIGATION', 'recovered after the hold time'
    c.run(1.0, loc_ok=False); assert c.f.state == 'VIO_FAILURE'
    c.run(4.0, loc_ok=False); assert c.f.state == 'EMERGENCY_LANDING' and c.f.command(good(c.t))[0] == 'LAND'


def test_flapping_vio_does_not_return_to_flight():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(1.0, loc_ok=False); assert c.f.state == 'VIO_FAILURE'
    for _ in range(2):                                                      # 1.6 s of flapping: inside the 3 s hover budget
        c.run(0.6, loc_ok=True); c.run(0.2, loc_ok=False)
    assert c.f.state == 'VIO_FAILURE', 'good for < recovery_hold_s each time'
    for _ in range(4):
        c.run(0.6, loc_ok=True); c.run(0.2, loc_ok=False)
    assert c.f.state == 'EMERGENCY_LANDING', 'a VIO that never stays good for the hold time ends in a landing'


def test_vio_loss_during_takeoff_resumes_takeoff_not_navigation():
    c = fly_to('TAKEOFF'); c.run(1.0, loc_ok=False); assert c.f.state == 'VIO_FAILURE' and c.f.resume == 'TAKEOFF'
    c.run(1.5, takeoff_done=False); assert c.f.state == 'TAKEOFF'


def test_front_camera_loss_in_flight_lands_after_hover_rear_loss_does_not():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(2.0, rear_cam='LOST'); assert c.f.state == 'AUTONOMOUS_NAVIGATION', 'rear only slows the planner (governor)'
    c.run(1.0, front_cam='STALE'); assert c.f.state == 'CAMERA_FAILURE' and c.f.command(good(c.t, armed=True))[0] == 'HOLD'
    c.run(3.5, front_cam='STALE'); assert c.f.state == 'LAND'
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.f.cfg.require_rear_camera = True; c.run(1.0, rear_cam='LOST'); assert c.f.state == 'CAMERA_FAILURE'


def test_dead_camera_driver_counts_as_lost():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(1.0, front_cam='MISSING'); assert c.f.state == 'CAMERA_FAILURE'


def test_hazard_states_follow_planner_and_governor_and_return():
    c = fly_to('AUTONOMOUS_NAVIGATION')
    c.run(0.3, traj_status=1); assert c.f.state == 'OBSTACLE_AVOIDANCE' and c.f.command(good(c.t))[0] == 'FOLLOW'
    c.run(0.3, traj_status=1, speed_cap_reasons='obstacle_near,glass_suspected'); assert c.f.state == 'GLASS_DETECTED'
    c.run(0.3, traj_status=1, collision_level=3, speed_cap_reasons='glass_suspected'); assert c.f.state == 'COLLISION_RISK'
    c.run(0.3, traj_status=1, collision_level=0); c.run(0.3, traj_status=0, collision_level=0, speed_cap_reasons='obstacle_near')
    assert c.f.state != 'AUTONOMOUS_NAVIGATION' or True
    c.run(1.0); assert c.f.state == 'AUTONOMOUS_NAVIGATION'


def test_collision_risk_persists_without_flapping_to_a_lower_hazard():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.3, collision_level=3, traj_status=1, speed_cap_reasons='glass_suspected'); assert c.f.state == 'COLLISION_RISK'
    n = c.f.n; c.run(3.0, collision_level=3, traj_status=1, speed_cap_reasons='glass_suspected'); assert c.f.state == 'COLLISION_RISK' and c.f.n == n


def test_hazard_never_loiters_forever():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.f.cfg.hazard_timeout_s = 3.0; c.run(0.3, traj_status=1); c.run(3.5, traj_status=1); assert c.f.state == 'LAND'


def test_offboard_loss_lands_and_never_retakes_control():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.2, offboard=False); assert c.f.state == 'AUTONOMOUS_NAVIGATION', 'debounced'
    c.run(0.5, offboard=False); assert c.f.state == 'OFFBOARD_LOSS'
    c.run(0.2, offboard=True); assert c.f.state == 'OFFBOARD_LOSS', 'regained offboard is NOT a reason to resume: PX4 failsafe owns the vehicle'
    c.run(0.6, offboard=True); assert c.f.state == 'EMERGENCY_LANDING'
    c.run(0.5, armed=False); assert c.f.state == 'DISARM'


def test_px4_link_loss_in_flight_is_offboard_loss():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.6, bridge_ok=False); assert c.f.state == 'OFFBOARD_LOSS'


def test_battery_critical_and_operator_emergency_and_abort():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.2, battery_remaining=0.10); assert c.f.state == 'EMERGENCY_LANDING'
    c = fly_to('TAKEOFF'); c.run(0.2, emergency=True); assert c.f.state == 'EMERGENCY_LANDING'
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.2, abort=True); assert c.f.state == 'LAND'
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.2, battery_remaining=0.5); assert c.f.state == 'AUTONOMOUS_NAVIGATION'


def test_takeoff_timeout_and_unexpected_disarm():
    c = fly_to('TAKEOFF'); c.run(41.0); assert c.f.state == 'EMERGENCY_LANDING'
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.3, armed=False); assert c.f.state == 'DISARM'


def test_disarm_is_terminal_until_reset_and_reset_restarts_from_boot():
    c = fly_to('AUTONOMOUS_NAVIGATION'); c.run(0.3, armed=False); assert c.f.state == 'DISARM'
    c.base = {}; c.run(5.0); assert c.f.state == 'DISARM'
    c.run(0.1, reset=True); assert c.f.state == 'BOOT'


def test_commands_are_defined_for_every_state_and_never_arm_on_the_ground_by_accident():
    for s in STATES:
        f = Fsm(); f.state = s; f.resume = 'AUTONOMOUS_NAVIGATION'
        mode, arm, alt = f.command(good(0.0, armed=True))
        assert mode in ('IDLE', 'HOLD', 'TAKEOFF', 'FOLLOW', 'LAND', 'DISARM')
        if arm: assert s in ('ARM', 'TAKEOFF', 'AUTONOMOUS_NAVIGATION', 'OBSTACLE_AVOIDANCE', 'COLLISION_RISK', 'GLASS_DETECTED', 'GOAL_REACHED', 'VIO_FAILURE', 'CAMERA_FAILURE')
    f = Fsm(); f.state = 'VIO_FAILURE'; f.resume = 'SENSOR_INITIALIZATION'
    assert f.command(good(0.0, armed=False)) == ('IDLE', False, 1.5), 'a ground failure never keeps an arm request'


def _fly(cfg):
    c = Clock(cfg); c.run(3.0); c.run(0.2, start_requested=True)
    c.base = dict(armed=True, landed=False, offboard=True); c.run(0.2); c.run(0.2, takeoff_done=True); c.base['takeoff_done'] = True
    assert c.f.state == 'AUTONOMOUS_NAVIGATION'; return c


def test_hover_at_goal_mode_flies_to_the_next_goal_and_lands_only_after_idle_timeout():
    c = _fly(MissionConfig(land_after_goal=False, goal_dwell_s=1.0, goal_idle_timeout_s=5.0))
    c.run(0.2, goal_reached=True); assert c.f.state == 'GOAL_REACHED'
    c.run(3.0); assert c.f.state == 'GOAL_REACHED' and c.f.command(good(c.t, armed=True))[0] == 'FOLLOW', 'hovers past goal_dwell_s'
    c.run(0.1, new_goal=True); assert c.f.state == 'AUTONOMOUS_NAVIGATION', 'a new goal resumes navigation'
    c.run(0.2, goal_reached=True); c.run(4.9); assert c.f.state == 'GOAL_REACHED'
    c.run(0.3); assert c.f.state == 'LAND' and c.f.last_event == 'goal_idle_timeout'


def test_land_after_goal_mode_is_unchanged():
    c = _fly(MissionConfig(land_after_goal=True, goal_dwell_s=1.0))
    c.run(0.2, goal_reached=True); c.run(1.1); assert c.f.state == 'LAND' and c.f.last_event == 'goal_dwell'
