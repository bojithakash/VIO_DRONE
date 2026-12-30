"""Mission state machine (pure python, no ROS). Every transition is listed in TRANSITIONS; `fire` refuses anything not listed; `step` derives events from the inputs.

Spec states: BOOT SENSOR_INITIALIZATION VIO_INITIALIZATION MAP_INITIALIZATION PRE_FLIGHT_CHECK ARM TAKEOFF AUTONOMOUS_NAVIGATION OBSTACLE_AVOIDANCE GOAL_REACHED LAND DISARM
plus VIO_FAILURE CAMERA_FAILURE COLLISION_RISK GLASS_DETECTED OFFBOARD_LOSS EMERGENCY_LANDING.

Design rules
  * Safety first: any loss of a required input in the air ends in a controlled hover and then a landing; nothing continues blind.
  * Failure states are left only after ALL required inputs have been good for `recovery_hold_s` (no flapping back into flight).
  * Hazard states (OBSTACLE_AVOIDANCE / COLLISION_RISK / GLASS_DETECTED) mirror what the planner/governor is doing; they never loiter longer than `hazard_timeout_s`.
  * PX4 owns flight-critical failsafes. OFFBOARD_LOSS does not try to re-take control from PX4; it lands (NAV_LAND is the same action PX4's own failsafe takes) and waits for disarm.
  * 'localization' is `loc_ok` from the node: VIO when mission.require_vio, otherwise PX4's own estimate (bring-up) - the node says which in MissionState.localization_source."""
from dataclasses import dataclass, field

BOOT, SENSOR_INIT, VIO_INIT, MAP_INIT, PREFLIGHT, ARM, TAKEOFF = ('BOOT', 'SENSOR_INITIALIZATION', 'VIO_INITIALIZATION', 'MAP_INITIALIZATION', 'PRE_FLIGHT_CHECK', 'ARM', 'TAKEOFF')
NAV, AVOID, GOAL, LAND, DISARM = 'AUTONOMOUS_NAVIGATION', 'OBSTACLE_AVOIDANCE', 'GOAL_REACHED', 'LAND', 'DISARM'
VIO_FAIL, CAM_FAIL, COLLISION, GLASS, OFFBOARD_LOSS, EMERGENCY = 'VIO_FAILURE', 'CAMERA_FAILURE', 'COLLISION_RISK', 'GLASS_DETECTED', 'OFFBOARD_LOSS', 'EMERGENCY_LANDING'
STATES = (BOOT, SENSOR_INIT, VIO_INIT, MAP_INIT, PREFLIGHT, ARM, TAKEOFF, NAV, AVOID, GOAL, LAND, DISARM, VIO_FAIL, CAM_FAIL, COLLISION, GLASS, OFFBOARD_LOSS, EMERGENCY)
HAZARDS = (AVOID, COLLISION, GLASS)
FLYING = (TAKEOFF, NAV, AVOID, COLLISION, GLASS, GOAL)                 # PX4 must be in OFFBOARD and armed
PREARM_STATES = (SENSOR_INIT, VIO_INIT, MAP_INIT, PREFLIGHT, ARM)


def _air_common(extra=None):
    """Transitions every flying state shares."""
    d = {'emergency': EMERGENCY, 'disarmed': DISARM, 'offboard_lost': OFFBOARD_LOSS, 'vio_lost': VIO_FAIL, 'camera_lost': CAM_FAIL, 'abort': LAND}
    d.update(extra or {})
    return d


def _hazard(me):
    d = _air_common({'goal_reached': GOAL, 'hazard_cleared': NAV, 'hazard_timeout': LAND})
    for ev, st in (('collision_risk', COLLISION), ('glass_detected', GLASS), ('obstacle_brake', AVOID)):
        if st != me:
            d[ev] = st
    return d


def _failure(sensor_state, ground_state):
    return {'recovered_takeoff': TAKEOFF, 'recovered_navigation': NAV, 'recovered_ground': ground_state, 'disarmed': DISARM, 'emergency': EMERGENCY, 'offboard_lost': OFFBOARD_LOSS}


TRANSITIONS = {
    BOOT: {'bridge_up': SENSOR_INIT},
    SENSOR_INIT: {'cameras_ok': VIO_INIT, 'sensor_timeout': CAM_FAIL},
    VIO_INIT: {'loc_ok': MAP_INIT, 'loc_timeout': VIO_FAIL, 'camera_lost': CAM_FAIL},
    MAP_INIT: {'map_ok': PREFLIGHT, 'map_timeout': CAM_FAIL, 'camera_lost': CAM_FAIL, 'vio_lost': VIO_FAIL},
    PREFLIGHT: {'start_ok': ARM, 'camera_lost': CAM_FAIL, 'vio_lost': VIO_FAIL, 'map_lost': MAP_INIT},
    ARM: {'armed': TAKEOFF, 'arm_timeout': PREFLIGHT, 'camera_lost': CAM_FAIL, 'vio_lost': VIO_FAIL},
    TAKEOFF: _air_common({'takeoff_done': NAV, 'takeoff_timeout': EMERGENCY}),
    NAV: _air_common({'goal_reached': GOAL, 'obstacle_brake': AVOID, 'collision_risk': COLLISION, 'glass_detected': GLASS}),
    AVOID: _hazard(AVOID), COLLISION: _hazard(COLLISION), GLASS: _hazard(GLASS),
    GOAL: _air_common({'goal_dwell': LAND, 'goal_idle_timeout': LAND, 'new_goal': NAV}),
    LAND: {'landed': DISARM, 'disarmed': DISARM},
    DISARM: {'reset': BOOT},
    VIO_FAIL: dict(_failure(VIO_FAIL, VIO_INIT), vio_failure_timeout=EMERGENCY),
    CAM_FAIL: dict(_failure(CAM_FAIL, SENSOR_INIT), camera_failure_timeout=LAND),
    OFFBOARD_LOSS: {'offboard_loss_dwell': EMERGENCY, 'disarmed': DISARM},
    EMERGENCY: {'disarmed': DISARM, 'landed': DISARM},
}
EVENTS = sorted({e for t in TRANSITIONS.values() for e in t})


class IllegalTransition(Exception):
    pass


@dataclass
class MissionConfig:
    require_vio: bool = False
    require_rear_camera: bool = False
    sensor_init_timeout_s: float = 60.0
    loc_init_timeout_s: float = 60.0
    map_init_timeout_s: float = 60.0
    arm_timeout_s: float = 15.0
    takeoff_timeout_s: float = 40.0
    goal_dwell_s: float = 2.0
    land_after_goal: bool = True          # False: hover at the goal and wait for the next goal; land after goal_idle_timeout_s without one
    goal_idle_timeout_s: float = 120.0
    failure_hover_s: float = 4.0
    recovery_hold_s: float = 1.0
    hazard_timeout_s: float = 30.0
    offboard_loss_dwell_s: float = 0.5
    offboard_loss_debounce_s: float = 0.3
    lost_debounce_s: float = 0.5
    hazard_clear_s: float = 0.5
    start_request_ttl_s: float = 10.0
    collision_level_for_state: int = 3
    battery_critical: float = 0.15
    glass_reason: str = 'glass_suspected'
    takeoff_altitude_m: float = 1.5
    hold_arm_until_start: bool = True


@dataclass
class Inputs:
    now: float
    bridge_ok: bool = False            # PX4 status + local position are fresh
    armed: bool = False
    landed: bool = True
    offboard: bool = False
    failsafe: bool = False
    px4_preflight_ok: bool = False
    loc_ok: bool = False
    front_cam: str = 'MISSING'         # OK DEGRADED STALE LOST RECOVERING STARTING MISSING (MISSING = no health message within the staleness window)
    rear_cam: str = 'MISSING'
    map_fresh: bool = False
    takeoff_done: bool = False
    traj_status: int = -1              # LocalTrajectory.status or -1
    speed_cap_reasons: str = ''
    collision_level: int = 0
    battery_remaining: float = -1.0
    goal_reached: bool = False
    new_goal: bool = False             # a new goal arrived this tick (operator)
    start_requested: bool = False
    abort: bool = False
    emergency: bool = False
    reset: bool = False


@dataclass
class Transition:
    t: float
    src: str
    event: str
    dst: str
    reason: str


def cam_usable(s):
    return s in ('OK', 'DEGRADED')


class Fsm:
    def __init__(self, cfg: MissionConfig = None, now=0.0):
        self.cfg = cfg or MissionConfig(); self.state = BOOT; self.prev = BOOT; self.entered = now; self.last_event = ''; self.last_reason = ''; self.n = 0
        self.resume = NAV; self._since = {}; self._start_t = None; self.history = []

    # ---- explicit transitions -------------------------------------------------------------------------------------------------------------------
    def fire(self, event, now=0.0, reason=''):
        dst = TRANSITIONS[self.state].get(event)
        if dst is None:
            raise IllegalTransition('%s --%s--> ?  (not in the transition table)' % (self.state, event))
        return self._go(event, dst, now, reason)

    def _go(self, event, dst, now, reason):
        if dst in (VIO_FAIL, CAM_FAIL) and self.state not in (VIO_FAIL, CAM_FAIL):
            self.resume = self.state if self.state in (TAKEOFF, VIO_INIT, SENSOR_INIT, MAP_INIT, PREFLIGHT, ARM) else NAV
        tr = Transition(now, self.state, event, dst, reason or event)
        self.prev, self.state, self.entered, self.last_event, self.last_reason = self.state, dst, now, event, tr.reason
        self.n += 1; self._since = {}; self._start_t = None; self.history.append(tr)
        return tr

    # ---- helpers --------------------------------------------------------------------------------------------------------------------------------
    def _hold(self, key, cond, now):
        """Seconds `cond` has been continuously true (0.0 when false)."""
        if not cond:
            self._since.pop(key, None); return 0.0
        self._since.setdefault(key, now); return now - self._since[key]

    def sensors_ok(self, i):
        return cam_usable(i.front_cam) and (cam_usable(i.rear_cam) or not self.cfg.require_rear_camera)

    def blocking(self, i):
        """What prevents ARM right now ('' = nothing). Order = importance."""
        if not i.bridge_ok: return 'px4 link (no fresh vehicle_status/local_position)'
        if i.armed: return 'already armed'
        if not i.landed: return 'vehicle not landed'
        if i.failsafe: return 'px4 failsafe active'
        if not i.px4_preflight_ok: return 'px4 pre-flight checks failing'
        if not i.loc_ok: return 'localization not ok'
        if not self.sensors_ok(i): return 'camera not usable (front=%s rear=%s)' % (i.front_cam, i.rear_cam)
        if not i.map_fresh: return 'map not fresh'
        if 0.0 <= i.battery_remaining < self.cfg.battery_critical * 2: return 'battery low (%.0f %%)' % (100 * i.battery_remaining)
        return ''

    def _airborne_events(self, i, now, st):
        c = self.cfg; ev = []
        if i.emergency or (0.0 <= i.battery_remaining < c.battery_critical): ev.append('emergency')
        if not i.armed: ev.append('disarmed')
        if self._hold('ob', (not i.offboard) or (not i.bridge_ok), now) >= c.offboard_loss_debounce_s: ev.append('offboard_lost')
        if self._hold('vio', not i.loc_ok, now) >= c.lost_debounce_s: ev.append('vio_lost')
        if self._hold('cam', not self.sensors_ok(i), now) >= c.lost_debounce_s: ev.append('camera_lost')
        if i.abort: ev.append('abort')
        return ev

    # ---- main -----------------------------------------------------------------------------------------------------------------------------------
    def derive(self, i: Inputs):
        c = self.cfg; now = i.now; s = self.state; el = now - self.entered; ev = []
        if i.reset and s == DISARM:
            return ['reset']
        if s == BOOT:
            if i.bridge_ok: ev.append('bridge_up')
        elif s == SENSOR_INIT:
            if self.sensors_ok(i) and i.bridge_ok: ev.append('cameras_ok')
            elif el >= c.sensor_init_timeout_s: ev.append('sensor_timeout')
        elif s in (VIO_INIT, MAP_INIT, PREFLIGHT, ARM):
            if self._hold('cam', not self.sensors_ok(i), now) >= c.lost_debounce_s: ev.append('camera_lost')
            if s != VIO_INIT and self._hold('vio', not i.loc_ok, now) >= c.lost_debounce_s: ev.append('vio_lost')
            if s == VIO_INIT:
                if i.loc_ok and self._hold('locgood', True, now) >= c.lost_debounce_s: ev.append('loc_ok')
                elif el >= c.loc_init_timeout_s: ev.append('loc_timeout')
            elif s == MAP_INIT:
                if i.map_fresh: ev.append('map_ok')
                elif el >= c.map_init_timeout_s: ev.append('map_timeout')
            elif s == PREFLIGHT:
                if self._hold('map', not i.map_fresh, now) >= c.lost_debounce_s: ev.append('map_lost')
                if i.start_requested and self._start_t is None: self._start_t = now
                if self._start_t is not None and now - self._start_t > c.start_request_ttl_s:
                    self._start_t = None                                   # a stale request must not fire later when the checks happen to pass
                if (self._start_t is not None or not c.hold_arm_until_start) and not self.blocking(i):
                    ev.append('start_ok')
            elif s == ARM:
                if i.armed and i.offboard: ev.append('armed')
                elif el >= c.arm_timeout_s: ev.append('arm_timeout')
        elif s in FLYING:
            ev += self._airborne_events(i, now, s)
            if s == TAKEOFF:
                if i.takeoff_done: ev.append('takeoff_done')
                elif el >= c.takeoff_timeout_s: ev.append('takeoff_timeout')
            else:
                if i.goal_reached and s != GOAL: ev.append('goal_reached')
                if s == GOAL:
                    if i.new_goal: ev.append('new_goal')
                    elif c.land_after_goal and el >= c.goal_dwell_s: ev.append('goal_dwell')
                    elif not c.land_after_goal and el >= c.goal_idle_timeout_s: ev.append('goal_idle_timeout')
                if s in (NAV,) + HAZARDS:
                    haz = None
                    if i.collision_level >= c.collision_level_for_state: haz = 'collision_risk'
                    elif c.glass_reason and c.glass_reason in i.speed_cap_reasons.split(','): haz = 'glass_detected'
                    elif i.traj_status in (1, 6): haz = 'obstacle_brake'
                    if haz: ev.append(haz)
                    if s in HAZARDS and self._hold('clear', haz is None, now) >= c.hazard_clear_s: ev.append('hazard_cleared')
                    if s in HAZARDS and el >= c.hazard_timeout_s: ev.append('hazard_timeout')
        elif s in (VIO_FAIL, CAM_FAIL):
            air = self.resume in (TAKEOFF, NAV)
            good = self.sensors_ok(i) and i.loc_ok and i.bridge_ok
            held = self._hold('recov', good, now)
            if air:
                if i.emergency or (0.0 <= i.battery_remaining < c.battery_critical): ev.append('emergency')
                if not i.armed: ev.append('disarmed')
                if self._hold('ob', (not i.offboard) or (not i.bridge_ok), now) >= c.offboard_loss_debounce_s: ev.append('offboard_lost')
                if held >= c.recovery_hold_s: ev.append('recovered_takeoff' if self.resume == TAKEOFF else 'recovered_navigation')
                elif el >= c.failure_hover_s: ev.append('vio_failure_timeout' if s == VIO_FAIL else 'camera_failure_timeout')
            elif held >= c.recovery_hold_s: ev.append('recovered_ground')
        elif s == OFFBOARD_LOSS:
            if not i.armed: ev.append('disarmed')
            elif el >= c.offboard_loss_dwell_s: ev.append('offboard_loss_dwell')
        elif s in (LAND, EMERGENCY):
            if not i.armed: ev.append('disarmed')
            elif i.landed: ev.append('landed')
        return ev

    def step(self, i: Inputs):
        """Derive events and fire the first one the table allows from the current state. Returns the Transition or None."""
        for e in self.derive(i):
            dst = TRANSITIONS[self.state].get(e)
            if dst is not None:
                return self._go(e, dst, i.now, e)
        return None

    # ---- what the vehicle should be doing in this state ----------------------------------------------------------------------------------------
    def command(self, i: Inputs):
        """(FlightCommand mode name, arm flag, takeoff altitude). Level-triggered: the bridge acts on the latest value."""
        s = self.state; a = self.cfg.takeoff_altitude_m
        if s in (BOOT, SENSOR_INIT, VIO_INIT, MAP_INIT, PREFLIGHT): return 'IDLE', False, a
        if s == ARM: return 'IDLE', True, a
        if s == TAKEOFF: return 'TAKEOFF', True, a
        if s in (NAV, AVOID, COLLISION, GLASS): return 'FOLLOW', True, a
        if s == GOAL: return 'FOLLOW', True, a          # [USER 2026-11-13] the local planner holds position ON the goal and may sidestep a moving object and return; a blind HOLD could do neither (stale trajectory => the bridge still brakes and holds)
        if s in (VIO_FAIL, CAM_FAIL): return ('HOLD', True, a) if self.resume in (TAKEOFF, NAV) and i.armed else ('IDLE', False, a)
        if s == OFFBOARD_LOSS: return 'HOLD', False, a
        if s in (LAND, EMERGENCY): return 'LAND', False, a
        if s == DISARM: return 'DISARM', False, a
        raise AssertionError(s)
