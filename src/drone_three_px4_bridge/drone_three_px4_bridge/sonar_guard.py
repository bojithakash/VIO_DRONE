"""Sonar stop guard (pure python): front/rear MB1242 ranges + the vehicle's own velocity -> 'stop' reason or ''.

Purpose (user, 2026-11-27): the ultrasonic sensors exist to stop the drone before it hits glass. Glass is the case depth cameras can miss, so this guard
is deliberately INDEPENDENT of VIO, the map, the planner and glass detection: it needs only the sonar topics and PX4's own velocity.

Rules
  * A valid echo at range r is an obstacle, whatever it is (glass, wall, person). No classification is needed to stop.
  * Moving TOWARD a sensor at closing speed v: trip when  r < nose + margin + v*reaction + v^2 / (2*decel).
    `nose` = how far the airframe (propeller tips) extends past the sensor along the beam, so the margin is measured from the propellers, not the sensor.
  * Closer than the sensor's minimum range (-inf) = obstacle at 0 m, trip while moving toward it, never 'free'.
  * With `speed_terms: false` the trip distance is just nose + margin (the user's '25 cm clear of the propellers'); with `latch: false` nothing stays blocked.
    Both are trade-offs: a fixed distance cannot stop a fast approach (about 0.4 m needed at 0.7 m/s), so the planner is expected to route around the sonar
    obstacle (sonar_glass_node injects it into the map) and the guard is only the last brake.
  * LATCHED (default config of the class): once tripped, the side stays blocked until r > release distance (trip distance at zero speed + hysteresis). Without the latch the drone
    would brake, the planner would push forward again and it would creep into the glass in small steps. While latched the bridge holds position.
  * No echo (+inf) is not a trip (the sensor reaches only 7.65 m and soft/angled targets give no echo), but it is also NEVER treated as proof of free space here.
  * Stale or NaN readings while moving toward that side faster than `blind_speed` trip with a reason (uncertainty is not free).  `require_sensors` false
    disables only this blindness check, never the range check, and the node logs it loudly.
Directions: front = +x of the body (map-frame velocity projected on the heading), rear = -x."""
import math
from dataclasses import dataclass


@dataclass
class GuardConfig:
    nose_extent_m: float = 0.18         # airframe extent past the sonar along the beam [derived: front prop tip x 0.311 m - sonar x 0.135 m]
    margin_m: float = 0.30              # clear distance wanted between the propeller tips and the obstacle after braking
    reaction_s: float = 0.25            # control latency + tracking lag (same value as navigation.yaml reaction_time_s)
    decel_m_s2: float = 1.0             # braking the autopilot can really do (measured 1.1-1.5 in SITL); conservative
    hysteresis_m: float = 0.30          # release distance = zero-speed trip distance + this
    min_closing_m_s: float = 0.05       # slower than this is not 'moving toward'
    stale_s: float = 0.30               # a reading older than this is unknown
    blind_speed_m_s: float = 0.30       # moving toward a side with no valid sensor data faster than this trips
    require_sensors: bool = True
    speed_terms: bool = True            # False = trip at the fixed nose + margin distance only (no speed-dependent braking distance): reroute-late, no early hesitation
    latch: bool = True                  # False = trip only while closing; nothing stays blocked, the planner (which also sees the sonar obstacle in the map) routes around


FRONT, REAR = 'front', 'rear'
SIGN = {FRONT: 1.0, REAR: -1.0}


@dataclass
class Reading:
    stamp: float = -1e9
    range_m: float = math.nan           # REP-117: +inf no echo, -inf closer than min, nan fault
    valid: bool = False


class SonarGuard:
    def __init__(self, cfg: GuardConfig):
        self.c = cfg
        self.latched = {FRONT: False, REAR: False}
        self.reasons = {FRONT: '', REAR: ''}

    def trip_distance(self, closing):
        c = self.c
        v = max(closing, 0.0) if c.speed_terms else 0.0
        return c.nose_extent_m + c.margin_m + v * c.reaction_s + v * v / (2.0 * c.decel_m_s2)

    def _side(self, side, rd: Reading, now, closing):
        c = self.c
        age = now - rd.stamp
        stale = age > c.stale_s
        r = rd.range_m
        toward = closing > c.min_closing_m_s
        if stale or math.isnan(r):
            self.latched[side] = False                       # unknown is handled by the blindness rule, not by a stale latch
            if c.require_sensors and closing > c.blind_speed_m_s:
                return '%s sonar %s while moving toward it at %.2f m/s' % (side, 'stale (%.1f s)' % age if stale else 'fault', closing)
            return ''
        if r == -math.inf:                                    # closer than the sensor's minimum range
            self.latched[side] = c.latch
            return '%s sonar: obstacle closer than the minimum range' % side
        release = self.trip_distance(0.0) + c.hysteresis_m
        if self.latched[side]:
            if r > release:                                   # (+inf = no echo also releases: the obstacle is gone or no longer reflects)
                self.latched[side] = False
            else:
                return '%s sonar latched: obstacle at %.2f m (release above %.2f m)' % (side, r, release)
        if math.isinf(r):
            return ''
        if toward and r < self.trip_distance(closing):
            self.latched[side] = c.latch
            return '%s sonar STOP: obstacle at %.2f m, closing %.2f m/s, needs %.2f m' % (side, r, closing, self.trip_distance(closing))
        return ''

    def update(self, now, front: Reading, rear: Reading, v_forward):
        """v_forward = vehicle speed along its heading, positive forward [m/s]. Returns '' or a stop reason."""
        out = []
        for side, rd in ((FRONT, front), (REAR, rear)):
            why = self._side(side, rd, now, SIGN[side] * v_forward)
            self.reasons[side] = why
            if why:
                out.append(why)
        return '; '.join(out)
