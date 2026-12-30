"""Offboard setpoint generator (pure numpy). Works in the MAP frame (ENU); the bridge converts to PX4 with align.FrameAlignment.

Modes: IDLE (hold here, lets PX4 accept OFFBOARD), HOLD (brake to a stop and hold), TAKEOFF (ramp up), FOLLOW (track the local trajectory), LAND/DISARM (no setpoint logic: IDLE-like hold).
Rules (Level 11 / spec rules 18 & 20):
  * FOLLOW samples the trajectory `lookahead_s` ahead of now (latency compensation). A trajectory that is stale, has an unusable status, has too few samples or is exhausted is NOT followed:
    the generator brakes to a stop and holds (fault_hold) and reports why. It never extrapolates.
  * Every setpoint passes an ENVELOPE CLAMP (speed, vertical speed, acceleration, lead distance of the position setpoint from the vehicle, yaw rate) even though the planner is already
    tighter: a corrupt or buggy trajectory cannot command an infeasible setpoint.
  * Non-finite inputs never reach the output (the generator refuses and the bridge holds)."""
import math
from dataclasses import dataclass, field

import numpy as np

IDLE, HOLD, TAKEOFF, FOLLOW, LAND, DISARM = range(6)
MODE_NAMES = {IDLE: 'IDLE', HOLD: 'HOLD', TAKEOFF: 'TAKEOFF', FOLLOW: 'FOLLOW', LAND: 'LAND', DISARM: 'DISARM'}
# LocalTrajectory statuses whose trajectories are safe to follow (they are verified-feasible rollouts or full-brake rollouts): OK, BRAKING, STATE_UNSAFE, GOAL_REACHED, SENSOR_STOP
USABLE_STATUSES = frozenset({0, 1, 6, 7, 8})


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class ControlConfig:
    lookahead_s: float = 0.10
    takeoff_climb_rate_m_s: float = 0.6
    takeoff_tolerance_m: float = 0.15
    trajectory_max_age_s: float = 0.3
    max_horizontal_speed: float = 2.0
    max_vertical_speed: float = 1.0
    max_acceleration: float = 2.5
    max_yaw_rate: float = 2.5
    max_lead_m: float = 1.5
    brake_deceleration: float = 2.0
    max_dt_s: float = 0.2
    acc_ff_gain: float = 1.0        # share of the trajectory's acceleration sent as feed-forward (PX4 still tracks position + velocity exactly)
    acc_ff_tau_s: float = 0.0       # low-pass time constant of the feed-forward (0 = off)
    max_jerk: float = None          # [m/s^3] limit on how fast the feed-forward may change between setpoints (None = off)
                                    # Why (2026-11-10 flight log): the MPPI's first acceleration changes ~1.2 m/s^2 RMS between cycles; sent raw it made
                                    # PX4 pitch back and forth (0.375 rad/s RMS at 0.3-5 Hz, pitch std 4 deg at <= 0.5 m/s). Rate-loop ringing was low (0.024).
    min_hold_z_m: float = None      # map z floor for every brake-and-hold point (airborne HOLD / FOLLOW fault). None = no floor.
                                    # Why: a hold latched at a dip below the planner's flight band was a permanent deadlock (2026-11-10 SITL):
                                    # the planner refuses starts below the band, so no trajectory ever came and the hold kept the drone low.


@dataclass
class Vehicle:
    pos: np.ndarray
    vel: np.ndarray
    yaw: float

    def finite(self):
        return bool(np.all(np.isfinite(self.pos)) and np.all(np.isfinite(self.vel)) and math.isfinite(self.yaw))


@dataclass
class Trajectory:
    stamp: float                    # seconds, same clock as `now`
    dt: float
    pos: np.ndarray                 # (N, 3)
    vel: np.ndarray                 # (N, 3)
    acc: np.ndarray                 # (N-1, 3)
    yaw: np.ndarray                 # (N,)
    status: int = 0


@dataclass
class Setpoint:
    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    yaw: float
    yawspeed: float
    mode: str = 'IDLE'              # effective behaviour after fault fallbacks: IDLE HOLD TAKEOFF FOLLOW (fault_hold reported separately)
    fault: str = ''                 # '' or why FOLLOW fell back to brake-and-hold
    clamped: list = field(default_factory=list)
    takeoff_done: bool = False


def sample_trajectory(tr: Trajectory, t_rel: float):
    """Linear interpolation of position/velocity, step acceleration, wrap-safe yaw. Returns None when t_rel is beyond the horizon (never extrapolated)."""
    n = len(tr.pos)
    x = t_rel / tr.dt
    if x < 0:
        x = 0.0
    if x > n - 1:
        return None
    i = min(int(math.floor(x)), n - 2); f = x - i
    p = tr.pos[i] * (1 - f) + tr.pos[i + 1] * f; v = tr.vel[i] * (1 - f) + tr.vel[i + 1] * f
    a = tr.acc[min(i, len(tr.acc) - 1)] if len(tr.acc) else np.zeros(3)
    yw = wrap(tr.yaw[i] + f * wrap(tr.yaw[i + 1] - tr.yaw[i]))
    return p, v, a, yw


def validate_trajectory(tr: Trajectory):
    """Reason string if the trajectory must not be followed, else ''."""
    if tr.status not in USABLE_STATUSES:
        return 'trajectory status %d is not followable' % tr.status
    if len(tr.pos) < 2 or tr.dt <= 0 or len(tr.vel) != len(tr.pos) or len(tr.yaw) != len(tr.pos):
        return 'malformed trajectory'
    if not (np.all(np.isfinite(tr.pos)) and np.all(np.isfinite(tr.vel)) and np.all(np.isfinite(tr.acc)) and np.all(np.isfinite(tr.yaw))):
        return 'non-finite trajectory'
    return ''


class SetpointGenerator:
    def __init__(self, cfg: ControlConfig = None):
        self.cfg = cfg or ControlConfig()
        self.mode = IDLE; self._hold = None; self._hold_yaw = None; self._yaw_cmd = None; self._t_prev = None
        self._tk = None; self.takeoff_done = False; self._acc_prev = None; self._t_acc = None

    # ---- commands -------------------------------------------------------------------------------------------------------------------------------
    def set_mode(self, mode, now, veh: Vehicle, takeoff_altitude_m=1.5):
        if mode == self.mode and mode != TAKEOFF:
            return
        if mode == self.mode == TAKEOFF:
            return
        self.mode = mode; self._hold = None; self._hold_yaw = None; self.takeoff_done = False; self._tk = None
        if mode == TAKEOFF:
            self._tk = dict(t0=now, xy=veh.pos[:2].copy(), z0=float(veh.pos[2]), target=float(veh.pos[2]) + float(takeoff_altitude_m), yaw=float(veh.yaw))

    # ---- helpers --------------------------------------------------------------------------------------------------------------------------------
    def _brake_point(self, veh: Vehicle):
        sp = float(np.linalg.norm(veh.vel))
        p = veh.pos + veh.vel * (sp / (2.0 * max(self.cfg.brake_deceleration, 1e-3))) if sp > 1e-3 else veh.pos.copy()
        if self.cfg.min_hold_z_m is not None and p[2] < self.cfg.min_hold_z_m:
            p = p.copy(); p[2] = self.cfg.min_hold_z_m           # climb back to a safe hold height (vertical only; the climb rate is clamped like any setpoint)
        return p

    def _clamp(self, veh, pos, vel, acc):
        c = self.cfg; flags = []
        vh = float(np.hypot(vel[0], vel[1]))
        if vh > c.max_horizontal_speed:
            vel = vel.copy(); vel[:2] *= c.max_horizontal_speed / vh; flags.append('horizontal_speed')
        if abs(vel[2]) > c.max_vertical_speed:
            vel = vel.copy(); vel[2] = math.copysign(c.max_vertical_speed, vel[2]); flags.append('vertical_speed')
        an = float(np.linalg.norm(acc))
        if an > c.max_acceleration:
            acc = acc * (c.max_acceleration / an); flags.append('acceleration')
        d = pos - veh.pos; dn = float(np.linalg.norm(d))
        if dn > c.max_lead_m:
            pos = veh.pos + d * (c.max_lead_m / dn); flags.append('lead_distance')
        return pos, vel, acc, flags

    def _smooth_acc(self, now, acc):
        """Feed-forward smoothing: gain, first-order low-pass, jerk limit. Non-finite input resets to zero (never propagated)."""
        c = self.cfg
        if not np.all(np.isfinite(acc)):
            acc = np.zeros(3)
        target = acc * c.acc_ff_gain
        prev, tp = self._acc_prev, self._t_acc
        dt = 0.0 if tp is None else min(max(now - tp, 0.0), c.max_dt_s)
        out = target
        if prev is not None:
            if c.acc_ff_tau_s > 0:
                out = prev + (target - prev) * min(1.0, dt / c.acc_ff_tau_s)
            if c.max_jerk is not None:
                d = out - prev; n = float(np.linalg.norm(d)); lim = c.max_jerk * dt
                if n > lim:
                    out = prev + d * (lim / n)
        self._acc_prev, self._t_acc = out.copy(), now
        return out

    def _yaw(self, now, veh, target):
        c = self.cfg
        dt = 0.0 if self._t_prev is None else min(max(now - self._t_prev, 0.0), c.max_dt_s)
        if self._yaw_cmd is None:
            self._yaw_cmd = veh.yaw
        err = wrap(target - self._yaw_cmd); step = c.max_yaw_rate * dt
        d = max(-step, min(step, err)) if dt > 0 else 0.0
        self._yaw_cmd = wrap(self._yaw_cmd + d)
        return self._yaw_cmd, (d / dt if dt > 0 else 0.0)

    # ---- main -----------------------------------------------------------------------------------------------------------------------------------
    def update(self, now, veh: Vehicle, traj: Trajectory = None):
        """Returns a Setpoint or None when the vehicle state is not finite (the caller must hold/report; no setpoint is invented)."""
        if not veh.finite():
            return None
        c = self.cfg; zero = np.zeros(3); fault = ''; mode_eff = MODE_NAMES.get(self.mode, 'IDLE'); target_yaw = veh.yaw
        if self.mode == TAKEOFF and self._tk is not None:
            tk = self._tk; z = min(tk['z0'] + c.takeoff_climb_rate_m_s * max(now - tk['t0'], 0.0), tk['target'])
            climbing = z < tk['target'] - 1e-9
            pos = np.array([tk['xy'][0], tk['xy'][1], z]); vel = np.array([0.0, 0.0, c.takeoff_climb_rate_m_s if climbing else 0.0]); acc = zero; target_yaw = tk['yaw']
            if not climbing and abs(veh.pos[2] - tk['target']) < c.takeoff_tolerance_m and abs(veh.vel[2]) < 0.3:
                self.takeoff_done = True
        elif self.mode == FOLLOW:
            if traj is not None:
                fault = validate_trajectory(traj)
                age = now - traj.stamp
                if not fault and age > c.trajectory_max_age_s:
                    fault = 'trajectory stale (%.2f s)' % age
                if not fault and age < -0.1:
                    fault = 'trajectory stamped in the future (%.2f s)' % age
            else:
                fault = 'no trajectory'
            s = None
            if not fault:
                s = sample_trajectory(traj, max(now - traj.stamp, 0.0) + c.lookahead_s)
                if s is None:
                    fault = 'trajectory horizon exhausted'
            if fault:
                if self._hold is None:
                    self._hold = self._brake_point(veh); self._hold_yaw = veh.yaw
                pos, vel, acc, target_yaw = self._hold, zero, zero, self._hold_yaw
            else:
                self._hold = None; pos, vel, acc, target_yaw = s[0], s[1], s[2], s[3]
        elif self.mode in (HOLD,):
            if self._hold is None:
                self._hold = self._brake_point(veh); self._hold_yaw = veh.yaw
            pos, vel, acc, target_yaw = self._hold, zero, zero, self._hold_yaw
        else:                                                           # IDLE / LAND / DISARM: stay where we are
            pos, vel, acc, target_yaw = veh.pos.copy(), zero, zero, veh.yaw
        acc = self._smooth_acc(now, np.asarray(acc, float))
        pos, vel, acc, flags = self._clamp(veh, np.asarray(pos, float), np.asarray(vel, float), np.asarray(acc, float))
        yaw, yawspeed = self._yaw(now, veh, target_yaw); self._t_prev = now
        return Setpoint(pos=pos, vel=vel, acc=acc, yaw=yaw, yawspeed=yawspeed, mode=mode_eff, fault=fault, clamped=flags, takeoff_done=self.takeoff_done)
