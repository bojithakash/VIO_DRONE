"""Local trajectory planner: vectorised MPPI over a double-integrator vehicle model (pure numpy, no ROS).

Vehicle model: the autopilot's inner loops (attitude/rate) are abstracted as a point mass commanded by acceleration, with limits on speed (horizontal/vertical),
acceleration norm, and yaw rate/acceleration. The model's accuracy is NOT validated on the real drone (no propulsion data): limits are [ASSUMED] placeholders and a
reaction/tracking time (`reaction_time_s`) is added to every stopping-distance computation.

Hard constraints on every sampled trajectory (infeasible samples get zero weight):
  1. body collision: distance to occupied surfaces (incl. prohibited glass) at every step >= footprint + margin + quantisation allowance;
  2. dynamic obstacles: predicted constant-velocity positions with growing uncertainty, separation >= vehicle radius + object radius + k*sigma(t);
  3. BRAKING-DISTANCE INVARIANT: from the state at every step, a straight full brake (after the reaction time) must stop clear of occupied surfaces (body radius) and
     must not run into UNKNOWN space (lead probe). No speed is ever selected that makes stopping before a known obstacle physically impossible.
The published trajectory is always a re-simulated verified-feasible rollout; if none exists a full-brake trajectory is published and flagged."""
from dataclasses import dataclass, field

import numpy as np

from .field import DistanceField
from .profile import Limits, speed_limits

try:
    from drone_three_fast import lib as _fast       # C++ versions of the hot loops, same results; None = the Python code below
except ImportError:
    _fast = None

EPS = 1e-9


@dataclass
class LocalConfig:
    dt: float = 0.08
    horizon_steps: int = 25                 # 2.0 s
    samples: int = 512
    iterations: int = 2
    lam_frac: float = 0.15                  # MPPI temperature as a fraction of the (median - best) cost spread of the feasible samples: keeps the update selective
    lam_min: float = 0.5                    # floor in cost units
    sigma_acc: float = 1.5                  # sampling noise on acceleration [m/s^2]
    pd_kp: float = 2.0                      # PD tracking candidate (stable nominal for the MPPI): position gain
    pd_kd: float = 2.6                      # velocity gain
    noise_alpha: float = 0.75               # temporal correlation of the noise (smooth sequences)
    footprint_radius_m: float = 0.387
    safety_margin_m: float = 0.05           # [ASSUMED] local margin (the global planner adds more)
    quantization_allowance_m: float = 0.1   # half a planning cell
    reaction_time_s: float = 0.25           # [ASSUMED] control latency + tracking lag added to every braking computation
    speed_margin: float = 0.15              # [ASSUMED] planned speed limit = cap - margin: the autopilot's tracking lag overshoots a speed command by about this much
    probe_unknown_m: float = 0.15           # a stop must end this far from unknown space (beyond the vehicle radius lead) = margin + quantisation allowance, so the local planner is never stricter than the global one
    soft_dist_m: float = 0.6                # soft obstacle cost range beyond the vehicle radius (narrow: a goal near an obstacle must stay reachable)
    w_cross: float = 6.0
    w_vel: float = 2.0
    w_lat: float = 3.0                      # lateral speed penalty (a stopped vehicle stays put)
    w_a0: float = 1.5                       # penalty on the change of the first commanded acceleration between cycles (calm hover under noisy state estimates)
    w_prog: float = 4.0
    w_obs: float = 10.0
    w_acc: float = 0.05
    w_jerk: float = 0.1
    w_dyn: float = 25.0
    dyn_sigma_k: float = 2.0
    goal_tolerance_m: float = 0.25
    evade_range_m: float = 1.0              # hovering / no route: step away when a moving object's predicted path comes within vehicle radius + object radius + this + k sigma (0 = off)
    goal_speed_m_s: float = 0.3             # GOAL_REACHED needs speed below this inside the tolerance
    evade_horizon_s: float = 2.0            # [2026-11-13] leave a hold only for what the object does in the next 2 s (was 3 s) ...
    evade_sigma_cap_m: float = 0.4          # ... and never inflate the keep-out distance by more than this for prediction uncertainty. Measured in two_rooms: k sigma(3 s) was ~1.8 m,
                                            # so a walker passing 2.5 m away (need 3.5 m) pushed the vehicle off its goal on every lap
    arrival_gain: float = 0.0               # [1/s] 0 = off. Reference speed near the goal <= arrival_floor + arrival_gain x distance-to-goal (slow, settle, do not overshoot or orbit)
    arrival_floor_m_s: float = 0.15
    max_yaw_rate: float = 2.5               # [ASSUMED] rad/s
    max_yaw_accel: float = 8.0              # [ASSUMED] rad/s^2
    yaw_policy: str = 'velocity'            # velocity (face the direction of travel; front camera leads) | path (face the route ahead at any speed) | hold
    yaw_lookahead_m: float = 1.0            # path policy: the nose points at the route point this far ahead
    yaw_align_deg: float = 30.0             # path policy: heading error above this -> brake and turn in place first, then fly forward
    yaw_resume_deg: float = None            # ... and keep turning until the error is below this (hysteresis; None = same as yaw_align_deg)
    yaw_min_speed: float = 0.5
    seed: int = 1
    fixed_altitude_m: float = None          # [USER 2026-11-10] set (e.g. 1.0): every rollout holds this height with a PD law; sampling and avoidance are horizontal only
    alt_kp: float = 2.0                     # vertical PD gains of the fixed-altitude law
    alt_kd: float = 2.6


@dataclass
class LocalResult:
    status: str = 'OK'
    reason: str = ''
    positions: np.ndarray = None            # (N+1,3)
    velocities: np.ndarray = None
    accelerations: np.ndarray = None        # (N,3)
    yaws: np.ndarray = None                 # (N+1,)
    feasible: int = 0
    samples: int = 0
    cost: float = 0.0
    min_clearance: float = float('inf')
    braking_distance: float = 0.0
    compute_ms: float = 0.0


class PathRef:
    """Arc-length parameterised global path with a dynamics-limited speed profile."""
    def __init__(self, waypoints, limits: Limits, v_start=0.0, arrival_gain=0.0, arrival_floor=0.15):
        self.arrival_gain, self.arrival_floor = float(arrival_gain), float(arrival_floor)
        self.W = np.asarray([np.asarray(w, float) for w in waypoints])
        self.A, self.B = self.W[:-1], self.W[1:]
        self.seg = np.linalg.norm(self.B - self.A, axis=1)
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg)])
        self.L = float(self.cum[-1])
        self.vlim = speed_limits(list(self.W), limits)                 # per-waypoint limit (direction + cornering)
        self.a_dec = limits.max_deceleration
        self.goal = self.W[-1]
        self.s_stop = np.inf                                           # arc length of the first point where the reference path is blocked (see set_stop_line)

    def project(self, X):
        """Nearest point on the polyline for points X (...,3) -> (cross-track distance, arc length s)."""
        sh = X.shape[:-1]; Xf = X.reshape(-1, 3)
        if _fast is not None:
            n = len(Xf); cr, s, tn = np.empty(n), np.empty(n), np.empty((n, 3)); C = lambda a: np.ascontiguousarray(a, np.float64)
            _fast.project(n, C(Xf), len(self.seg), C(self.A), C(self.B), C(self.seg), C(self.cum), cr, s, tn)
            self._tan = tn.reshape(sh + (3,)); return cr.reshape(sh), s.reshape(sh)
        d = self.B - self.A
        t = np.clip(np.einsum('qmk,mk->qm', Xf[:, None, :] - self.A[None], d) / np.maximum((d * d).sum(1), EPS)[None], 0.0, 1.0)
        C = self.A[None] + t[..., None] * d[None]
        d2 = ((Xf[:, None, :] - C) ** 2).sum(-1)
        j = np.argmin(d2, axis=1); idx = np.arange(len(Xf))
        self._tan = (d[j] / np.maximum(self.seg[j], EPS)[:, None]).reshape(sh + (3,))      # unit tangent of the nearest segment (for the velocity term)
        return np.sqrt(d2[idx, j]).reshape(sh), (self.cum[j] + t[idx, j] * self.seg[j]).reshape(sh)

    def point_at(self, s):
        """Point(s) on the polyline at arc length s (clipped to [0, L])."""
        s = np.clip(np.asarray(s, float), 0.0, self.L)
        j = np.clip(np.searchsorted(self.cum, s, side='right') - 1, 0, len(self.seg) - 1)
        t = (s - self.cum[j]) / np.maximum(self.seg[j], EPS)
        return self.A[j] + t[..., None] * (self.B[j] - self.A[j])

    def heading_ahead(self, X, look):
        """ENU yaw from each point X (...,3) to the route point `look` metres ahead of its projection; NaN where that point is closer than 0.15 m (at the goal)."""
        _, s = self.project(X)
        d = self.point_at(s + look)[..., :2] - np.asarray(X, float)[..., :2]
        return np.where(np.hypot(d[..., 0], d[..., 1]) > 0.15, np.arctan2(d[..., 1], d[..., 0]), np.nan)

    def v_ref(self, s, v_cap=np.inf):
        """Continuous reference speed at arc length s: the smallest of the cap and, for every waypoint ahead, the speed from which the vehicle can still brake to that
        waypoint's limit (sqrt(v_i^2 + 2 a_dec (s_i - s))); the goal is a waypoint with limit 0."""
        s = np.asarray(s, float)
        out = np.full(s.shape, v_cap)
        for si, vi in zip(self.cum, self.vlim):
            ahead = si >= s
            out = np.minimum(out, np.where(ahead, np.sqrt(vi * vi + 2.0 * self.a_dec * np.maximum(si - s, 0.0)), np.inf))
        out = np.minimum(out, np.sqrt(2.0 * self.a_dec * np.maximum(self.L - s, 0.0)))
        if self.arrival_gain > 0:
            out = np.minimum(out, self.arrival_floor + self.arrival_gain * np.maximum(self.L - s, 0.0))
        if np.isfinite(self.s_stop):                                  # the path is blocked ahead: speed ramps to zero at the stop line
            out = np.minimum(out, np.sqrt(2.0 * self.a_dec * np.maximum(self.s_stop - s, 0.0)))
        return out

    def points_at(self, s):
        s = np.clip(np.asarray(s, float), 0.0, self.L)
        j = np.clip(np.searchsorted(self.cum, s, side='right') - 1, 0, len(self.seg) - 1)
        t = (s - self.cum[j]) / np.maximum(self.seg[j], EPS)
        return self.A[j] + t[:, None] * (self.B[j] - self.A[j]), (self.B[j] - self.A[j]) / np.maximum(self.seg[j], EPS)[:, None]

    def set_stop_line(self, field, rc, lead, probe_unknown, s_from=0.0, step=0.1):
        """Find where the reference path stops being passable from the vehicle's point of view: an occupied surface within the body radius, or unknown space in front of the
        leading edge. Points before s_from (behind/at the vehicle) are ignored."""
        s = np.arange(max(s_from, 0.0), self.L + 1e-9, step)
        if len(s) == 0:
            self.s_stop = np.inf; return
        P, T = self.points_at(s)
        blocked = (field.d_occ(P) < rc) | (field.d_unk(P + T * lead) < probe_unknown)
        self.s_stop = float(s[np.argmax(blocked)]) if blocked.any() else np.inf


class LocalPlanner:
    def __init__(self, cfg: LocalConfig, limits: Limits):
        self.cfg, self.lim = cfg, limits
        self.rng = np.random.default_rng(cfg.seed)
        self.U = np.zeros((cfg.horizon_steps, 3))
        self.yaw_prev = 0.0
        self.a_prev = np.zeros(3)

    # ---------------------------------------------------------------- helpers
    def stop_distance(self, speed):
        return speed * speed / (2.0 * self.lim.max_deceleration) + speed * self.cfg.reaction_time_s

    def r_coll(self):
        c = self.cfg
        return c.footprint_radius_m + c.safety_margin_m + c.quantization_allowance_m

    def reset(self):
        self.U[:] = 0.0

    def _limit_vel(self, v, v_cap, v_prev=None):
        """Clip velocity: horizontal speed <= min(v_cap, max_horizontal), |vz| <= max_vertical. If v_prev is given the limit can only DROP at the deceleration limit
        (a vehicle that is already faster than a newly lowered cap brakes, it does not teleport to the cap)."""
        vh = np.hypot(v[..., 0], v[..., 1]); lim_h = np.full(vh.shape, min(v_cap, self.lim.max_horizontal_speed))
        lim_z = np.full(vh.shape, min(self.lim.max_vertical_speed, max(v_cap, 0.0)))
        if v_prev is not None:
            step = self.lim.max_deceleration * self.cfg.dt
            lim_h = np.maximum(lim_h, np.hypot(v_prev[..., 0], v_prev[..., 1]) - step)
            lim_z = np.maximum(lim_z, np.abs(v_prev[..., 2]) - step)
        sc = np.where(vh > lim_h, lim_h / np.maximum(vh, EPS), 1.0)
        out = v.copy(); out[..., 0] *= sc; out[..., 1] *= sc
        out[..., 2] = np.clip(out[..., 2], -lim_z, lim_z)
        return out

    def _clip_acc(self, a):
        n = np.linalg.norm(a, axis=-1, keepdims=True)
        m = self.lim.max_acceleration
        return a * np.where(n > m, m / np.maximum(n, EPS), 1.0)

    def rollout(self, p0, v0, U, v_cap):
        """U: (...,N,3) accelerations -> positions (...,N+1,3), velocities (...,N+1,3), applied accelerations (...,N,3)."""
        dt = self.cfg.dt; N = U.shape[-2]
        sh = U.shape[:-2]
        P = np.empty(sh + (N + 1, 3)); V = np.empty(sh + (N + 1, 3)); A = np.empty(sh + (N, 3))
        if _fast is not None:
            c, l = self.cfg, self.lim; q = np.array([dt, l.max_acceleration, l.max_deceleration, l.max_horizontal_speed, l.max_vertical_speed, v_cap,
                                                     np.nan if c.fixed_altitude_m is None else c.fixed_altitude_m, c.alt_kp, c.alt_kd], float)
            C = lambda a: np.ascontiguousarray(a, np.float64)
            _fast.rollout(int(np.prod(sh, dtype=int)), N, C(p0), C(v0), C(U), q, P, V, A); return P, V, A
        P[..., 0, :] = p0
        V[..., 0, :] = np.asarray(v0, float)
        a_lim = max(self.lim.max_acceleration, self.lim.max_deceleration)
        za = self.cfg.fixed_altitude_m
        for k in range(N):
            u = U[..., k, :]
            if za is not None:                                                           # fixed altitude: vertical command is a PD on the height error
                u = u.copy(); u[..., 2] = self.cfg.alt_kp * (za - P[..., k, 2]) - self.cfg.alt_kd * V[..., k, 2]
            a = self._clip_acc(u)
            vn = self._limit_vel(V[..., k, :] + a * dt, v_cap, v_prev=V[..., k, :])
            a_app = (vn - V[..., k, :]) / dt                                            # acceleration actually applied after the speed limit
            n = np.linalg.norm(a_app, axis=-1, keepdims=True)
            a_app = a_app * np.where(n > a_lim, a_lim / np.maximum(n, EPS), 1.0)        # never above the dynamic limits, whatever the cap does
            vn = V[..., k, :] + a_app * dt
            A[..., k, :] = a_app
            P[..., k + 1, :] = P[..., k, :] + V[..., k, :] * dt + 0.5 * A[..., k, :] * dt * dt
            V[..., k + 1, :] = vn
        return P, V, A

    # ------------------------------------------------------------ constraints
    def feasibility(self, field: DistanceField, P, V, dyn=None):
        """Boolean per trajectory (...,) and the per-step clearance beyond the vehicle radius (...,N+1). Index 0 (the current state) is included."""
        c = self.cfg; rc_nom = self.r_coll()
        d_occ = field.d_occ(P)                                                           # (...,N+1)
        # A vehicle that starts INSIDE the clearance margin (e.g. the global planner's start bubble) may leave it, but never get closer: threshold = min(rc, start clearance)
        rc = np.minimum(rc_nom, d_occ[..., :1] - 0.01)                                   # (...,1)
        bad = (d_occ[..., 1:] < rc).any(axis=-1)                                         # body collision at every future step
        sp = np.linalg.norm(V, axis=-1)
        u = V / np.maximum(sp[..., None], EPS)
        moving = sp > 0.05
        dstop = self.stop_distance(sp)
        S = P + u * dstop[..., None]                                                     # where a straight full brake ends
        M = P + u * (0.5 * dstop)[..., None]
        L = S + u * c.footprint_radius_m                                                 # leading edge of the body at the stop
        occ_stop = np.minimum(field.d_occ(S), field.d_occ(M))
        unk_lead = field.d_unk(L)
        bad_stop = moving & ((occ_stop < rc) | (unk_lead < c.probe_unknown_m))
        bad |= bad_stop[..., 1:].any(axis=-1)
        clear = np.minimum(d_occ, np.where(moving, occ_stop, d_occ)) - rc_nom
        if dyn is not None and len(dyn['pos']):
            t = np.arange(P.shape[-2]) * c.dt
            O = dyn['pos'][:, None, :] + dyn['vel'][:, None, :] * t[None, :, None]       # (J,N+1,3)
            sig = np.sqrt(dyn['pos_std'][:, None] ** 2 + (dyn['vel_std'][:, None] * t[None]) ** 2)
            # rc is per trajectory (...,1): lift it to (...,1,1) so it broadcasts against the obstacle axis -> need (...,J,N+1).
            # (A bare `rc + (J,N+1)` only worked for J == 1 and crashed the node with two tracked objects.)
            need = rc[..., None] - c.safety_margin_m + dyn['radius'][:, None] + c.dyn_sigma_k * sig  # (...,J,N+1)
            d = np.linalg.norm(P[..., None, :, :] - O, axis=-1)                          # (...,J,N+1)
            bad |= (d[..., 1:] < need[..., 1:]).any(axis=(-2, -1))
        return ~bad, clear

    # ------------------------------------------------------------------ cost
    def cost(self, field, ref: PathRef, P, V, A, U, v_cap, dyn=None):
        c = self.cfg; rc = self.r_coll(); N = A.shape[-2]
        X = P[..., 1:, :]
        cross, s = ref.project(X)
        vsp = (V[..., 1:, :] * ref._tan).sum(-1)                                          # speed ALONG the path (retreating must not look like cruising)
        vdes = ref.v_ref(s, v_cap)
        vperp2 = np.maximum((V[..., 1:, :] ** 2).sum(-1) - vsp ** 2, 0.0)
        J = (c.w_cross * cross ** 2 + c.w_vel * (vsp - vdes) ** 2 + c.w_lat * vperp2).sum(-1)
        J = J - c.w_prog * s[..., -1]
        sd = field.d_occ(X) - rc
        J = J + c.w_obs * (np.maximum(c.soft_dist_m - sd, 0.0) ** 2).sum(-1)
        J = J + c.w_acc * (A ** 2).sum((-1, -2)) + c.w_jerk * (np.diff(A, axis=-2) ** 2).sum((-1, -2)) + c.w_a0 * ((A[..., 0, :] - self.a_prev) ** 2).sum(-1)
        if dyn is not None and len(dyn['pos']):
            t = np.arange(1, N + 1) * c.dt
            O = dyn['pos'][:, None, :] + dyn['vel'][:, None, :] * t[None, :, None]
            d = np.linalg.norm(X[..., None, :, :] - O, axis=-1) - rc - dyn['radius'][:, None]
            J = J + c.w_dyn * (np.maximum(1.5 - d, 0.0) ** 2).sum((-1, -2))
        return J

    def pd_controls(self, p0, v0, ref, v_cap):
        """Deterministic PD candidate: track a point on the reference path a short way ahead at the reference speed (zero at the stop line / goal). Always a sensible,
        stable acceleration sequence for the MPPI to start from (without it, random samples alone give a restless hover)."""
        c = self.cfg; N = c.horizon_steps; dt = c.dt
        p = np.asarray(p0, float).copy(); v = np.asarray(v0, float).copy(); U = np.zeros((N, 3))
        _, s0 = ref.project(p[None]); s = float(s0[0]); s_end = min(ref.L, ref.s_stop)
        for k in range(N):
            vd = float(ref.v_ref(np.array([s]), v_cap)[0])
            s_t = min(s + max(0.4 * vd, 0.15), s_end)
            pt, tn = ref.points_at(np.array([s_t]))
            a = c.pd_kp * (pt[0] - p) + c.pd_kd * (tn[0] * vd - v)
            n = np.linalg.norm(a)
            if n > self.lim.max_acceleration:
                a = a * self.lim.max_acceleration / n
            U[k] = a
            v = v + a * dt; p = p + v * dt
            s = min(max(s + float(v @ tn[0]) * dt, 0.0), ref.L)
        return U

    def brake_controls(self, v0):
        """Full-brake acceleration sequence (decelerate along -v for the whole horizon)."""
        N = self.cfg.horizon_steps; v0 = np.asarray(v0, float); sp = np.linalg.norm(v0)
        U = np.zeros((N, 3))
        if sp > 1e-6:
            u = v0 / sp
            for k in range(N):
                U[k] = -u * min(self.lim.max_deceleration, max(sp - k * self.cfg.dt * self.lim.max_deceleration, 0.0) / self.cfg.dt)
        return U

    # ---------------------------------------------------------------- planning
    def _dyn_threat(self, p0, dyn, horizon_s=None):
        """True when a tracked moving object's constant-velocity prediction gets closer (horizontally) than vehicle radius + object radius + evade range + min(k sigma, cap)
        within `horizon_s` (default evade_horizon_s)."""
        c = self.cfg; horizon_s = c.evade_horizon_s if horizon_s is None else horizon_s
        if dyn is None or not len(dyn['pos']) or c.evade_range_m <= 0:
            return False
        if 'moving' in dyn:                                                            # only objects that really move justify leaving a hold point
            if not dyn['moving'].any():
                return False
            dyn = {k: v[dyn['moving']] for k, v in dyn.items()}
        t = np.arange(0.0, horizon_s + 1e-9, 0.2)
        O = dyn['pos'][:, None, :2] + dyn['vel'][:, None, :2] * t[None, :, None]                      # (J,T,2)
        sig = np.sqrt(dyn['pos_std'][:, None] ** 2 + (dyn['vel_std'][:, None] * t[None]) ** 2)
        need = self.r_coll() + dyn['radius'][:, None] + c.evade_range_m + np.minimum(c.dyn_sigma_k * sig, c.evade_sigma_cap_m)
        d = np.linalg.norm(O - np.asarray(p0, float)[None, None, :2], axis=-1)
        return bool((d < need).any())

    def evasion_target(self, field, p0, dyn, horizon_s=3.0):
        """Free point 1-2.2 m from p0 that maximises the smallest predicted distance to every moving object over the next `horizon_s`; None if no known-free point exists."""
        c = self.cfg; rc = self.r_coll() + 0.05
        if 'moving' in dyn and dyn['moving'].any():
            dyn = {k: v[dyn['moving']] for k, v in dyn.items()}
        t = np.arange(0.0, horizon_s + 1e-9, 0.2)
        O = dyn['pos'][:, None, :2] + dyn['vel'][:, None, :2] * t[None, :, None]
        best, bt = -np.inf, None
        for dist in (1.0, 1.6, 2.2):
            for th in np.linspace(0.0, 2 * np.pi, 16, endpoint=False):
                u = np.array([np.cos(th), np.sin(th), 0.0])
                line = np.asarray(p0, float)[None, :] + u[None, :] * np.arange(0.2, dist + 1e-9, 0.2)[:, None]
                if (field.d_occ(line) < rc).any():
                    continue                                                                # never through a known obstacle
                unk = bool((field.d_unk(line) < c.probe_unknown_m).any())                   # unseen space (the sides of the vehicle are often unseen): allowed, but known space is preferred
                T = line[-1]
                sep = (np.linalg.norm(O - T[None, None, :2], axis=-1) - dyn['radius'][:, None]).min()
                score = sep - 0.15 * dist - (1.0 if unk else 0.0)
                if score > best:
                    best, bt = score, T
        return bt

    def plan(self, field: DistanceField, ref: PathRef, p0, v0, yaw0, v_cap, dyn=None):
        import time
        t0 = time.perf_counter(); c = self.cfg; N = c.horizon_steps
        v_cap = max(min(v_cap, self.lim.max_horizontal_speed) - c.speed_margin, 0.0) if v_cap > 1e-6 else 0.0
        p0, v0 = np.asarray(p0, float), np.asarray(v0, float)
        res = LocalResult(samples=c.samples)
        evading = False
        if self._dyn_threat(p0, dyn) and v_cap > 1e-6 and (ref is None or np.linalg.norm(p0 - ref.goal) < c.goal_tolerance_m + 0.2):
            ev = self.evasion_target(field, p0, dyn)                                      # hovering at the goal (or no route) while a moving object closes in: step away, the real route resumes afterwards
            if ev is not None:
                ref = PathRef([p0, ev], self.lim, arrival_gain=c.arrival_gain, arrival_floor=c.arrival_floor_m_s)
                self._why = 'evading a moving object'; evading = True
            else:
                self._why = 'moving object close: no sidestep point free of obstacles'
        else:
            self._why = ''
        self._ref = ref                                                                   # yaw planning uses THIS call's route (None = hold)
        if ref is not None and np.linalg.norm(p0 - ref.goal) < c.goal_tolerance_m and np.linalg.norm(v0) < c.goal_speed_m_s:
            res.status, res.reason = 'GOAL_REACHED', 'within goal tolerance and slow'
            Ub = self.brake_controls(v0); P, V, A = self.rollout(p0, v0, Ub, 0.0)
            return self._finish(res, field, P, V, A, yaw0, t0, 0.0)
        if v_cap <= 1e-6 or ref is None:
            res.status = 'SENSOR_STOP' if ref is not None else 'NO_REFERENCE'
            res.reason = 'speed cap is zero: braking to a stop' if ref is not None else 'no global path: braking to a stop'
            Ub = self.brake_controls(v0); P, V, A = self.rollout(p0, v0, Ub, 0.0)
            return self._finish(res, field, P, V, A, yaw0, t0, 0.0)
        if c.yaw_policy == 'path' and not evading:                                        # front-first flight (never while sidestepping a moving object: move first): face the route before moving along it
            h = float(ref.heading_ahead(p0[None], c.yaw_lookahead_m)[0])
            err = abs((h - yaw0 + np.pi) % (2 * np.pi) - np.pi) if np.isfinite(h) else 0.0
            resume = np.radians(c.yaw_resume_deg if c.yaw_resume_deg is not None else c.yaw_align_deg)
            self._turning = err > (resume if getattr(self, '_turning', False) else np.radians(c.yaw_align_deg))   # hysteresis: no stop-go flapping at the threshold
            if self._turning:
                res.status, res.reason = 'OK', 'turning to face the route (heading error %.0f deg): braking, turning in place' % np.degrees(err)
                Ub = self.brake_controls(v0); P, V, A = self.rollout(p0, v0, Ub, 0.0)
                return self._finish(res, field, P, V, A, yaw0, t0, 0.0)
        _, s_cur = ref.project(p0[None]); ref.set_stop_line(field, self.r_coll(), c.footprint_radius_m, c.probe_unknown_m, s_from=float(s_cur[0]))
        if ref.arrival_gain > 0:                                                          # HARD arrival limit (the cost term alone let it pass the goal at 1.2 m/s): speed <= floor + gain x distance left
            v_cap = min(v_cap, ref.arrival_floor + ref.arrival_gain * max(ref.L - float(s_cur[0]), 0.0))
        U = self.U.copy()
        best = None
        cands = [U, self.pd_controls(p0, v0, ref, v_cap)]                              # warm start: the better of (shifted previous plan, PD candidate)
        P_, V_, A_ = self.rollout(p0, v0, np.stack(cands), v_cap); ok_, _ = self.feasibility(field, P_, V_, dyn); J_ = np.where(ok_, self.cost(field, ref, P_, V_, A_, np.stack(cands), v_cap, dyn), np.inf)
        if np.isfinite(J_).any():
            U = cands[int(np.argmin(J_))].copy(); best = (float(J_.min()), U.copy())
        for it in range(c.iterations):
            eps = self.rng.normal(0.0, c.sigma_acc, (c.samples, N, 3))
            for k in range(1, N):                                                       # correlate in time (smooth acceleration sequences)
                eps[:, k] = c.noise_alpha * eps[:, k - 1] + np.sqrt(1 - c.noise_alpha ** 2) * eps[:, k]
            eps[:, :, 2] *= 0.5                                                          # vertical noise smaller
            eps[0] = 0.0                                                                 # exact nominal
            Us = U[None] + eps
            Us[1] = self.brake_controls(v0)                                              # full-brake candidate (always in the set)
            eps[1] = Us[1] - U
            P, V, A = self.rollout(p0, v0, Us, v_cap)
            ok, clear = self.feasibility(field, P, V, dyn)
            J = self.cost(field, ref, P, V, A, Us, v_cap, dyn)
            Jf = np.where(ok, J, np.inf)
            res.feasible = int(ok.sum())
            if ok.any():
                i = int(np.argmin(Jf))
                if best is None or Jf[i] < best[0]:
                    best = (float(Jf[i]), Us[i].copy())
                lam = max(c.lam_min, c.lam_frac * float(np.median(J[ok]) - Jf[i]))
                w = np.exp(-(Jf - Jf[i]) / lam); w[~ok] = 0.0; w /= w.sum()
                U = U + (w[:, None, None] * eps).sum(0)
        # candidate = MPPI-averaged nominal; verified by re-simulation, else best feasible sample, else emergency brake
        for name, Uc in (('mppi', U), ('best', best[1] if best else None)):
            if Uc is None:
                continue
            P, V, A = self.rollout(p0, v0, Uc[None], v_cap); ok, clear = self.feasibility(field, P, V, dyn)
            if ok[0]:
                self.U = np.vstack([Uc[1:], Uc[-1:]]); self.a_prev = A[0, 0].copy()
                res.cost = float(self.cost(field, ref, P, V, A, Uc[None], v_cap, dyn)[0])
                return self._finish(res, field, P[0], V[0], A[0], yaw0, t0, v_cap, clear=clear[0])
        Ub = self.brake_controls(v0); P, V, A = self.rollout(p0, v0, Ub, 0.0)
        res.status, res.reason = 'BRAKING', 'no feasible tracking trajectory (obstacle/unknown within stopping distance or dynamic conflict): full brake'
        d0 = field.d_occ(p0[None])[0] - self.r_coll()
        if d0 < 0:
            res.status, res.reason = 'STATE_UNSAFE', 'vehicle is already closer to an obstacle than the allowed clearance: braking'
        self.U = np.zeros((N, 3)); self.a_prev = A[0].copy()
        return self._finish(res, field, P, V, A, yaw0, t0, 0.0)

    def _finish(self, res, field, P, V, A, yaw0, t0, v_cap, clear=None):
        import time
        c = self.cfg
        res.positions, res.velocities, res.accelerations = P, V, A
        if getattr(self, '_why', '') and not res.reason:
            res.reason = self._why
        res.yaws = self.plan_yaw(V, yaw0, P=P, ref=getattr(self, '_ref', None))
        if clear is None:
            ok, clear = self.feasibility(field, P[None], V[None], None); clear = clear[0]
        res.min_clearance = float(np.min(clear))
        res.braking_distance = float(self.stop_distance(np.linalg.norm(V[0])))
        res.compute_ms = (time.perf_counter() - t0) * 1e3
        return res

    def plan_yaw(self, V, yaw0, P=None, ref=None):
        """Yaw trajectory with yaw-rate and yaw-acceleration limits. velocity: face the direction of travel above yaw_min_speed, else hold.
        path: face the route point yaw_lookahead_m ahead at ANY speed (2026-11-10: at the slow 0.5 m/s cap the velocity policy never turned the nose,
        so the drone flew sideways/backwards); hold at the goal. hold: keep the current yaw."""
        c = self.cfg; n = V.shape[0]; y = np.empty(n); y[0] = yaw0; w = 0.0
        hp = ref.heading_ahead(P, c.yaw_lookahead_m) if (c.yaw_policy == 'path' and ref is not None and P is not None) else None
        for k in range(1, n):
            vh = V[k, :2]
            if hp is not None and np.isfinite(hp[k]):
                des = hp[k]
            elif c.yaw_policy == 'velocity' and np.hypot(*vh) > c.yaw_min_speed:
                des = np.arctan2(vh[1], vh[0])
            else:
                des = y[k - 1]
            err = (des - y[k - 1] + np.pi) % (2 * np.pi) - np.pi
            w_des = np.clip(err / c.dt, -c.max_yaw_rate, c.max_yaw_rate)
            dw = np.clip(w_des - w, -c.max_yaw_accel * c.dt, c.max_yaw_accel * c.dt)
            w += dw; y[k] = y[k - 1] + w * c.dt
        return y
