"""Ego velocity estimate and collision-risk assessment (pure numpy, no ROS).

Prediction model (documented stand-in until the local planner publishes its trajectory in Level 10): the drone keeps its current velocity,
each object keeps its estimated velocity; uncertainty grows as sigma(t)^2 = sigma_pos^2 + (sigma_vel * t)^2 (+ the drone's own growth).
risk probability = max over the horizon of Phi(-(d(t) - R) / sigma(t)), R = drone footprint radius + object radius (+ safety margin);
it is a heuristic overlap probability, NOT a calibrated one."""
import math
from dataclasses import dataclass

import numpy as np

NONE, LOW, MEDIUM, HIGH = 0, 1, 2, 3


class EgoVelocity:
    """Least-squares velocity from a short window of map-frame positions (replace by the VIO velocity when Level 4 provides it)."""
    def __init__(self, window_s=0.5, min_samples=4, min_span_s=0.25):
        self.w, self.n, self.span, self.buf = window_s, min_samples, min_span_s, []

    def add(self, t, pos):
        if self.buf and t <= self.buf[-1][0]:
            return
        self.buf.append((t, np.asarray(pos, float)))
        self.buf = [b for b in self.buf if t - b[0] <= self.w]

    def estimate(self):
        """(velocity(3,), valid)."""
        if len(self.buf) < self.n or self.buf[-1][0] - self.buf[0][0] < self.span:
            return np.zeros(3), False
        t = np.array([b[0] for b in self.buf]); t = t - t.mean()
        p = np.array([b[1] for b in self.buf])
        return (t[:, None] * (p - p.mean(0))).sum(0) / (t ** 2).sum(), True


@dataclass
class RiskConfig:
    horizon_s: float = 3.0
    step_s: float = 0.1
    safety_margin_m: float = 0.3         # [ASSUMED] added to the footprint radius
    ego_pos_sigma_m: float = 0.10        # [ASSUMED] localisation error (replace by VIO covariance, Level 4)
    ego_vel_sigma: float = 0.30          # [ASSUMED] velocity-tracking error of the drone [m/s]
    ttc_high_s: float = 1.5
    ttc_medium_s: float = 3.0
    p_high: float = 0.50
    p_medium: float = 0.20
    p_low: float = 0.05
    low_separation_m: float = 1.0        # nominal clearance below which LOW is reported even with small probability


def _phi(x):
    return 0.5 * (1.0 + np.vectorize(math.erf)(x / math.sqrt(2.0)))


def assess(ego_pos, ego_vel, ego_valid, objects, r_drone, cfg: RiskConfig):
    """objects: iterable of dicts {id, pos(3), vel(3), pos_std(3), vel_std(3), radius}. Returns a dict (see CollisionRisk.msg)."""
    t = np.arange(0.0, cfg.horizon_s + 1e-9, cfg.step_s)
    ego = np.asarray(ego_pos, float)[None, :] + np.asarray(ego_vel, float)[None, :] * t[:, None]
    best = dict(level=NONE, probability=0.0, ttc=math.inf, min_sep=math.inf, t_min=0.0, id=0, obj_at=None, ego_at=None, n=0, reason='')
    for o in objects:
        best['n'] += 1
        pos = np.asarray(o['pos'], float)[None, :] + np.asarray(o['vel'], float)[None, :] * t[:, None]
        d = np.linalg.norm(pos - ego, axis=1)
        R = r_drone + float(o['radius'])
        sp = float(np.max(o['pos_std'])); sv = float(np.max(o['vel_std']))
        sigma = np.sqrt(sp ** 2 + cfg.ego_pos_sigma_m ** 2 + ((sv + cfg.ego_vel_sigma) * t) ** 2)
        prob = _phi(-(d - R - cfg.safety_margin_m) / sigma)
        k = int(np.argmin(d - R))
        sep = float(d[k] - R)
        hit = np.flatnonzero(d < R + cfg.safety_margin_m)
        ttc = float(t[hit[0]]) if len(hit) else math.inf
        p = float(prob.max())
        if ttc <= cfg.ttc_high_s or (p >= cfg.p_high and float(t[int(np.argmax(prob))]) <= 2.0):
            lvl = HIGH
        elif ttc <= cfg.ttc_medium_s or p >= cfg.p_medium:
            lvl = MEDIUM
        elif p >= cfg.p_low or sep < cfg.low_separation_m:
            lvl = LOW
        else:
            lvl = NONE
        if (lvl, p) > (best['level'], best['probability']):
            best.update(level=lvl, probability=p, ttc=ttc, min_sep=sep, t_min=float(t[k]), id=int(o['id']),
                        obj_at=pos[k], ego_at=ego[k], reason='object %d: ttc %.1fs, clearance %.2fm, p=%.2f' % (o['id'], ttc, sep, p))
    if best['n'] and not ego_valid:
        best['reason'] += ' [ego velocity unknown: drone assumed stationary]'
    return best
