"""Path smoothing and dynamically-limited speed profile (pure numpy, no ROS).

The global path is a geometric reference for the local planner (Level 10), but it must not ask for the impossible: speed is limited by the configured
horizontal/vertical speed limits (by direction), by the cornering speed v = sqrt(a_lat * R) where R is the largest fillet radius that fits at the corner
(so a corner sharper than the allowed turn radius is simply taken slowly), and by acceleration/deceleration limits (forward/backward pass).
All limits are configuration (config/navigation.yaml) and are PLACEHOLDERS until the propulsion data exists."""
from dataclasses import dataclass

import numpy as np


@dataclass
class Limits:
    max_horizontal_speed: float = 2.0      # [ASSUMED] placeholder until thrust-to-weight is measured
    max_vertical_speed: float = 1.0        # [ASSUMED]
    max_acceleration: float = 2.0          # [ASSUMED] m/s^2 (also used as the lateral acceleration limit)
    max_deceleration: float = 2.0          # [ASSUMED]
    min_corner_speed: float = 0.3          # floor so sharp corners are passed slowly instead of stopping
    min_turn_radius: float = 0.5           # [ASSUMED] smallest radius the vehicle is asked to fly; sharper corners are slowed to sqrt(a*R_fit)


def segment_free(grid, p, q, step=None):
    """True if the straight segment p->q stays in free (unblocked) cells; sampled every res/2."""
    p, q = np.asarray(p, float), np.asarray(q, float)
    L = float(np.linalg.norm(q - p))
    step = step or grid.res * 0.5
    n = max(int(np.ceil(L / step)), 1)
    pts = p[None, :] + (q - p)[None, :] * (np.arange(n + 1) / n)[:, None]
    idx = np.floor((pts - grid.origin) / grid.res).astype(int)
    if (idx < 0).any() or (idx >= np.array(grid.blocked.shape)).any():
        return False
    return not grid.blocked[idx[:, 0], idx[:, 1], idx[:, 2]].any()


def shortcut(grid, pts):
    """Greedy line-of-sight smoothing: from each anchor jump to the farthest visible waypoint."""
    pts = [np.asarray(p, float) for p in pts]
    if len(pts) <= 2:
        return pts
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not segment_free(grid, pts[i], pts[j]):
            j -= 1
        out.append(pts[j]); i = j
    return out


def corner_radii(pts):
    """Largest fillet radius that fits at each interior waypoint (inf for straight / end points): R = T / tan(theta/2), T = half the shorter adjacent segment."""
    n = len(pts); R = np.full(n, np.inf)
    for i in range(1, n - 1):
        a, b = pts[i] - pts[i - 1], pts[i + 1] - pts[i]
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        if la < 1e-9 or lb < 1e-9:
            continue
        cosang = float(np.clip(a @ b / (la * lb), -1, 1))
        theta = np.arccos(cosang)                       # deflection angle (0 = straight)
        if theta < 1e-3:
            continue
        T = 0.5 * min(la, lb)
        R[i] = T / np.tan(theta / 2.0)
    return R


def speed_limits(pts, lim: Limits):
    """Per-waypoint speed LIMIT (m/s): direction-dependent horizontal/vertical limits and cornering speed sqrt(a_lat*R_fit); no acceleration passes, no end conditions."""
    pts = [np.asarray(p, float) for p in pts]
    n = len(pts)
    seg = np.array([np.linalg.norm(pts[i + 1] - pts[i]) for i in range(n - 1)])
    vlim = np.full(n, np.inf)
    for i in range(n - 1):
        d = (pts[i + 1] - pts[i]) / max(seg[i], 1e-9)
        h, v = float(np.hypot(d[0], d[1])), abs(float(d[2]))
        lim_seg = min(lim.max_horizontal_speed / h if h > 1e-6 else np.inf, lim.max_vertical_speed / v if v > 1e-6 else np.inf)
        vlim[i] = min(vlim[i], lim_seg); vlim[i + 1] = min(vlim[i + 1], lim_seg)
    R = corner_radii(pts)
    for i in range(1, n - 1):
        if np.isfinite(R[i]):
            vlim[i] = min(vlim[i], max(np.sqrt(lim.max_acceleration * max(R[i], 1e-6)), lim.min_corner_speed))
    return vlim


def speed_profile(pts, lim: Limits, v_start=0.0, v_end=0.0):
    """Returns (speeds m/s at each waypoint, cumulative times s, segment lengths). Start/end speeds are given (default stop)."""
    pts = [np.asarray(p, float) for p in pts]
    n = len(pts)
    if n < 2:
        return np.zeros(n), np.zeros(n), np.zeros(0)
    seg = np.array([np.linalg.norm(pts[i + 1] - pts[i]) for i in range(n - 1)])
    vlim = np.full(n, np.inf)
    for i in range(n - 1):                                           # direction-dependent limit on each segment
        d = (pts[i + 1] - pts[i]) / max(seg[i], 1e-9)
        h, v = float(np.hypot(d[0], d[1])), abs(float(d[2]))
        lim_seg = min(lim.max_horizontal_speed / h if h > 1e-6 else np.inf, lim.max_vertical_speed / v if v > 1e-6 else np.inf)
        vlim[i] = min(vlim[i], lim_seg); vlim[i + 1] = min(vlim[i + 1], lim_seg)
    R = corner_radii(pts)
    for i in range(1, n - 1):
        if np.isfinite(R[i]):
            vlim[i] = min(vlim[i], max(np.sqrt(lim.max_acceleration * max(R[i], 1e-6)), lim.min_corner_speed))
    v = vlim.copy(); v[0] = min(v_start, vlim[0]); v[-1] = min(v_end, vlim[-1])
    for i in range(n - 1):                                           # forward: acceleration limit
        v[i + 1] = min(v[i + 1], np.sqrt(v[i] ** 2 + 2 * lim.max_acceleration * seg[i]))
    for i in range(n - 2, -1, -1):                                   # backward: deceleration limit (can always stop at the goal)
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * lim.max_deceleration * seg[i]))
    t = np.zeros(n)
    for i in range(n - 1):
        vm = 0.5 * (v[i] + v[i + 1])
        t[i + 1] = t[i] + seg[i] / max(vm, 1e-3)
    return v, t, seg
