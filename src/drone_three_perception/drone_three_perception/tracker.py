"""Clustering + multi-object constant-velocity Kalman tracker (pure numpy/scipy, no ROS). Map frame, metres, seconds.

Design points (Level 7):
* One scan never decides danger: an object needs `confirm_hits` associated measurements over at least `confirm_age_s` before it is CONFIRMED,
  and it is called MOVING only when its estimated speed exceeds `v_moving` AND the velocity uncertainty is small enough.
* Measurements come from two cameras at different stamps; each scan updates the filter at its own time. A track is dropped by TIME since it was
  last seen (not by missed scans), because a camera that cannot see an object is not evidence that the object is gone.
* Uncertainty is carried: Kalman covariance (position and velocity) grows while coasting and is what the risk module uses."""
from dataclasses import dataclass, field

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

TENTATIVE, CONFIRMED = 0, 1


def cluster_points(pts, radius, min_points):
    """Euclidean clustering by single linkage at `radius`. Returns a list of index arrays (clusters smaller than min_points dropped)."""
    n = len(pts)
    if n == 0:
        return []
    pairs = cKDTree(pts).query_pairs(radius, output_type='ndarray')
    if len(pairs):
        g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
        _, lab = connected_components(g, directed=False)
    else:
        lab = np.arange(n)
    order = np.argsort(lab, kind='stable')
    cuts = np.flatnonzero(np.diff(lab[order])) + 1
    return [c for c in np.split(order, cuts) if len(c) >= min_points]


@dataclass
class TrackerConfig:
    gate_m: float = 0.8                  # association gate around the predicted position (+ velocity-uncertainty term)
    meas_sigma_m: float = 0.15           # centroid noise of a partial view of an extended object
    accel_sigma: float = 2.0             # process noise: unmodelled acceleration [m/s^2]  [ASSUMED] walking person / agile drone
    init_vel_sigma: float = 1.5          # unknown initial velocity [m/s]
    confirm_hits: int = 4
    confirm_age_s: float = 0.4
    v_moving: float = 0.30               # [ASSUMED] below this a confirmed track is "present but not moving"
    v_std_max: float = 0.40              # velocity std required to call it moving
    max_coast_confirmed_s: float = 1.5
    max_coast_tentative_s: float = 0.5
    max_tracks: int = 30
    evidence_timeout_s: float = 3.0      # a track is dropped when its last motion evidence (or, with none, its birth) is older than this: static clutter dies
    min_track_evidence: int = 2          # evidence-bearing updates required before a track may be called MOVING


@dataclass
class Track:
    id: int
    t_first: float
    t_last: float
    t_update: float
    x: np.ndarray
    P: np.ndarray
    radius: float
    hits: int = 1
    state: int = TENTATIVE
    t_evidence: float = -1e18
    ev_hits: int = 0

    @property
    def pos(self): return self.x[:3]
    @property
    def vel(self): return self.x[3:]
    @property
    def speed(self): return float(np.linalg.norm(self.x[3:]))
    def pos_std(self): return np.sqrt(np.maximum(np.diag(self.P)[:3], 0))
    def vel_std(self): return np.sqrt(np.maximum(np.diag(self.P)[3:], 0))


class MultiObjectTracker:
    def __init__(self, cfg: TrackerConfig = None):
        self.cfg = cfg or TrackerConfig()
        self.tracks = []
        self._next = 1

    # --- filter pieces ---
    def _predict(self, tr: Track, t):
        dt = t - tr.t_update
        if dt <= 0:
            return
        c = self.cfg
        F = np.eye(6); F[:3, 3:] = np.eye(3) * dt
        q = c.accel_sigma ** 2
        Q = np.zeros((6, 6))
        for a in range(3):
            Q[a, a] = dt ** 4 / 4 * q; Q[a, a + 3] = Q[a + 3, a] = dt ** 3 / 2 * q; Q[a + 3, a + 3] = dt ** 2 * q
        tr.x = F @ tr.x
        tr.P = F @ tr.P @ F.T + Q
        tr.t_update = t

    def _correct(self, tr: Track, z, radius):
        H = np.hstack([np.eye(3), np.zeros((3, 3))])
        R = np.eye(3) * self.cfg.meas_sigma_m ** 2
        S = H @ tr.P @ H.T + R
        K = tr.P @ H.T @ np.linalg.inv(S)
        tr.x = tr.x + K @ (z - H @ tr.x)
        I_KH = np.eye(6) - K @ H
        tr.P = I_KH @ tr.P @ I_KH.T + K @ R @ K.T          # Joseph form
        tr.radius = 0.7 * tr.radius + 0.3 * radius

    def update(self, t, measurements):
        """measurements: list of (center(3,), radius[, has_evidence=True]). Every small cluster can start or update a track; has_evidence marks
        clusters containing free-space-violation points (see LocalVoxelMap.free_violations). A track is MOVING only with enough evidence-bearing
        updates, a recent one, a speed above v_moving and a small velocity uncertainty, so static clutter (no evidence) is tracked briefly at
        most and never reported. Returns the track list (tentative + confirmed)."""
        c = self.cfg
        for tr in self.tracks:
            self._predict(tr, t)
        free = list(range(len(measurements)))
        cand = []
        for ti, tr in enumerate(self.tracks):
            gate = c.gate_m + 2.0 * float(tr.pos_std().max())
            for mi, m in enumerate(measurements):
                z = m[0]
                d = float(np.linalg.norm(np.asarray(z) - tr.pos))
                if d <= gate:
                    cand.append((d, ti, mi))
        used_t, used_m = set(), set()
        for d, ti, mi in sorted(cand):                       # greedy nearest-neighbour
            if ti in used_t or mi in used_m:
                continue
            used_t.add(ti); used_m.add(mi)
            tr = self.tracks[ti]
            self._correct(tr, np.asarray(measurements[mi][0], float), measurements[mi][1])
            tr.hits += 1; tr.t_last = t
            if len(measurements[mi]) < 3 or measurements[mi][2]:
                tr.t_evidence = t; tr.ev_hits += 1
            if tr.state == TENTATIVE and tr.hits >= c.confirm_hits and t - tr.t_first >= c.confirm_age_s:
                tr.state = CONFIRMED
        for mi in free:
            if mi in used_m or len(self.tracks) >= c.max_tracks:
                continue
            z, r = measurements[mi][:2]
            ev = len(measurements[mi]) < 3 or bool(measurements[mi][2])
            P = np.diag([c.meas_sigma_m ** 2] * 3 + [c.init_vel_sigma ** 2] * 3)
            self.tracks.append(Track(self._next, t, t, t, np.concatenate([np.asarray(z, float), np.zeros(3)]), P, r, t_evidence=t if ev else -1e18, ev_hits=1 if ev else 0))
            self._next += 1
        self.tracks = [tr for tr in self.tracks if t - (tr.t_evidence if tr.ev_hits else tr.t_first) <= c.evidence_timeout_s]
        self.tracks = [tr for tr in self.tracks
                       if t - tr.t_last <= (c.max_coast_confirmed_s if tr.state == CONFIRMED else c.max_coast_tentative_s)]
        return self.tracks

    def is_moving(self, tr: Track):
        return (tr.state == CONFIRMED and tr.ev_hits >= self.cfg.min_track_evidence and tr.t_update - tr.t_evidence <= self.cfg.evidence_timeout_s
                and tr.speed >= self.cfg.v_moving and float(tr.vel_std().max()) <= self.cfg.v_std_max)

    def confidence(self, tr: Track, t):
        c = self.cfg
        conf = min(1.0, tr.hits / (2.0 * c.confirm_hits)) * float(np.exp(-(t - tr.t_last) / 0.7)) / (1.0 + float(tr.vel_std().max()))
        return float(min(max(conf * 1.5, 0.0), 1.0))


def build_clusters(arr, base, cluster_cfg, ground_z):
    """arr (N,4) map-frame x,y,z,dynamic_evidence of ONE scan; base = drone position. Drops ground points (they would link objects to the floor)
    and points beyond max_range, clusters the rest. Returns a list of dicts: center, size (bbox extents), n, ev (evidence points), range."""
    arr = np.asarray(arr, float).reshape(-1, 4)
    arr = arr[(np.linalg.norm(arr[:, :3] - base, axis=1) <= cluster_cfg['max_range_m']) & (arr[:, 2] > ground_z)]
    out = []
    for idx in cluster_points(arr[:, :3], cluster_cfg['radius_m'], cluster_cfg['min_points']):
        pts = arr[idx, :3]
        out.append(dict(center=pts.mean(0), size=pts.max(0) - pts.min(0), n=len(idx), ev=int((arr[idx, 3] > 0.5).sum()),
                        range=float(np.linalg.norm(pts.mean(0) - base))))
    return out


def measurements_from_clusters(clusters, dyn_cfg):
    """Tracker measurements: every cluster small enough to be an object; has_evidence if enough points landed in confidently-free space."""
    return [(k['center'], max(float(k['size'].max()) / 2.0, 0.15), k['ev'] >= dyn_cfg['min_evidence_points'])
            for k in clusters if float(k['size'].max()) <= dyn_cfg['max_extent_m']]
