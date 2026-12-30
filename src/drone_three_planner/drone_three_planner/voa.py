"""Obstacle distances around the vehicle from depth points, binned into direction slices (pure numpy, no ROS).

[USER 2026-11-13 'use the voxl obstacle avoidance'] The METHOD is the one ModalAI's voxl-vision-hub uses for VOA (visual obstacle avoidance,
https://gitlab.com/voxl-public/voxl-sdk/services/voxl-vision-hub, voa_manager / pie binner):
  * keep the depth point clouds of the last `memory_s` seconds and re-express every one of them in the vehicle's CURRENT level frame (the vehicle moved
    since they were taken), so obstacles that left the camera's view are still known for a moment;
  * keep only points in a height band around the vehicle and drop points closer than `min_dist_m` (the airframe itself);
  * sort the points into `slices` direction slices (72 x 5 deg) and `bin_depth_m` distance rings; a ring counts only when it holds at least `threshold`
    points (single noisy points are ignored); the distance of a slice is the mean distance of its NEAREST such ring;
  * the 72 distances go to the autopilot as OBSTACLE_DISTANCE (PX4 Collision Prevention) at a fixed rate.
This file is an INDEPENDENT implementation of that method; no ModalAI source code is used (their licence restricts it to ModalAI hardware).
On top of the 72 distances this project adds `speed_limit`: the speed from which the vehicle can still stop before the obstacle in its direction of travel -
PX4 Collision Prevention only acts in manual Position mode, and this vehicle flies OFFBOARD.
Frames: level body frame = x forward, y left, z up, origin at the vehicle, yaw of the vehicle, roll/pitch removed. Slice i is centred on the angle
i x (360 / slices) deg counter-clockwise from forward."""
from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass
class VoaConfig:
    slices: int = 72
    bin_depth_m: float = 0.15
    min_dist_m: float = 0.25           # closer than this is the airframe / legs
    max_dist_m: float = 6.0            # farther than this is not reported ('no obstacle')
    lower_bound_m: float = 0.30        # height band: this far below the vehicle ...
    upper_bound_m: float = 0.30        # ... to this far above it
    threshold: int = 3                 # points a distance ring needs before it counts
    memory_s: float = 1.0              # clouds older than this are forgotten
    max_clouds: int = 20


class PieBinner:
    def __init__(self, cfg: VoaConfig = None):
        self.cfg = cfg or VoaConfig(); self.buf = deque(maxlen=self.cfg.max_clouds)

    def add(self, t, points_map):
        """One depth point cloud in the MAP frame (N,3) taken at time t [s]."""
        P = np.asarray(points_map, np.float32).reshape(-1, 3)
        if len(P):
            self.buf.append((float(t), P))

    def distances(self, now, pos, yaw):
        """(slices,) distance [m] to the nearest obstacle per direction slice in the level body frame at pose (pos, yaw); np.inf = nothing within max_dist_m."""
        c = self.cfg
        while self.buf and now - self.buf[0][0] > c.memory_s:
            self.buf.popleft()
        out = np.full(c.slices, np.inf)
        if not self.buf:
            return out
        P = np.vstack([p for _, p in self.buf]) - np.asarray(pos, np.float32)
        P = P[(P[:, 2] >= -c.lower_bound_m) & (P[:, 2] <= c.upper_bound_m)]
        cy, sy = np.cos(yaw), np.sin(yaw)
        x = cy * P[:, 0] + sy * P[:, 1]; y = -sy * P[:, 0] + cy * P[:, 1]                 # map -> level body
        d = np.hypot(x, y); keep = (d >= c.min_dist_m) & (d <= c.max_dist_m); x, y, d = x[keep], y[keep], d[keep]
        if not len(d):
            return out
        inc = 2 * np.pi / c.slices; nb = int(np.ceil(c.max_dist_m / c.bin_depth_m)) + 1
        a = np.floor((np.arctan2(y, x) + 0.5 * inc) / inc).astype(np.int64) % c.slices
        r = np.minimum((d / c.bin_depth_m).astype(np.int64), nb - 1)
        k = a * nb + r
        cnt = np.bincount(k, minlength=c.slices * nb).reshape(c.slices, nb); sm = np.bincount(k, weights=d, minlength=c.slices * nb).reshape(c.slices, nb)
        ok = cnt >= c.threshold; has = ok.any(1); first = np.argmax(ok, 1); i = np.arange(c.slices)
        out[has] = sm[i, first][has] / cnt[i, first][has]
        return out


def distance_in_direction(dist, angle, cone_deg=20.0):
    """Nearest obstacle distance over the slices within +-cone_deg of the body-frame direction `angle` [rad, counter-clockwise from forward]."""
    n = len(dist); inc = 2 * np.pi / n; k = int(np.ceil(np.radians(cone_deg) / inc)); c = int(np.round(angle / inc))
    return float(np.min(np.asarray(dist)[(c + np.arange(-k, k + 1)) % n]))


def speed_limit(d, standoff_m, decel, reaction_s=0.25):
    """Largest speed from which the vehicle still stops `standoff_m` short of an obstacle at distance d: v t_r + v^2 / (2 a) = d - standoff."""
    s = d - standoff_m
    if not np.isfinite(s):
        return np.inf
    if s <= 0:
        return 0.0
    return float(-decel * reaction_s + np.sqrt((decel * reaction_s) ** 2 + 2.0 * decel * s))


def to_px4_obstacle_distance(dist, cfg: VoaConfig):
    """PX4 / MAVLink OBSTACLE_DISTANCE layout: element k is the direction k x increment CLOCKWISE from forward (body FRD), centimetres,
    max_distance + 1 = no obstacle. Returns (uint16 array, increment_deg, min_cm, max_cm)."""
    n = len(dist); cm = np.where(np.isfinite(dist), np.clip(np.round(np.asarray(dist) * 100.0), 0, cfg.max_dist_m * 100.0), cfg.max_dist_m * 100.0 + 1).astype(np.uint16)
    return cm[(-np.arange(n)) % n], 360.0 / n, int(cfg.min_dist_m * 100), int(cfg.max_dist_m * 100)
