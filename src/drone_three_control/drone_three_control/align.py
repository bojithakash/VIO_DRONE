"""Alignment between the planner/map frame (ENU, z up, yaw CCW from +x=east) and PX4's local frame (NED, z down, heading clockwise from north).

Naive conversion (same world, same origin): n = y, e = x, d = -z, heading = pi/2 - yaw.
PX4's local origin is the take-off point (GPS bring-up) or the VIO origin (vision flight, arbitrary heading), so a fitted offset and a rotation about the vertical are added:
        p_px4 = R(delta) (q - q0)  horizontally,  d = q_d - q0_d  vertically,   q = naive NED of the map point, R rotates (n, e) by delta (heading += delta).
One (map pose, PX4 pose) pair fits q0 and delta. The bridge fits it ON THE GROUND and then freezes it: re-fitting in flight would hide drift between the two estimates, so the
residual |PX4 position - aligned map position| is reported instead and is a safety signal."""
import math

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _rot(delta):
    c, s = math.cos(delta), math.sin(delta)
    return np.array([[c, -s], [s, c]])


class FrameAlignment:
    def __init__(self, q0=(0.0, 0.0, 0.0), delta=0.0):
        self.q0 = np.asarray(q0, float); self.delta = float(delta)

    @staticmethod
    def naive(p_map):
        p = np.asarray(p_map, float)
        return np.array([p[1], p[0], -p[2]])

    @classmethod
    def fit(cls, p_map, yaw_map, p_px4, heading_px4):
        """p_map: ENU position, yaw_map: ENU yaw, p_px4: NED position, heading_px4: PX4 heading."""
        q = cls.naive(p_map); delta = wrap(heading_px4 - (math.pi / 2 - yaw_map)); p4 = np.asarray(p_px4, float)
        q0 = q.copy(); q0[:2] = q[:2] - _rot(-delta) @ p4[:2]; q0[2] = q[2] - p4[2]
        return cls(q0, delta)

    def pos_to_px4(self, p_map):
        q = self.naive(p_map) - self.q0
        return np.array([*(_rot(self.delta) @ q[:2]), q[2]])

    def pos_from_px4(self, p_px4):
        p = np.asarray(p_px4, float); xy = _rot(-self.delta) @ p[:2]
        q = np.array([xy[0], xy[1], p[2]]) + self.q0
        return np.array([q[1], q[0], -q[2]])                       # naive is its own inverse (n,e,d) -> (x=e, y=n, z=-d)

    def vec_to_px4(self, v_map):
        v = np.asarray(v_map, float); q = np.array([v[1], v[0], -v[2]])
        return np.array([*(_rot(self.delta) @ q[:2]), q[2]])

    def vec_from_px4(self, v_px4):
        v = np.asarray(v_px4, float); xy = _rot(-self.delta) @ v[:2]
        return np.array([xy[1], xy[0], -v[2]])

    def yaw_to_px4(self, yaw_map):
        return wrap(math.pi / 2 - yaw_map + self.delta)

    def yaw_from_px4(self, heading):
        return wrap(math.pi / 2 - (heading - self.delta))

    def yawrate_to_px4(self, r_map):
        return -r_map
