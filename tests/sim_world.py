"""Loads a Gazebo SDF world made of BOX collisions (as the drone_three worlds are) into oriented boxes in the drone's MAP frame, and ray-casts them for the synthetic
depth camera. Map frame = world frame shifted so the spawn point is the origin, floor at FLOOR_Z (same convention as the rest of drone_1.5.2: base_link z=0 on the ground)."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

FLOOR_Z = -0.105


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def _T(text):
    v = [float(t) for t in text.split()] if text and text.strip() else [0.0] * 6
    v += [0.0] * (6 - len(v)); T = np.eye(4); T[:3, :3] = _rpy(*v[3:6]); T[:3, 3] = v[:3]
    return T


def load_boxes(sdf_path, spawn=(0.0, 0.0, 0.0)):
    """-> (centers (N,3), rotations (N,3,3), half extents (N,3)) in the map frame; plane geometries are skipped (the rig adds the floor itself)."""
    world = ET.parse(sdf_path).getroot().find('world')
    shift = np.array([-spawn[0], -spawn[1], -spawn[2] + FLOOR_Z])
    C, R, H = [], [], []
    for model in world.findall('model'):
        Tm = _T(model.findtext('pose'))
        for link in model.findall('link'):
            Tl = Tm @ _T(link.findtext('pose'))
            geoms = link.findall('collision') or link.findall('visual')
            for g in geoms:
                box = g.find('geometry/box/size')
                if box is None:
                    continue
                T = Tl @ _T(g.findtext('pose')); size = np.array([float(t) for t in box.text.split()])
                C.append(T[:3, 3] + shift); R.append(T[:3, :3]); H.append(size / 2.0)
    return np.array(C), np.array(R), np.array(H)


class World:
    def __init__(self, sdf_path, spawn=(0.0, 0.0, 0.0)):
        self.C, self.R, self.H = load_boxes(sdf_path, spawn)
        self.rb = np.linalg.norm(self.H, axis=1)                      # bounding-sphere radius of each box

    def cast(self, o, Dimg, Rcam, K, max_range=8.0):
        """first-hit distance for every pixel. Dimg: (RH,RW,3) ray directions in the MAP frame, K = (fx, fy, cx, cy) at the rendered resolution. Each box is only tested on the
        pixel window where its bounding sphere projects (the rest of the image cannot see it); boxes behind / beyond range are skipped."""
        RH, RW = Dimg.shape[:2]; fx, fy, cx, cy = K
        hit = np.full((RH, RW), np.inf)
        v = self.C - o; cam = v @ Rcam                                 # box centres in the optical frame (x right, y down, z forward)
        dist = np.linalg.norm(v, axis=1)
        order = np.flatnonzero((cam[:, 2] + self.rb > 0.05) & (dist < max_range + self.rb))
        with np.errstate(divide='ignore', invalid='ignore'):
            for i in order:
                x, y, z, rb = cam[i, 0], cam[i, 1], cam[i, 2], self.rb[i]
                if z - rb > 0.15 and dist[i] > rb * 1.05:                      # camera outside the bounding sphere: project it
                    ang = math.asin(min(rb / dist[i], 0.999))                  # angular radius seen from the camera
                    zc = max(z, 0.1); u0, u1 = cx + fx * (x / zc) - fx * (rb / max(z - rb, 0.15)), cx + fx * (x / zc) + fx * (rb / max(z - rb, 0.15))
                    v0, v1 = cy + fy * (y / zc) - fy * (rb / max(z - rb, 0.15)), cy + fy * (y / zc) + fy * (rb / max(z - rb, 0.15))
                    iu0, iu1, iv0, iv1 = max(int(u0), 0), min(int(u1) + 2, RW), max(int(v0), 0), min(int(v1) + 2, RH)
                    if iu0 >= iu1 or iv0 >= iv1:
                        continue
                else:
                    iu0, iu1, iv0, iv1 = 0, RW, 0, RH
                D = Dimg[iv0:iv1, iu0:iu1].reshape(-1, 3)
                Rb = self.R[i]; ol = Rb.T @ (o - self.C[i]); Dl = D @ Rb          # ray in the box frame
                t1, t2 = (-self.H[i] - ol) / Dl, (self.H[i] - ol) / Dl
                tn, tf = np.minimum(t1, t2).max(1), np.maximum(t1, t2).min(1)
                t = np.where((tf >= tn) & (tf > 0), np.where(tn > 0, tn, np.inf), np.inf).reshape(iv1 - iv0, iu1 - iu0)
                hit[iv0:iv1, iu0:iu1] = np.minimum(hit[iv0:iv1, iu0:iu1], t)
            tz = (FLOOR_Z - o[2]) / Dimg[..., 2]
        return np.minimum(hit, np.where(Dimg[..., 2] < -1e-6, tz, np.inf)).reshape(-1)


def resolve(name_or_path, worlds_dir=None):
    if os.path.isfile(name_or_path):
        return name_or_path
    fn = name_or_path if name_or_path.endswith('.sdf') else name_or_path + '.sdf'
    own = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', fn)      # worlds made for drone_1.5.2 (e.g. gap_wall) come first
    d = worlds_dir or os.path.expanduser('~/vio_drone_three/simulation/worlds')
    p = own if (not worlds_dir and os.path.isfile(own)) else os.path.join(d, fn)
    if not os.path.isfile(p):
        raise SystemExit('world %r not found (%s)' % (name_or_path, p))
    return p
