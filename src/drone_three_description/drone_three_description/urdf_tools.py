"""Small, dependency-light URDF tools used by tests and by Level 2 (SDF generation).

Everything is computed from the *generated* URDF, so it validates the real xacro output rather than re-deriving
numbers from the YAML. URDF convention: R = Rz(yaw) Ry(pitch) Rx(roll); fixed joints only are supported.
"""
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def matrix_to_rpy(R):
    """Inverse of rpy_to_matrix (R = Rz Ry Rx). Returns (roll, pitch, yaw)."""
    sp = -R[2, 0]
    pitch = math.asin(max(-1.0, min(1.0, sp)))
    if abs(sp) < 1 - 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock: fold roll into yaw
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    return roll, pitch, yaw


def _floats(text, n, default=0.0):
    vals = [float(v) for v in (text or '').split()]
    return vals if vals else [default] * n


def default_config_dir():
    env = os.environ.get('DRONE_THREE_CONFIG_DIR')
    if env:
        return env
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('drone_three_description'), 'config')


def xacro_to_urdf(xacro_file, config_dir=None, **args):
    """Run the xacro CLI and return the URDF text. Raises RuntimeError with xacro's message on failure."""
    cmd = ['xacro', xacro_file, 'config_dir:=' + (config_dir or default_config_dir())]
    cmd += ['%s:=%s' % (k, v) for k, v in args.items()]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError('xacro failed: ' + res.stderr)
    if 'warning' in res.stderr.lower():
        raise RuntimeError('xacro warnings are treated as errors: ' + res.stderr)
    return res.stdout


class Urdf:
    def __init__(self, text):
        self.root = ET.fromstring(text)
        self.links = {l.get('name'): l for l in self.root.findall('link')}
        self.joints = {}
        for j in self.root.findall('joint'):
            if j.get('type') != 'fixed':
                raise ValueError('only fixed joints supported: ' + j.get('name'))
            org = j.find('origin')
            xyz = _floats(org.get('xyz') if org is not None else None, 3)
            rpy = _floats(org.get('rpy') if org is not None else None, 3)
            T = np.eye(4)
            T[:3, :3] = rpy_to_matrix(*rpy)
            T[:3, 3] = xyz
            self.joints[j.find('child').get('link')] = (j.find('parent').get('link'), T, j.get('name'))

    def root_link(self):
        roots = [l for l in self.links if l not in self.joints]
        assert len(roots) == 1, 'URDF must have exactly one root, got %s' % roots
        return roots[0]

    def pose(self, link, relative_to=None):
        """4x4 transform of `link` expressed in `relative_to` (default: root)."""
        T = np.eye(4)
        cur = link
        while cur in self.joints:
            parent, Tj, _ = self.joints[cur]
            T = Tj @ T
            cur = parent
        if relative_to is None:
            return T
        return np.linalg.inv(self.pose(relative_to)) @ T

    def inertial(self, link):
        """(mass, com in link frame, 3x3 inertia about com in link frame) or None for massless frames."""
        ine = self.links[link].find('inertial')
        if ine is None:
            return None
        m = float(ine.find('mass').get('value'))
        org = ine.find('origin')
        com = np.array(_floats(org.get('xyz') if org is not None else None, 3))
        rpy = _floats(org.get('rpy') if org is not None else None, 3)
        i = ine.find('inertia')
        g = lambda k: float(i.get(k))
        I = np.array([[g('ixx'), g('ixy'), g('ixz')], [g('ixy'), g('iyy'), g('iyz')], [g('ixz'), g('iyz'), g('izz')]])
        Rm = rpy_to_matrix(*rpy)
        return m, com, Rm @ I @ Rm.T

    def composite(self, exclude_prefixes=()):
        """Total mass, centre of mass and inertia tensor about the COM, all expressed in the root-link axes.
        Links whose name starts with one of `exclude_prefixes` are left out (e.g. propellers that get their own rotor link)."""
        total, mc, parts = 0.0, np.zeros(3), []
        for name in self.links:
            if name.startswith(tuple(exclude_prefixes)):
                continue
            inr = self.inertial(name)
            if inr is None:
                continue
            m, com, I = inr
            T = self.pose(name)
            c = T[:3, :3] @ com + T[:3, 3]
            Iw = T[:3, :3] @ I @ T[:3, :3].T
            parts.append((m, c, Iw))
            total += m
            mc += m * c
        com = mc / total
        I_tot = np.zeros((3, 3))
        for m, c, Iw in parts:
            d = c - com
            I_tot += Iw + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        return total, com, I_tot

    def materials(self):
        out = {}
        for m in self.root.findall('material'):
            c = m.find('color')
            if c is not None:
                out[m.get('name')] = [float(v) for v in c.get('rgba').split()]
        return out

    def visuals(self):
        """List of dicts: link, shape ('box'|'cylinder'), dims, T (4x4 pose in the ROOT link frame), rgba."""
        mats = self.materials()
        out = []
        for name, link in self.links.items():
            for v in link.findall('visual'):
                org = v.find('origin')
                Tv = np.eye(4)
                if org is not None:
                    Tv[:3, :3] = rpy_to_matrix(*_floats(org.get('rpy'), 3))
                    Tv[:3, 3] = _floats(org.get('xyz'), 3)
                geom = v.find('geometry')
                box, cyl = geom.find('box'), geom.find('cylinder')
                if box is not None:
                    shape, dims = 'box', _floats(box.get('size'), 3)
                elif cyl is not None:
                    shape, dims = 'cylinder', [float(cyl.get('radius')), float(cyl.get('length'))]
                else:
                    continue
                mat = v.find('material')
                rgba = mats.get(mat.get('name'), [0.5, 0.5, 0.5, 1]) if mat is not None else [0.5, 0.5, 0.5, 1]
                out.append({'link': name, 'shape': shape, 'dims': dims, 'T': self.pose(name) @ Tv, 'rgba': rgba})
        return out
