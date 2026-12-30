"""Persistent global 3D map of the whole flown area (pure numpy, no ROS) - the stable map for viewing and saving.

Why (user 2026-11-10: '3D mapping should not drift, should be clear and stable'): the live map is a 12 x 12 x 4 m window that scrolls with the drone and
decays, and it carried the glass detector's conservative prohibited layer (80 % of its occupied voxels in a measured run, blurry, appearing and
expiring every few seconds). The global store keeps the DEPTH-ONLY state of every cell ever observed:
* each merge copies the window's known cells (FREE / OCCUPIED, glass layer excluded) - latest observation wins, UNKNOWN never overwrites, so nothing
  fades and nothing moves when the window scrolls;
* OCCUPIED observations within (radius + exclusion) of a confirmed MOVING track are not stored (no person trails); FREE observations always are,
  so a ghost left earlier is erased as soon as the cameras see through that space again.
Memory: dense uint8 over the bounds (default 40 x 40 x 4 m at 0.1 m = 6.4 MB)."""
import numpy as np

UNK, FREE, OCC = 0, 1, 2


class GlobalVoxelStore:
    def __init__(self, bounds_m=(-20.0, 20.0, -20.0, 20.0, -0.2, 3.8), resolution=0.1, dynamic_exclusion_m=0.4):
        b = np.asarray(bounds_m, float).reshape(3, 2)
        self.res = float(resolution); self.origin = b[:, 0].copy()
        self.shape = tuple(int(round(v)) for v in (b[:, 1] - b[:, 0]) / self.res)
        self.s = np.zeros(self.shape, np.uint8); self.excl = float(dynamic_exclusion_m); self.merges = 0

    def merge(self, window_states, window_origin_m, res, dynamic=None):
        """window_states: (nx,ny,nz) uint8 0/1/2 (depth-only); window_origin_m: map-frame min corner. dynamic: [(x, y, z, radius)] of moving tracks."""
        if abs(res - self.res) > 1e-6:
            raise ValueError('window resolution %.3f != global %.3f' % (res, self.res))
        off = np.round((np.asarray(window_origin_m, float) - self.origin) / self.res).astype(int)
        lo = np.maximum(off, 0); hi = np.minimum(off + window_states.shape, self.shape)
        if np.any(hi <= lo):
            return 0
        w = window_states[lo[0] - off[0]:hi[0] - off[0], lo[1] - off[1]:hi[1] - off[1], lo[2] - off[2]:hi[2] - off[2]]
        dst = self.s[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
        occ = w == OCC; free = w == FREE
        if dynamic:
            for (x, y, z, r) in dynamic:
                c = (np.array([x, y, z]) - self.origin) / self.res - lo
                rr = (r + self.excl) / self.res
                a = np.maximum(np.floor(c - rr).astype(int), 0); bnd = np.minimum(np.ceil(c + rr).astype(int) + 1, w.shape)
                if np.any(bnd <= a):
                    continue
                ii, jj, kk = np.meshgrid(*(np.arange(p, q) for p, q in zip(a, bnd)), indexing='ij')
                inside = np.hypot(ii + 0.5 - c[0], jj + 0.5 - c[1]) <= rr                    # vertical column (people are tall)
                occ[a[0]:bnd[0], a[1]:bnd[1], a[2]:bnd[2]] &= ~inside
        dst[free] = FREE; dst[occ] = OCC
        self.merges += 1
        return int(occ.sum() + free.sum())

    def window_view(self, window_origin_m, window_shape):
        """The stored states for a window (min corner in map frame, shape in voxels); cells outside the store bounds are UNKNOWN."""
        out = np.zeros(window_shape, np.uint8)
        off = np.round((np.asarray(window_origin_m, float) - self.origin) / self.res).astype(int)
        lo = np.maximum(off, 0); hi = np.minimum(off + np.asarray(window_shape), self.shape)
        if np.any(hi <= lo):
            return out
        out[lo[0] - off[0]:hi[0] - off[0], lo[1] - off[1]:hi[1] - off[1], lo[2] - off[2]:hi[2] - off[2]] = self.s[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
        return out

    def load(self, path):
        """Restore a saved store (npz written by the mapping node). Returns the number of known cells, or -1 if the file does not match these bounds/resolution."""
        d = np.load(path)
        if tuple(d['states'].shape) != self.shape or abs(float(d['resolution']) - self.res) > 1e-6 or np.abs(d['origin'] - self.origin).max() > 1e-6:
            return -1
        self.s = d['states'].astype(np.uint8).copy()
        return int((self.s > 0).sum())

    def occupied_points(self, z_min=None, z_max=None):
        p = self.origin + (np.argwhere(self.s == OCC) + 0.5) * self.res
        if z_min is not None: p = p[p[:, 2] >= z_min]
        if z_max is not None: p = p[p[:, 2] <= z_max]
        return p

    def display_points(self, z_min=None, z_max=None, per_voxel=8, min_neighbors=2):
        """Display-only cloud: drops isolated voxels (noise) and fills each kept voxel with `per_voxel` stable
        jittered points (same offsets for every voxel => no flicker). The planning grid is untouched."""
        occ = (self.s == OCC)
        idx = np.argwhere(occ)
        if len(idx) == 0:
            return np.zeros((0, 3), np.float32)
        if min_neighbors > 0:
            pad = np.pad(occ.astype(np.uint8), 1)
            cnt = np.zeros(occ.shape, np.uint8)
            sx, sy, sz = occ.shape
            for dx in (0, 1, 2):
                for dy in (0, 1, 2):
                    for dz in (0, 1, 2):
                        if (dx, dy, dz) != (1, 1, 1):
                            cnt += pad[dx:dx + sx, dy:dy + sy, dz:dz + sz]
            idx = idx[cnt[idx[:, 0], idx[:, 1], idx[:, 2]] >= min_neighbors]
        c = self.origin + (idx + 0.5) * self.res
        if z_min is not None: c = c[c[:, 2] >= z_min]
        if z_max is not None: c = c[c[:, 2] <= z_max]
        if per_voxel > 1 and len(c):
            base = np.random.default_rng(7).uniform(-0.5, 0.5, (per_voxel, 3)) * self.res * 0.9
            c = (c[:, None, :] + base[None, :, :]).reshape(-1, 3)
        return c.astype(np.float32)

    def save_ply(self, path, z_min=None, z_max=None):
        P = self.occupied_points(z_min, z_max)
        z = np.clip((P[:, 2] - (P[:, 2].min() if len(P) else 0)) / max(np.ptp(P[:, 2]) if len(P) else 1, 1e-6), 0, 1)
        col = (np.c_[z, 1 - np.abs(2 * z - 1), 1 - z] * 255).astype(np.uint8)
        with open(path, 'w') as f:
            f.write('ply\nformat ascii 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n'
                    'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n' % len(P))
            for p, c in zip(P, col):
                f.write('%.3f %.3f %.3f %d %d %d\n' % (p[0], p[1], p[2], c[0], c[1], c[2]))
        return len(P)
