"""Bounded, scrolling 3D log-odds voxel map (pure numpy, no ROS).

Why custom (Level 5 decision): OctoMap has no bounded window, no scrolling and no decay, and Voxblox/nvblox are unavailable (not packaged
for Jazzy / need CUDA). A dense fixed-size window that follows the drone gives a HARD memory bound, O(1) lookups for the planners,
explicit free / occupied / UNKNOWN states and a decay that can only fade information back to UNKNOWN (never to free).

Frame: the map frame (z up). Voxel (i,j,k) covers [(o+i)*res, (o+i+1)*res) with integer window origin o. State per cell is a float32
log-odds L: L>=occupied_threshold -> OCCUPIED, L<=free_threshold -> FREE, otherwise UNKNOWN (cells never observed hold L=0).
Ray traversal is fixed-step sampling at res/2 (conservative, vectorised), not exact Amanatides-Woo.
"""
from dataclasses import dataclass

import numpy as np

try:
    from drone_three_fast import lib as _fast       # C++ versions of the hot loops, same results; None = the Python code below
except ImportError:
    _fast = None

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


@dataclass
class VoxelMapConfig:
    resolution: float = 0.10                 # [m]
    size_m: tuple = (12.0, 12.0, 4.0)        # window extent x, y, z [m]  (memory = prod(size/res) * 4 bytes)
    l_hit: float = 0.70                      # log-odds added to a voxel containing a return (once per scan)
    l_miss: float = -0.40                    # log-odds added to a voxel a ray passed through (once per scan)
    l_min: float = -2.0
    l_max: float = 3.5
    occupied_threshold: float = 0.90         # with l_hit=0.7 a voxel needs 2 hits = temporal confirmation
    free_threshold: float = -0.35
    decay_time_constant_s: float = 60.0      # 0 disables; L *= exp(-dt/tau): occupied AND free fade towards UNKNOWN
    ray_margin_m: float = 0.0                # stop the free-space ray this far before the return
    max_ray_samples: int = 400_000           # hard cap per scan (bounds CPU)


class LocalVoxelMap:
    def __init__(self, cfg: VoxelMapConfig, center=(0.0, 0.0, 0.0)):
        self.cfg = cfg
        self.res = float(cfg.resolution)
        self.shape = tuple(int(round(s / self.res)) for s in cfg.size_m)
        if min(self.shape) < 2:
            raise ValueError('window smaller than two voxels')
        self.L = np.zeros(self.shape, np.float32)
        self.P = np.zeros(self.shape, bool)           # PROHIBITED layer (glass): always reads OCCUPIED, never cleared by rays or decay; set by set_prohibited()
        self.origin = np.zeros(3, np.int64)          # integer voxel index of cell [0,0,0]
        self.scrolls = 0
        self.recenter(center, force=True)

    # ---------------- geometry ----------------
    @property
    def memory_bytes(self):
        return int(self.L.nbytes)

    def world_to_index(self, pts):
        """(N,3) world -> (N,3) int cell index inside the window (may be out of range)."""
        return np.floor(np.asarray(pts, np.float64) / self.res).astype(np.int64) - self.origin

    def index_to_world_center(self, idx):
        return (np.asarray(idx, np.float64) + self.origin + 0.5) * self.res

    def inside(self, idx):
        return np.all((idx >= 0) & (idx < np.array(self.shape)), axis=1)

    def bounds_min(self):
        return self.origin * self.res

    def bounds_max(self):
        return (self.origin + np.array(self.shape)) * self.res

    # ---------------- vehicle body volume ----------------
    def clear_body(self, center, radius_m, half_height_m):
        """The space the vehicle's own body (incl. the propeller discs) occupies right now is free: nothing solid can be there.
        Only UNKNOWN voxels inside the cylinder (radius, +-half height around `center`) are set to just-FREE (free_threshold - 0.05);
        OCCUPIED and PROHIBITED (glass) voxels are never touched, and ordinary decay still fades the value back to UNKNOWN later.
        Why: the cameras cannot see their own near field (D435 min range ~0.28 m), so the cells around a hovering drone stayed UNKNOWN and the
        planners (unknown = blocked) could not take the first step after take-off (2026-11-10 SITL: 'no path, expanded 1'). Returns the count set."""
        r = float(radius_m); h = float(half_height_m); res = self.res
        c = np.asarray(center, np.float64)
        lo = np.floor((c - [r, r, h]) / res).astype(np.int64) - self.origin
        hi = np.floor((c + [r, r, h]) / res).astype(np.int64) - self.origin + 1
        lo = np.maximum(lo, 0); hi = np.minimum(hi, self.shape)
        if np.any(hi <= lo):
            return 0
        ii, jj, kk = np.meshgrid(*(np.arange(a, b) for a, b in zip(lo, hi)), indexing='ij')
        w = (np.stack([ii, jj, kk], -1) + self.origin + 0.5) * res
        inside = (np.hypot(w[..., 0] - c[0], w[..., 1] - c[1]) <= r) & (np.abs(w[..., 2] - c[2]) <= h)
        sub = self.L[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]; P = self.P[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
        m = inside & (sub > self.cfg.free_threshold) & (sub < self.cfg.occupied_threshold) & ~P
        sub[m] = self.cfg.free_threshold - 0.05
        return int(m.sum())

    # ---------------- scrolling ----------------
    def recenter(self, center, force=False, hysteresis_voxels=2):
        """Move the window so it is centred on `center`. Cells that stay inside keep their value; new cells are UNKNOWN."""
        want = np.floor(np.asarray(center, np.float64) / self.res).astype(np.int64) - np.array(self.shape) // 2
        shift = want - self.origin
        if not force and np.max(np.abs(shift)) < hysteresis_voxels:
            return False
        if force:
            self.origin = want
            return True
        new = np.zeros_like(self.L)
        src, dst = [], []
        for a, n in zip(shift, self.shape):
            if abs(a) >= n:
                src = None
                break
            src.append(slice(max(a, 0), n + min(a, 0)))
            dst.append(slice(max(-a, 0), n - max(a, 0)))
        if src is not None:
            new[tuple(dst)] = self.L[tuple(src)]
        self.L = new
        self.P = np.zeros(self.shape, bool)           # the window moved: the caller re-applies the prohibited points that fall inside
        self.origin = want
        self.scrolls += 1
        return True

    # ---------------- update ----------------
    def decay(self, dt):
        tau = self.cfg.decay_time_constant_s
        if tau > 0 and dt > 0:
            self.L *= np.float32(np.exp(-dt / tau))
            self.L[np.abs(self.L) < 1e-3] = 0.0     # fully faded -> exactly UNKNOWN

    def integrate(self, origin, points, hit_mask=None):
        """Integrate ONE scan taken from sensor position `origin` (map frame). points (N,3) are the returns.
        Each voxel receives at most one hit and one miss per scan. Voxels containing a hit never receive the miss of the same scan.
        hit_mask (N,) bool: points that may mark OCCUPIED (e.g. False for floor points, which only clear free space).
        Returns (n_hit_voxels, n_free_voxels)."""
        pts = np.asarray(points, np.float64).reshape(-1, 3)
        if len(pts) == 0:
            return 0, 0
        o = np.asarray(origin, np.float64)
        c = self.cfg
        shape = np.array(self.shape)
        hit_pts = pts if hit_mask is None else pts[np.asarray(hit_mask, bool)]
        hit_idx = self.world_to_index(hit_pts)
        hit_idx = hit_idx[self.inside(hit_idx)]
        n_cells = self.L.size
        hit_mark = np.zeros(n_cells, bool)                 # boolean marking instead of np.unique: no sort, O(samples + cells)
        if len(hit_idx):
            hit_mark[np.ravel_multi_index(hit_idx.T, self.shape)] = True

        # free space: sample every ray at res/2 up to (range - margin)
        vec = pts - o
        rng = np.linalg.norm(vec, axis=1)
        ok = rng > 1e-6
        vec, rng = vec[ok], rng[ok]
        step = self.res * 0.5
        nsamp = np.maximum((rng - c.ray_margin_m) / step, 0).astype(np.int64)
        total = int(nsamp.sum())
        free_mark = np.zeros(n_cells, bool)
        if total:
            if total > c.max_ray_samples:                       # bound CPU: thin the rays instead of failing
                keep = np.linspace(0, len(rng) - 1, max(1, int(len(rng) * c.max_ray_samples / total))).astype(np.int64)
                vec, rng, nsamp = vec[keep], rng[keep], nsamp[keep]
                total = int(nsamp.sum())
            if _fast is not None:
                C = np.ascontiguousarray
                _fast.mark_rays(len(rng), C(vec), C(rng), C(nsamp), C(o), step, self.res, C(self.origin), shape.astype(np.int64), free_mark)
                free_mark &= ~hit_mark
            else:
                ray_id = np.repeat(np.arange(len(rng)), nsamp)
                first = np.cumsum(nsamp) - nsamp
                k = np.arange(total) - np.repeat(first, nsamp)
                t = (k * step)[:, None] / rng[ray_id][:, None]
                samp = o + vec[ray_id] * t
                idx = np.floor(samp / self.res).astype(np.int64) - self.origin
                idx = idx[self.inside(idx)]
                if len(idx):
                    free_mark[np.ravel_multi_index(idx.T, self.shape)] = True
                    free_mark &= ~hit_mark
        free_lin, hit_lin = np.flatnonzero(free_mark), np.flatnonzero(hit_mark)
        flat = self.L.reshape(-1)
        if len(free_lin):
            flat[free_lin] = np.maximum(flat[free_lin] + np.float32(c.l_miss), np.float32(c.l_min))
        if len(hit_lin):
            flat[hit_lin] = np.minimum(flat[hit_lin] + np.float32(c.l_hit), np.float32(c.l_max))
        return len(hit_lin), len(free_lin)

    # ---------------- prohibited layer ----------------
    def set_prohibited(self, pts):
        """Replace the prohibited layer by the voxels containing `pts` (world, (N,3)). Points outside the window are ignored (re-apply after scrolling)."""
        self.P[:] = False
        if len(pts):
            idx = self.world_to_index(pts)
            idx = idx[self.inside(idx)]
            if len(idx):
                self.P[tuple(idx.T)] = True
        return int(self.P.sum())

    # ---------------- queries ----------------
    def seed_unknown(self, states, margin=0.05):
        """Remembered space (global store view, same shape as the window): UNKNOWN cells that the store knows become just-FREE / just-OCCUPIED again, so a route that was
        flown before does not fade back to unknown (decay) or scroll out of the window. A single new observation still overrides it (rays / hits act on L as usual);
        cells with a current opinion (FREE/OCCUPIED/PROHIBITED) are never touched. Returns the number of cells seeded."""
        unk = (self.L > self.cfg.free_threshold) & (self.L < self.cfg.occupied_threshold) & ~self.P
        f = unk & (states == FREE); o = unk & (states == OCCUPIED)
        self.L[f] = self.cfg.free_threshold - margin
        self.L[o] = self.cfg.occupied_threshold + margin
        return int(f.sum() + o.sum())

    def state_grid(self, include_prohibited=True):
        """include_prohibited=False: the DEPTH-ONLY map (what the cameras measured), without the glass safety layer. The planners' grid keeps it."""
        s = np.zeros(self.shape, np.uint8)
        s[self.L <= self.cfg.free_threshold] = FREE
        s[self.L >= self.cfg.occupied_threshold] = OCCUPIED
        if include_prohibited:
            s[self.P] = OCCUPIED                      # prohibited overrides everything, including FREE from ray clearing
        return s

    def state_at(self, pts):
        """UNKNOWN / FREE / OCCUPIED for world points. Points OUTSIDE the window are UNKNOWN (never free)."""
        idx = self.world_to_index(np.atleast_2d(pts))
        out = np.zeros(len(idx), np.uint8)
        m = self.inside(idx)
        l = self.L[tuple(idx[m].T)]
        s = np.zeros(len(l), np.uint8)
        s[l <= self.cfg.free_threshold] = FREE
        s[l >= self.cfg.occupied_threshold] = OCCUPIED
        s[self.P[tuple(idx[m].T)]] = OCCUPIED
        out[m] = s
        return out

    def free_violations(self, pts, l_free=-0.8, neighbour_voxels=1):
        """Motion evidence BEFORE integrating a scan: True for returns that land in a voxel that was CONFIDENTLY free (L <= l_free, i.e. at least
        two independent clear-ray scans) and whose neighbourhood (+-neighbour_voxels, 3x3x3) holds NO occupied voxel. Something appeared in
        space that was known empty. Edge voxels of static surfaces (grazing rays) are excluded by the neighbourhood rule. Unknown space and
        points outside the window never produce evidence (a newly revealed static wall is not motion)."""
        idx = self.world_to_index(np.atleast_2d(pts))
        n = len(idx)
        out = np.zeros(n, bool)
        m = self.inside(idx)
        if not m.any():
            return out
        c = idx[m]
        conf_free = self.L[tuple(c.T)] <= l_free
        near_occ = np.zeros(len(c), bool)
        if conf_free.any():
            offs = np.array([(a, b, d) for a in range(-neighbour_voxels, neighbour_voxels + 1) for b in range(-neighbour_voxels, neighbour_voxels + 1)
                             for d in range(-neighbour_voxels, neighbour_voxels + 1)])
            cf = c[conf_free]
            hit = np.zeros(len(cf), bool)
            shape = np.array(self.shape)
            for o in offs:
                q = cf + o
                ok = np.all((q >= 0) & (q < shape), axis=1)
                hit[ok] |= self.L[tuple(q[ok].T)] >= self.cfg.occupied_threshold
            near_occ[conf_free] = hit
        out[np.flatnonzero(m)] = conf_free & ~near_occ
        return out

    def occupied_centers(self, include_prohibited=True):
        idx = np.argwhere((self.L >= self.cfg.occupied_threshold) | (self.P if include_prohibited else False))
        return self.index_to_world_center(idx), np.maximum(self.L[tuple(idx.T)], np.where(self.P[tuple(idx.T)], self.cfg.l_max, -np.inf))

    def counts(self):
        occ_m = (self.L >= self.cfg.occupied_threshold) | self.P
        occ = int(occ_m.sum())
        free = int(((self.L <= self.cfg.free_threshold) & ~self.P).sum())
        return occ, free, int(self.L.size - occ - free)
