"""3D global planner core (pure numpy/scipy, no ROS): occupied-voxel world + RRT-Connect + two-level path pruning.

[USER 2026-11-13 'use the voxl obstacle avoidance and global planner'] The METHOD is the one ModalAI's voxl-mapper uses for its global planner
(https://gitlab.com/voxl-public/voxl-sdk/services/voxl-mapper, global_planners/rrt_connect):
  1. refuse to plan when the start or the goal is inside an (inflated) obstacle;
  2. try the straight line start -> goal first;
  3. otherwise grow a rapidly-exploring random tree with greedy 'connect' extensions in fixed steps (rrt_min_distance) under a time budget;
  4. prune the raw tree path in two levels: (L1) connect random points on random pairs of edges and cut out what lies between when the shortcut is
     collision free, (L2) walk the path and skip every waypoint that the previous kept waypoint can see.
This file is an INDEPENDENT implementation of that published method (RRT-Connect: Kuffner & LaValle 2000). No ModalAI source code is used: their licence
restricts the code to ModalAI hardware, and this drone carries a Radxa Q6A. Differences, on purpose:
  * two trees (start and goal) that grow toward each other - the textbook RRT-Connect; voxl-mapper grows one tree with a goal bias. Two trees find the
    way through a narrow passage far more reliably, which is exactly this project's case (one doorway / one passage between rooms);
  * the map is a plain boolean voxel grid inflated with a distance transform (the vehicle is wide and short: vertical distances count more), not a Voxblox ESDF;
  * most samples are drawn at the flight altitude, so the route stays level and climbs or dives only where it has to;
  * UNKNOWN space is traversable for the GLOBAL route (a goal may be in a room nobody has seen); the local planner never flies into unseen space and the
    route is re-planned as soon as the map shows it is blocked - the same policy as the 2D planner.
Units: metres, map frame (z up)."""
import time
from dataclasses import dataclass

import numpy as np
from scipy import ndimage


@dataclass
class Rrt3DConfig:
    bounds_m: tuple = (-20.0, 20.0, -20.0, 20.0, -0.2, 3.8)   # x0 x1 y0 y1 z0 z1 of the planning volume (= the mapping node's global map)
    resolution_m: float = 0.10
    footprint_radius_m: float = 0.387
    body_half_height_m: float = 0.20      # vertical half extent of the vehicle (legs below, propeller plane above)
    safety_margin_m: float = 0.10
    z_min_m: float = 0.45                 # flight height band (absolute map z; the floor and ceiling slabs are not in the occupied set)
    z_max_m: float = 2.5
    flight_altitude_m: float = 1.0        # preferred height: most samples are drawn here
    level_sample_fraction: float = 0.7    # share of the random samples drawn at flight_altitude_m
    rrt_min_distance_m: float = 0.3       # step of the greedy extension (must be larger than a voxel)
    rrt_max_runtime_s: float = 1.5        # time budget of one search
    rrt_prune_iterations: int = 150       # level-1 pruning attempts
    sample_margin_m: float = 6.0          # samples are drawn in the start/goal bounding box grown by this much
    edge_check_step_m: float = 0.05       # collision sampling along an edge (half a voxel)
    goal_snap_m: float = 0.8              # a goal inside an inflated obstacle moves to the nearest free cell within this distance
    seed: int = 1


@dataclass
class Plan3D:
    ok: bool
    code: str                     # OK | START_BLOCKED | GOAL_BLOCKED | GOAL_OUTSIDE | NO_PATH
    reason: str
    waypoints: list               # [(x, y, z), ...] start .. goal
    length_m: float = 0.0
    nodes: int = 0                # tree nodes created
    planning_ms: float = 0.0
    straight: bool = False        # the direct line was free (no tree was grown)
    goal_used: tuple = None


class OccupancyWorld:
    """Occupied voxels of the whole area + their inflation by the vehicle body. Rebuilt from point sets (voxel centres); nothing is accumulated here:
    the mapping node owns the persistent map."""
    def __init__(self, cfg: Rrt3DConfig):
        self.cfg = cfg; b = cfg.bounds_m; self.res = float(cfg.resolution_m)
        self.origin = np.array([b[0], b[2], b[4]], float)
        self.shape = tuple(int(round((b[2 * i + 1] - b[2 * i]) / self.res)) for i in range(3))
        self.occ = np.zeros(self.shape, bool); self.blocked = np.zeros(self.shape, bool)
        self.r_inf = cfg.footprint_radius_m + cfg.safety_margin_m + 0.5 * self.res          # + half a voxel: an obstacle is only known to one cell
        self.zscale = max(cfg.footprint_radius_m / max(cfg.body_half_height_m, 1e-3), 1.0)  # the body is wide and short: vertical distance counts this much more
        self.n_occ = 0

    def index(self, P):
        return np.floor((np.asarray(P, float) - self.origin) / self.res).astype(np.int64)

    def set_occupied(self, *point_sets):
        """Replace the occupied set by the union of the given (N,3) arrays of points and inflate it. Returns the number of occupied voxels."""
        occ = np.zeros(self.shape, bool)
        for P in point_sets:
            if P is None or len(P) == 0:
                continue
            I = self.index(P); ok = ((I >= 0) & (I < np.array(self.shape))).all(1); I = I[ok]
            occ[I[:, 0], I[:, 1], I[:, 2]] = True
        self.occ = occ; self.n_occ = int(occ.sum()); blocked = np.zeros(self.shape, bool)
        if self.n_occ:
            pad = int(np.ceil(self.r_inf / self.res)) + 1                               # only the bounding box of what is occupied needs the distance transform
            nz = np.argwhere(occ); lo = np.maximum(nz.min(0) - pad, 0); hi = np.minimum(nz.max(0) + pad + 1, self.shape)
            sub = occ[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
            d = ndimage.distance_transform_edt(~sub, sampling=(self.res, self.res, self.res * self.zscale))
            blocked[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]] = d < self.r_inf
        self.blocked = blocked
        return self.n_occ

    def in_collision(self, P, start=None):
        """Per point: outside the volume / the flight band, or inside an inflated obstacle. Around `start` (the vehicle is physically there) inflation
        alone does not count, a really occupied voxel always does."""
        P = np.atleast_2d(np.asarray(P, float)); c = self.cfg
        I = self.index(P); inside = ((I >= 0) & (I < np.array(self.shape))).all(1) & (P[:, 2] >= c.z_min_m) & (P[:, 2] <= c.z_max_m)
        J = np.clip(I, 0, np.array(self.shape) - 1)
        b = self.blocked[J[:, 0], J[:, 1], J[:, 2]]
        if start is not None:
            near = np.linalg.norm(P - np.asarray(start, float), axis=1) < self.r_inf + self.res
            b = b & ~(near & ~self.occ[J[:, 0], J[:, 1], J[:, 2]])
            inside = inside | (near & ((I >= 0) & (I < np.array(self.shape))).all(1))    # a start slightly outside the band (take-off, hover dip) may still leave
        return b | ~inside

    def edge_free(self, a, b, start=None):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(int(np.ceil(np.linalg.norm(b - a) / self.cfg.edge_check_step_m)), 1)
        return not self.in_collision(a[None] + (b - a)[None] * np.linspace(0.0, 1.0, n + 1)[:, None], start).any()

    def first_blocked(self, a, b, start=None):
        """Fraction of the segment a->b that is free from a (1.0 = the whole segment)."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(int(np.ceil(np.linalg.norm(b - a) / self.cfg.edge_check_step_m)), 1)
        t = np.linspace(0.0, 1.0, n + 1); bad = self.in_collision(a[None] + (b - a)[None] * t[:, None], start)
        return 1.0 if not bad.any() else float(t[max(int(np.argmax(bad)) - 1, 0)])

    def path_free(self, W, start=None):
        return all(self.edge_free(a, b, start) for a, b in zip(W[:-1], W[1:]))

    def snap_free(self, p, radius):
        """Nearest collision-free voxel centre to p within `radius` (None if there is none)."""
        r = int(np.ceil(radius / self.res)); c = self.index(p); g = np.arange(-r, r + 1)
        D = np.stack(np.meshgrid(g, g, g, indexing='ij'), -1).reshape(-1, 3); C = (c[None] + D + 0.5) * self.res + self.origin
        d = np.linalg.norm(C - np.asarray(p, float), axis=1); ok = (d <= radius) & ~self.in_collision(C)
        return None if not ok.any() else C[np.argmin(np.where(ok, d, np.inf))]


class _Tree:
    def __init__(self, root, cap=4096):
        self.P = np.empty((cap, 3)); self.parent = np.empty(cap, np.int64); self.n = 0; self.add(root, -1)

    def add(self, p, parent):
        if self.n == len(self.P):
            self.P = np.vstack([self.P, np.empty_like(self.P)]); self.parent = np.concatenate([self.parent, np.empty_like(self.parent)])
        self.P[self.n] = p; self.parent[self.n] = parent; self.n += 1
        return self.n - 1

    def nearest(self, q):
        d = ((self.P[:self.n] - q) ** 2).sum(1); i = int(np.argmin(d))
        return i, float(np.sqrt(d[i]))

    def branch(self, i):
        out = []
        while i >= 0:
            out.append(self.P[i].copy()); i = int(self.parent[i])
        return out


class RrtConnect3D:
    def __init__(self, cfg: Rrt3DConfig = None):
        self.cfg = cfg or Rrt3DConfig(); self.rng = np.random.default_rng(self.cfg.seed)

    def _extend(self, world, tree, q, start):
        """Greedy 'connect': from the tree node nearest to q, step toward q in rrt_min_distance steps until q is reached or the way is blocked.
        Returns (index of the last node added or of the nearest node, reached q?)."""
        c = self.cfg; i, d = tree.nearest(q)
        if d < 1e-6:
            return i, True
        a = tree.P[i].copy(); f = world.first_blocked(a, q, start); reach = f * d
        n = int(reach / c.rrt_min_distance_m); u = (q - a) / d
        for k in range(1, n + 1):
            i = tree.add(a + u * (k * c.rrt_min_distance_m), i)
        if f >= 1.0:
            return (tree.add(q, i) if d - n * c.rrt_min_distance_m > 1e-6 else i), True
        return i, False

    def _sample(self, lo, hi):
        c = self.cfg; q = lo + self.rng.random(3) * (hi - lo)
        if self.rng.random() < c.level_sample_fraction:
            q[2] = c.flight_altitude_m
        return q

    def prune(self, world, W, start=None):
        """Two-level pruning (see the module docstring). W: list of points; returns a shorter list with the same end points."""
        W = [np.asarray(w, float) for w in W]
        for _ in range(self.cfg.rrt_prune_iterations):                      # level 1: random shortcuts between random points on two different edges
            if len(W) < 3:
                break
            ia = int(self.rng.integers(0, len(W) - 2)); ib = int(self.rng.integers(ia + 1, len(W) - 1))
            sa, sb = self.rng.uniform(0.2, 0.8, 2)
            A = (1 - sa) * W[ia] + sa * W[ia + 1]; B = (1 - sb) * W[ib] + sb * W[ib + 1]
            if world.edge_free(A, B, start):
                W = W[:ia + 1] + [A, B] + W[ib + 1:]
        out = [W[0]]; p = 0                                                 # level 2: from each kept waypoint jump to the farthest one it can see
        while p < len(W) - 1:
            nxt = p + 1
            for j in range(len(W) - 1, p + 1, -1):
                if world.edge_free(W[p], W[j], start):
                    nxt = j; break
            out.append(W[nxt]); p = nxt
        return out

    def plan(self, world: OccupancyWorld, start, goal):
        t0 = time.perf_counter(); c = self.cfg
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        ms = lambda: (time.perf_counter() - t0) * 1e3
        b = c.bounds_m
        if not (b[0] <= goal[0] <= b[1] and b[2] <= goal[1] <= b[3]):
            return Plan3D(False, 'GOAL_OUTSIDE', 'goal outside the planning volume %s' % (tuple(b[:4]),), [], planning_ms=ms())
        I = world.index(start)
        if ((I >= 0) & (I < np.array(world.shape))).all() and world.occ[tuple(I)]:
            return Plan3D(False, 'START_BLOCKED', 'the vehicle position is inside an occupied voxel', [], planning_ms=ms())
        goal_used = goal.copy()
        if world.in_collision(goal)[0]:
            g = world.snap_free(goal, c.goal_snap_m)
            if g is None:
                return Plan3D(False, 'GOAL_BLOCKED', 'goal is inside an (inflated) obstacle or outside the flight band and no free point is within %.1f m' % c.goal_snap_m, [], planning_ms=ms())
            goal_used = g
        done = lambda W, nodes, straight: Plan3D(True, 'OK', '', [tuple(float(v) for v in w) for w in W], float(sum(np.linalg.norm(q - p) for p, q in zip(W[:-1], W[1:]))),
                                                 nodes, ms(), straight, tuple(float(v) for v in goal_used))
        if world.edge_free(start, goal_used, start):
            return done([start, goal_used], 0, True)
        lo = np.maximum(np.minimum(start, goal_used) - c.sample_margin_m, [b[0], b[2], c.z_min_m]); hi = np.minimum(np.maximum(start, goal_used) + c.sample_margin_m, [b[1], b[3], c.z_max_m])
        lo[2], hi[2] = c.z_min_m, c.z_max_m
        Ta, Tb = _Tree(start), _Tree(goal_used); a_is_start = True; link = None
        while time.perf_counter() - t0 < c.rrt_max_runtime_s:
            q = self._sample(lo, hi)
            ia, _ = self._extend(world, Ta, q, start)                       # grow one tree toward the sample ...
            ib, reached = self._extend(world, Tb, Ta.P[ia].copy(), start)   # ... and the other tree toward the new end of the first
            if reached:
                link = (ia, ib); break
            Ta, Tb = Tb, Ta; a_is_start = not a_is_start
        nodes = Ta.n + Tb.n
        if link is None:
            return Plan3D(False, 'NO_PATH', 'no collision-free route found in %.1f s (%d tree nodes)' % (c.rrt_max_runtime_s, nodes), [], nodes=nodes, planning_ms=ms())
        A, B = Ta.branch(link[0]), Tb.branch(link[1])                       # A: link -> root of Ta, B: link -> root of Tb
        W = (A[::-1] + B[1:]) if a_is_start else (B[::-1] + A[1:])
        return done(self.prune(world, W, start), nodes, False)


def project_on_path(W, p):
    """Closest point on the polyline W to p -> (distance, index of the segment, point)."""
    W = np.asarray(W, float); p = np.asarray(p, float); A, B = W[:-1], W[1:]; d = B - A
    t = np.clip(((p - A) * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
    C = A + t[:, None] * d; e = np.linalg.norm(C - p, axis=1); j = int(np.argmin(e))
    return float(e[j]), j, C[j]
