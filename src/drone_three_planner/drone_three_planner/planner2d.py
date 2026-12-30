"""2D navigation core (pure numpy/scipy, no ROS): persistent global 2D occupancy map + A* at a fixed flight height.

Why (user decision 2026-11-10): the drone flies at ONE height (1.0 m). Navigation and exploration run on a 2D map of that height band, so a goal can
be set in RViz on the 2D map, including in unexplored space. The 3D voxel map, the moving-object tracks and the glass layer are used by the LOCAL
planner only, for obstacle / dynamic-obstacle / glass avoidance along the 2D path.

Global map: the mapping node's /map is a 2D grid of the drone's height band but only inside its 12 x 12 m window. GlobalMap2D keeps a fixed-size grid
of the whole area: every newly observed cell overwrites the stored value (latest observation wins), UNKNOWN never overwrites. Cells near a confirmed
MOVING track are not written as occupied (a walking person must not leave a wall behind); they can still be written free.

Planning (A*, 8-connected, on a coarser planning grid):
* occupied cells are inflated by footprint radius + margin + half a planning cell -> blocked;
* UNKNOWN cells are traversable at a higher cost (unknown_cost): the planner may head into unexplored space. Safety there comes from the local planner,
  which only flies through what the cameras have actually seen (its stop-before-unknown invariant is unchanged);
* a soft clearance cost keeps paths away from walls;
* the start may lie inside inflation (hovering near a wall): inflation-only cells in the start bubble are passable, occupied cells never;
* a goal inside inflation is moved to the nearest passable cell within goal_snap_m, otherwise GOAL_BLOCKED.
"""
import copy
import heapq
import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

OG_FREE, OG_OCC, OG_UNKNOWN = 0, 100, -1
UNK, FREE, OCC = 0, 1, 2                       # internal cell states


@dataclass
class Nav2DConfig:
    resolution_m: float = 0.10                 # global map cell (same as the mapping node's /map)
    bounds_m: tuple = (-20.0, 20.0, -20.0, 20.0)   # [ASSUMED] x_min x_max y_min y_max of the global map (map frame)
    planning_resolution_m: float = 0.20
    footprint_radius_m: float = 0.387
    safety_margin_m: float = 0.10
    quantization_allowance: bool = True
    unknown_cost: float = 3.0                  # traversal multiplier for unknown cells (1 = as free; larger = prefer known free space)
    clearance_pref_m: float = 0.5
    clearance_weight: float = 2.0
    goal_snap_m: float = 0.8
    pierce_small_obstacle_cells: int = 40      # fallback tier (see plan()): when NO route exists, retry with occupied clusters of at most this many map cells (0.1 m) cleared. 0 = off
    max_expansions: int = 300_000
    flight_altitude_m: float = 1.0             # [USER] every waypoint is published at this height
    dynamic_exclusion_m: float = 0.4           # occupied observations within (track radius + this) of a confirmed moving track are not stored


class GlobalMap2D:
    def __init__(self, cfg: Nav2DConfig):
        self.cfg = cfg; x0, x1, y0, y1 = cfg.bounds_m; r = cfg.resolution_m
        self.origin = np.array([x0, y0], float)
        self.shape = (int(round((x1 - x0) / r)), int(round((y1 - y0) / r)))     # (nx, ny), index [ix, iy]
        self.s = np.zeros(self.shape, np.uint8)
        self.updates = 0

    def update(self, grid_rows_y_cols_x, origin_xy, res, dynamic=None):
        """grid: int8 OccupancyGrid data reshaped (height=ny, width=nx) with -1/0/100. dynamic: list of (x, y, radius) of confirmed moving tracks."""
        if abs(res - self.cfg.resolution_m) > 1e-6:
            raise ValueError('local /map resolution %.3f != global %.3f' % (res, self.cfg.resolution_m))
        g = np.asarray(grid_rows_y_cols_x).T                                  # -> [ix, iy]
        off = np.round((np.asarray(origin_xy, float) - self.origin) / res).astype(int)
        lo = np.maximum(off, 0); hi = np.minimum(off + g.shape, self.shape)
        if np.any(hi <= lo):
            return 0
        sub = g[lo[0] - off[0]:hi[0] - off[0], lo[1] - off[1]:hi[1] - off[1]]
        dst = self.s[lo[0]:hi[0], lo[1]:hi[1]]
        occ = sub >= 50; free = (sub >= 0) & (sub < 50)
        if dynamic:
            ii, jj = np.indices(sub.shape)
            X = self.origin[0] + (ii + lo[0] + 0.5) * res; Y = self.origin[1] + (jj + lo[1] + 0.5) * res
            for (dx, dy, rad) in dynamic:
                occ &= np.hypot(X - dx, Y - dy) > rad + self.cfg.dynamic_exclusion_m
        dst[free] = FREE; dst[occ] = OCC
        self.updates += 1
        return int(free.sum() + occ.sum())

    def to_occupancy(self):
        """int8 row-major (ny, nx) for nav_msgs/OccupancyGrid."""
        out = np.full(self.shape, OG_UNKNOWN, np.int8); out[self.s == FREE] = OG_FREE; out[self.s == OCC] = OG_OCC
        return out.T.copy()

    def world_to_cell(self, xy):
        return tuple(int(v) for v in np.floor((np.asarray(xy, float)[:2] - self.origin) / self.cfg.resolution_m))

    def cell_center(self, c):
        return self.origin + (np.asarray(c, float) + 0.5) * self.cfg.resolution_m


@dataclass
class Plan2D:
    ok: bool
    code: str                                  # OK | NO_MAP | START_OUTSIDE | GOAL_OUTSIDE | START_BLOCKED | GOAL_BLOCKED | NO_PATH
    reason: str
    waypoints: list                            # [(x, y, z)] at flight altitude
    length_m: float = 0.0
    expanded: int = 0
    unknown_fraction: float = 0.0              # share of the path length through unknown cells
    goal_used: tuple = None
    cleared_cells: int = 0                     # > 0: this route exists only after small occupied clusters (stale trails / thin clutter) were cleared (fallback tier)


class PlanGrid2D:
    def __init__(self, gm: GlobalMap2D, cfg: Nav2DConfig, extra_occ_xy=None):
        f = max(int(round(cfg.planning_resolution_m / cfg.resolution_m)), 1)
        s = gm.s; nx, ny = s.shape[0] // f * f, s.shape[1] // f * f
        b = s[:nx, :ny].reshape(nx // f, f, ny // f, f)
        occ = (b == OCC).any(axis=(1, 3)); free = (b == FREE).any(axis=(1, 3)) & ~occ
        if extra_occ_xy is not None and len(extra_occ_xy):            # temporary overlay (current glass detections): blocked now, never stored in the map
            c = np.floor((np.asarray(extra_occ_xy, float)[:, :2] - gm.origin) / (cfg.resolution_m * f)).astype(int)
            k = (c[:, 0] >= 0) & (c[:, 0] < occ.shape[0]) & (c[:, 1] >= 0) & (c[:, 1] < occ.shape[1])
            occ = occ.copy(); occ[c[k, 0], c[k, 1]] = True; free &= ~occ
        st = np.full(occ.shape, UNK, np.uint8); st[free] = FREE; st[occ] = OCC
        self.res = cfg.resolution_m * f; self.origin = gm.origin.copy(); self.st = st; self.cfg = cfg
        self.r_inf = cfg.footprint_radius_m + cfg.safety_margin_m + (0.5 * self.res if cfg.quantization_allowance else 0.0)
        self.d_occ = ndimage.distance_transform_edt(~occ) * self.res if occ.any() else np.full(occ.shape, 1e9)
        self.blocked = self.d_occ < self.r_inf
        pen = np.clip((cfg.clearance_pref_m + self.r_inf - self.d_occ) / max(cfg.clearance_pref_m, 1e-6), 0.0, 1.0)
        self.cost = (1.0 + cfg.clearance_weight * pen) * np.where(st == UNK, cfg.unknown_cost, 1.0)

    def cell(self, xy):
        return tuple(int(v) for v in np.floor((np.asarray(xy, float)[:2] - self.origin) / self.res))

    def center(self, c):
        return self.origin + (np.asarray(c, float) + 0.5) * self.res

    def inside(self, c):
        return 0 <= c[0] < self.st.shape[0] and 0 <= c[1] < self.st.shape[1]


def _line_free(pg: PlanGrid2D, blocked, a, b):
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) * 2 + 1
    for t in np.linspace(0.0, 1.0, n):
        c = (int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t)))
        if blocked[c]:
            return False
    return True


def _cost_of_line(pg, a, b):
    """Mean traversal multiplier along a straight cell segment (used so shortcuts never hide an expensive unknown stretch)."""
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
    cs = [pg.cost[int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t))] for t in np.linspace(0, 1, n)]
    return float(np.mean(cs))


def _without_small_obstacles(gm: GlobalMap2D, max_cells: int):
    """Copy of the map with every occupied cluster of <= max_cells cells set to UNKNOWN, or None when there is no such cluster. Walls and other large structures are
    clusters of hundreds of cells and stay; what goes is what a moving person leaves behind in the static map and thin clutter (a few cells)."""
    lab, n = ndimage.label(gm.s == OCC, structure=np.ones((3, 3), int))
    if n == 0:
        return None, 0
    small = np.bincount(lab.ravel()) <= max_cells; small[0] = False
    mask = small[lab]
    if not mask.any():
        return None, 0
    g2 = copy.copy(gm); g2.s = gm.s.copy(); g2.s[mask] = UNK
    return g2, int(mask.sum())


def plan(gm: GlobalMap2D, cfg: Nav2DConfig, start_xy, goal_xy, extra_occ_xy=None) -> Plan2D:
    """Plan to ANY goal: the normal plan first (unchanged). Only when it finds no route (NO_PATH / GOAL_BLOCKED) retry once with small occupied clusters cleared
    (2026-11-17: a walking person's trail stored in the static map closed a doorway the drone had just flown through, and every goal behind it failed). The retry
    is optimistic on purpose; the local planner still only flies through what the cameras see and brakes before a real obstacle, which also re-marks it in the map."""
    r = _plan_once(gm, cfg, start_xy, goal_xy, extra_occ_xy)
    if r.ok or r.code not in ('NO_PATH', 'GOAL_BLOCKED') or cfg.pierce_small_obstacle_cells <= 0:
        return r
    g2, cleared = _without_small_obstacles(gm, cfg.pierce_small_obstacle_cells)
    if g2 is None:
        return r
    r2 = _plan_once(g2, cfg, start_xy, goal_xy, extra_occ_xy)
    if not r2.ok:
        return r
    r2.cleared_cells = cleared
    return r2


def _plan_once(gm: GlobalMap2D, cfg: Nav2DConfig, start_xy, goal_xy, extra_occ_xy=None) -> Plan2D:
    if gm.updates == 0:
        return Plan2D(False, 'NO_MAP', 'no 2D map received yet', [])
    if extra_occ_xy is not None and len(extra_occ_xy):
        # The vehicle is physically at the start: a glass/no-go overlay that covers it must not make the start 'occupied' (2026-11-10: the drone hovered inside the
        # slab of the free-standing glass panel and had no way out). Overlay points within the start bubble are dropped; everything beyond stays blocked, so the
        # route still leaves the zone only through cells outside the slab.
        d = np.hypot(np.asarray(extra_occ_xy, float)[:, 0] - start_xy[0], np.asarray(extra_occ_xy, float)[:, 1] - start_xy[1])
        extra_occ_xy = np.asarray(extra_occ_xy, float)[d > cfg.footprint_radius_m + cfg.safety_margin_m + 0.3]
    pg = PlanGrid2D(gm, cfg, extra_occ_xy)
    s, g = pg.cell(start_xy), pg.cell(goal_xy)
    if not pg.inside(s):
        return Plan2D(False, 'START_OUTSIDE', 'start outside the global map bounds', [])
    if not pg.inside(g):
        return Plan2D(False, 'GOAL_OUTSIDE', 'goal outside the global map bounds %s' % (cfg.bounds_m,), [])
    if pg.st[s] == OCC:
        return Plan2D(False, 'START_BLOCKED', 'start cell is occupied', [])
    blocked = pg.blocked.copy()
    # start bubble: the vehicle is physically here, inflation-only cells around it are passable (escape from a wall), occupied cells never
    ii, jj = np.indices(blocked.shape)
    bub = np.hypot((ii - s[0]) * pg.res, (jj - s[1]) * pg.res) < pg.r_inf + pg.res
    blocked &= ~(bub & (pg.st != OCC))
    goal_used = goal_xy
    if blocked[g]:
        ok = ~blocked
        d = np.hypot((ii - g[0]) * pg.res, (jj - g[1]) * pg.res); d[~ok] = np.inf
        k = np.unravel_index(int(np.argmin(d)), d.shape)
        if not np.isfinite(d[k]) or d[k] > cfg.goal_snap_m:
            return Plan2D(False, 'GOAL_BLOCKED', 'goal is inside an (inflated) obstacle and no passable cell is within %.1f m' % cfg.goal_snap_m, [])
        g = (int(k[0]), int(k[1])); goal_used = tuple(pg.center(g))
    # A* (8-connected, octile heuristic scaled by the minimum cost 1.0 => admissible)
    nb = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
    h = lambda c: math.hypot(c[0] - g[0], c[1] - g[1])
    gs = {s: 0.0}; came = {}; openh = [(h(s), 0.0, s)]; closed = set(); n = 0
    nxg, nyg = blocked.shape
    while openh:
        f, gc, c = heapq.heappop(openh)
        if c in closed:
            continue
        if c == g:
            break
        closed.add(c); n += 1
        if n > cfg.max_expansions:
            return Plan2D(False, 'NO_PATH', 'search limit reached (%d expansions)' % n, [], expanded=n)
        for dx, dy, w in nb:
            q = (c[0] + dx, c[1] + dy)
            if not (0 <= q[0] < nxg and 0 <= q[1] < nyg) or blocked[q] or q in closed:
                continue
            if dx and dy and (blocked[c[0] + dx, c[1]] or blocked[c[0], c[1] + dy]):
                continue                                                     # no corner cutting
            ng = gc + w * 0.5 * (pg.cost[c] + pg.cost[q])
            if ng < gs.get(q, 1e18):
                gs[q] = ng; came[q] = c; heapq.heappush(openh, (ng + h(q), ng, q))
    if g not in gs:
        return Plan2D(False, 'NO_PATH', 'no path to the goal through free or unexplored space (expanded %d)' % n, [], expanded=n)
    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    cells.reverse()
    # shortcut smoothing: line of sight through passable cells, and never across a stretch that is markedly more expensive (unknown) than the cells it replaces
    out = [cells[0]]; i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1:
            if _line_free(pg, blocked, cells[i], cells[j]) and _cost_of_line(pg, cells[i], cells[j]) <= 1.05 * np.mean([pg.cost[c] for c in cells[i:j + 1]]):
                break
            j -= 1
        out.append(cells[j]); i = j
    z = cfg.flight_altitude_m
    W = [(float(start_xy[0]), float(start_xy[1]), z)] + [(float(p[0]), float(p[1]), z) for p in (pg.center(c) for c in out[1:])]
    W[-1] = (float(goal_used[0]), float(goal_used[1]), z)                       # end exactly at the (possibly snapped) goal
    gcell = pg.cell(goal_used)
    while len(W) > 2 and _line_free(pg, blocked, pg.cell(W[-3][:2]), gcell):     # no dog-leg via a cell centre next to the goal when the goal itself is in line of sight
        W.pop(-2)
    L = float(sum(math.dist(a[:2], b[:2]) for a, b in zip(W[:-1], W[1:])))
    unk = float(np.mean([pg.st[c] == UNK for c in cells])) if cells else 0.0
    return Plan2D(True, 'OK', '', W, length_m=L, expanded=n, unknown_fraction=unk, goal_used=tuple(goal_used))


def frontiers(gm: GlobalMap2D, cfg: Nav2DConfig, min_cells=8):
    """Frontier clusters on the global map: FREE cells with an UNKNOWN 4-neighbour. Returns list of dict(n, centroid(x,y), goal(x,y)) where `goal` is
    the frontier cell with the most clearance from occupied cells (>= the inflation radius), or the centroid's nearest passable frontier cell."""
    s = gm.s; free = s == FREE; unk = s == UNK; occ = s == OCC
    st4 = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool)
    fr = free & ndimage.binary_dilation(unk, structure=st4)
    lab, n = ndimage.label(fr, structure=np.ones((3, 3), bool))
    if n == 0:
        return []
    r = cfg.resolution_m
    d_occ = ndimage.distance_transform_edt(~occ) * r if occ.any() else np.full(s.shape, 1e9)
    r_inf = cfg.footprint_radius_m + cfg.safety_margin_m
    out = []
    for k in range(1, n + 1):
        idx = np.argwhere(lab == k)
        if len(idx) < min_cells:
            continue
        ok = d_occ[idx[:, 0], idx[:, 1]] >= r_inf
        if not ok.any():
            continue
        c = idx.mean(0); cand = idx[ok]
        best = cand[np.argmin(np.linalg.norm(cand - c, axis=1))]
        out.append(dict(n=int(len(idx)), centroid=tuple(gm.origin + (c + 0.5) * r), goal=tuple(gm.origin + (best + 0.5) * r)))
    return out
