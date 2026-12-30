"""Global 3D planner facade: validates start/goal, builds the planning grid, runs A* / weighted A* / D* Lite, smooths and time-parameterises the path.
Failures return a specific code (never a path through blocked space) - see PlanStatus.msg."""
import time
from dataclasses import dataclass, field

import numpy as np

from .grid import FREE, OCCUPIED, UNKNOWN, PlannerConfig, build_grid
from .profile import Limits, shortcut, speed_profile, corner_radii, segment_free
from .search import DStarLite, Searcher, astar

OK, NO_MAP, STALE_MAP, NO_POSE, START_BLOCKED, GOAL_BLOCKED, GOAL_UNKNOWN, GOAL_OUTSIDE_WINDOW, NO_PATH, BAD_CONFIG, PARTIAL = range(11)
NAMES = ['OK', 'NO_MAP', 'STALE_MAP', 'NO_POSE', 'START_BLOCKED', 'GOAL_BLOCKED', 'GOAL_UNKNOWN', 'GOAL_OUTSIDE_WINDOW', 'NO_PATH', 'BAD_CONFIG', 'PARTIAL']
FLYABLE = (OK, PARTIAL)       # PARTIAL: a complete collision-free path through OBSERVED free space, but to an approach point, not to the goal


@dataclass
class PlanResult:
    code: int = NO_PATH
    reason: str = ''
    algorithm: str = ''
    waypoints: list = field(default_factory=list)       # smoothed polyline (map frame, start..goal)
    cells_path: list = field(default_factory=list)      # raw grid path (cell centres)
    speeds: np.ndarray = None
    times: np.ndarray = None
    expanded: int = 0
    ms: float = 0.0
    length_m: float = 0.0
    min_clearance_m: float = float('inf')
    min_corner_radius_m: float = float('inf')
    incremental: bool = False
    grid: object = None

    approach: np.ndarray = None                         # PARTIAL only: the intermediate point actually planned to

    @property
    def ok(self):
        return self.code == OK

    @property
    def flyable(self):
        return self.code in FLYABLE


def validate_endpoints(grid, start, goal, cfg):
    """Returns (code, reason, start_cell, goal_cell)."""
    sc, gc = grid.world_to_cell(start), grid.world_to_cell(goal)
    if not grid.in_bounds(sc):
        return START_BLOCKED, 'start outside the map window', sc, gc
    if not grid.in_bounds(gc):
        return GOAL_OUTSIDE_WINDOW, 'goal outside the map window', sc, gc
    zs = grid.origin[2] + (sc[2] + 0.5) * grid.res
    if zs < cfg.z_min_m or zs > cfg.z_max_m:
        return START_BLOCKED, 'start (z=%.2f m) is outside the flight height band [%.2f, %.2f]: not airborne or out of the allowed band' % (start[2], cfg.z_min_m, cfg.z_max_m), sc, gc
    st = grid.states[gc]
    if st == UNKNOWN and cfg.unknown_policy == 'blocked':
        return GOAL_UNKNOWN, 'goal cell is unobserved (unknown space is not free)', sc, gc
    if st == OCCUPIED:
        return GOAL_BLOCKED, 'goal cell is occupied or in a prohibited (glass) region', sc, gc
    if grid.blocked[gc]:
        zc = grid.origin[2] + (gc[2] + 0.5) * grid.res
        if zc < cfg.z_min_m or zc > cfg.z_max_m:
            return GOAL_BLOCKED, 'goal outside the flight height band', sc, gc
        return GOAL_BLOCKED, 'goal within the clearance radius of an obstacle or unknown space', sc, gc
    if grid.states[sc] == OCCUPIED:
        return START_BLOCKED, 'start cell is occupied', sc, gc
    return OK, '', sc, gc


def _finish(grid, cells, start, goal, limits, cfg, res: PlanResult):
    pts = [np.asarray(start, float)] + [grid.cell_to_world(c) for c in cells[1:-1]] + [np.asarray(goal, float)]
    res.cells_path = [grid.cell_to_world(c) for c in cells]
    res.waypoints = shortcut(grid, pts) if cfg.smoothing else pts
    res.speeds, res.times, seg = speed_profile(res.waypoints, limits)
    res.length_m = float(seg.sum())
    R = corner_radii(res.waypoints)
    res.min_corner_radius_m = float(R.min()) if len(R) else float('inf')
    # clearance along the smoothed path (anisotropy-corrected distance to the nearest OCCUPIED cell)
    mc = float('inf')
    for a, b in zip(res.waypoints[:-1], res.waypoints[1:]):
        n = max(int(np.ceil(np.linalg.norm(b - a) / (grid.res * 0.5))), 1)
        P = a[None, :] + (b - a)[None, :] * (np.arange(n + 1) / n)[:, None]
        idx = np.clip(np.floor((P - grid.origin) / grid.res).astype(int), 0, np.array(grid.blocked.shape) - 1)
        mc = min(mc, float(grid.occ_dist[idx[:, 0], idx[:, 1], idx[:, 2]].min()))
    res.min_clearance_m = mc
    res.code = OK


def approach_point(grid, sc, goal, min_progress_m):
    """The goal is not plannable (unobserved, inside an inflated obstacle, outside the window, or disconnected). Returns the cell centre, reachable from the start through
    NON-blocked (observed free, inflated) cells, that is closest to the goal, or None if it is not at least min_progress_m closer to the goal than the start is.
    Unknown space is still never entered: this only picks a different end point inside the observed free space."""
    from scipy import ndimage
    free = ~grid.blocked; free[sc] = True
    lab, _ = ndimage.label(free)                                          # 6-connected: a subset of what the 26-connected search can reach
    idx = np.argwhere(lab == lab[sc])
    W = grid.origin + (idx + 0.5) * grid.res
    d = np.linalg.norm(W - np.asarray(goal, float), axis=1)
    i = int(np.argmin(d)); d0 = float(np.linalg.norm(grid.cell_to_world(sc) - np.asarray(goal, float)))
    if d0 - d[i] < min_progress_m:
        return None
    return tuple(int(v) for v in idx[i])


def _approachable(code, why):
    """Goal failures that the approach mode handles. A goal outside the flight height band is an operator error and stays a failure."""
    return code in (GOAL_UNKNOWN, GOAL_BLOCKED, GOAL_OUTSIDE_WINDOW, NO_PATH) and 'height band' not in why


def _partial(grid, sc, start, goal, cfg, limits, out, why):
    """Replaces a goal failure by a PARTIAL plan to the approach point (cfg.approach_unreachable_goal). The reason keeps the original failure."""
    ac = approach_point(grid, sc, goal, cfg.approach_min_progress_m)
    if ac is None:
        out.reason = why + '; no observed free point is %.1f m closer to the goal' % cfg.approach_min_progress_m
        return False
    srch = Searcher(grid); srch.blocked[srch.topo.flat(sc)] = False
    cells, out.expanded = astar(srch, sc, ac, weight=1.0, max_expansions=cfg.max_expansions)
    if not cells:
        out.reason = why + '; approach point not reachable'
        return False
    a = grid.cell_to_world(ac)
    _finish(grid, cells, start, a, limits, cfg, out)
    out.code, out.approach = PARTIAL, a
    out.reason = '%s: flying to the closest observed point (%.1f, %.1f, %.1f), %.1f m from the goal' % (why, a[0], a[1], a[2], float(np.linalg.norm(a - np.asarray(goal, float))))
    return True


def plan_once(states, origin, res_m, start, goal, cfg: PlannerConfig, limits: Limits, algorithm='astar'):
    """One-shot plan from a voxel snapshot. algorithm: astar | weighted_astar | dstar_lite."""
    t0 = time.perf_counter()
    out = PlanResult(algorithm=algorithm)
    if algorithm not in ('astar', 'weighted_astar', 'dstar_lite'):
        out.code, out.reason = BAD_CONFIG, 'unknown algorithm %r' % algorithm
        return out
    grid = build_grid(states, origin, res_m, cfg, start_xyz=start)
    out.grid = grid
    code, why, sc, gc = validate_endpoints(grid, start, goal, cfg)
    if code != OK:
        out.code, out.reason = code, why
        if cfg.approach_unreachable_goal and _approachable(code, why):
            _partial(grid, sc, start, goal, cfg, limits, out, why)
        out.ms = (time.perf_counter() - t0) * 1e3
        return out
    srch = Searcher(grid)
    for c in [sc]:                                                       # the start cell itself is traversable (the vehicle is there), raw obstacles excluded above
        srch.blocked[srch.topo.flat(c)] = False
    if algorithm == 'dstar_lite':
        d = DStarLite(srch, sc, gc)
        ok = d.compute(cfg.max_expansions); cells = d.path() if ok else None; out.expanded = d.expanded
    else:
        w = cfg.heuristic_weight if algorithm == 'weighted_astar' else 1.0
        cells, out.expanded = astar(srch, sc, gc, weight=max(w, 1.0), max_expansions=cfg.max_expansions)
    if not cells:
        out.code, out.reason = NO_PATH, 'no collision-free path through observed free space (expanded %d)' % out.expanded
        if cfg.approach_unreachable_goal:
            _partial(grid, sc, start, goal, cfg, limits, out, out.reason)
    else:
        _finish(grid, cells, start, goal, limits, cfg, out)
    out.ms = (time.perf_counter() - t0) * 1e3
    return out


class IncrementalPlanner:
    """Keeps a D* Lite search between map updates: when the new snapshot has the same window (origin/shape) and the same goal, only changed cells are
    folded into the existing search and the (moved) start is updated; otherwise it plans from scratch. Falls back to a fresh search on any inconsistency."""
    def __init__(self, cfg: PlannerConfig, limits: Limits):
        self.cfg, self.limits = cfg, limits
        self.dstar = None; self.srch = None; self.grid = None; self.goal_cell = None; self.replans = 0

    def reset(self):
        self.dstar = None; self.srch = None; self.grid = None

    def plan(self, states, origin, res_m, start, goal):
        t0 = time.perf_counter()
        out = PlanResult(algorithm='dstar_lite')
        grid = build_grid(states, origin, res_m, self.cfg, start_xyz=start)
        out.grid = grid
        code, why, sc, gc = validate_endpoints(grid, start, goal, self.cfg)
        if code != OK:
            out.code, out.reason = code, why
            if self.cfg.approach_unreachable_goal and _approachable(code, why):
                _partial(grid, sc, start, goal, self.cfg, self.limits, out, why)
            out.ms = (time.perf_counter() - t0) * 1e3
            self.reset()
            return out
        same = (self.dstar is not None and self.grid is not None and gc == self.goal_cell and self.grid.blocked.shape == grid.blocked.shape
                and np.allclose(self.grid.origin, grid.origin) and abs(self.grid.res - grid.res) < 1e-9)
        if same:
            changed = np.argwhere((self.grid.blocked != grid.blocked) | (np.abs(self.grid.cost - grid.cost) > 1e-6) & ~grid.blocked)
            srch = self.srch
            pb = np.ones(tuple(s + 2 for s in grid.blocked.shape), bool); pb[1:-1, 1:-1, 1:-1] = grid.blocked
            pc = np.ones(pb.shape, np.float32); pc[1:-1, 1:-1, 1:-1] = grid.cost
            fb, fc = pb.ravel(), pc.ravel()
            idx = [srch.topo.flat(tuple(c)) for c in changed]
            for i in idx:
                srch.blocked[i] = bool(fb[i]); srch.cost[i] = float(fc[i])
            srch.blocked[srch.topo.flat(sc)] = False
            self.dstar.move_start(sc)
            self.dstar.update_cells([tuple(c) for c in changed] + [sc])
            n0 = self.dstar.expanded
            ok = self.dstar.compute(self.cfg.max_expansions)
            out.incremental = True; out.expanded = self.dstar.expanded - n0
        else:
            srch = Searcher(grid)
            srch.blocked[srch.topo.flat(sc)] = False
            self.dstar = DStarLite(srch, sc, gc); self.srch = srch; self.goal_cell = gc
            ok = self.dstar.compute(self.cfg.max_expansions); out.expanded = self.dstar.expanded
        self.grid = grid
        cells = self.dstar.path() if ok else None
        if not cells:
            out.code, out.reason = NO_PATH, 'no collision-free path through observed free space (expanded %d)' % out.expanded
            if self.cfg.approach_unreachable_goal:
                _partial(grid, sc, start, goal, self.cfg, self.limits, out, out.reason)
        else:
            _finish(grid, cells, start, goal, self.limits, self.cfg, out)
        self.replans += 1
        out.ms = (time.perf_counter() - t0) * 1e3
        return out
