"""Planning grid built from the 3D voxel map snapshot (pure numpy/scipy, no ROS).

Rules (Level 9):
* Occupied cells (including the glass PROHIBITED layer) are inflated by the physical footprint + safety margin. Inflation is anisotropic: the body is wide
  (footprint radius 0.387 m = motor radius + propeller radius, from config) but short (half height), so vertical distances count more.
* Unknown space is NOT free. With unknown_policy 'blocked' (default) unknown cells are inflated like obstacles; everything outside the window counts as unknown.
  The drone's own start bubble is exempt from the UNKNOWN inflation only (the vehicle is physically there), never from occupied cells.
  unknown_policy 'free' exists for exploration experiments and must never be used for flight.
* Flight height band: cells outside [z_min, z_max] (absolute map z) are blocked.
* Clearance cost: cells close to occupied space cost more (soft preference for wide margins)."""
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


@dataclass
class PlannerConfig:
    planning_resolution_m: float = 0.2
    footprint_radius_m: float = 0.387       # from drone_three.yaml (motor radius + propeller radius) - never retyped by callers
    body_half_height_m: float = 0.20        # [ASSUMED] legs 0.17 below base_link + propeller plane above
    safety_margin_m: float = 0.10           # [ASSUMED]
    quantization_allowance: bool = True     # add half a planning cell to the inflation radius: obstacles are known only to one cell, and distances are measured between cell centres
    unknown_policy: str = 'blocked'         # blocked | free
    z_min_m: float = 0.5                    # [ASSUMED] flight band (absolute map z; floor at 0)
    z_max_m: float = 2.5
    clearance_pref_m: float = 0.5           # extra distance beyond the inflation radius over which the soft cost decays
    clearance_weight: float = 2.0
    heuristic_weight: float = 1.0           # 1 = optimal (A*); > 1 = weighted A*
    max_expansions: int = 400_000
    smoothing: bool = True
    approach_unreachable_goal: bool = False # goal unobserved/blocked/disconnected: plan (result PARTIAL) to the closest reachable observed free point instead; re-planned as the map grows
    approach_min_progress_m: float = 0.5    # the approach point must be at least this much closer to the goal than the start, else the failure stands


@dataclass
class PlanningGrid:
    res: float
    origin: np.ndarray                      # map-frame minimum corner of cell (0,0,0)
    blocked: np.ndarray                     # bool (nx,ny,nz)
    cost: np.ndarray                        # float32 per-cell traversal multiplier (>= 1), meaningful where not blocked
    occ_dist: np.ndarray                    # float32 metres (anisotropy-corrected) to the nearest OCCUPIED cell centre
    states: np.ndarray                      # uint8 block states 0/1/2 at planning resolution
    cfg: PlannerConfig = None
    inflation_radius_m: float = 0.0
    unk_dist: np.ndarray = None             # float32 metres to the nearest UNKNOWN cell / outside the window (inf if unknown_policy is free)

    @property
    def shape(self):
        return self.blocked.shape

    def world_to_cell(self, p):
        return tuple(int(v) for v in np.floor((np.asarray(p, float) - self.origin) / self.res))

    def cell_to_world(self, c):
        return self.origin + (np.asarray(c, float) + 0.5) * self.res

    def in_bounds(self, c):
        return all(0 <= c[i] < self.blocked.shape[i] for i in range(3))


def _downsample(states, f):
    nx, ny, nz = (s // f * f for s in states.shape)
    s = states[:nx, :ny, :nz].reshape(nx // f, f, ny // f, f, nz // f, f)
    occ = (s == OCCUPIED).any(axis=(1, 3, 5))
    unk = (s == UNKNOWN).any(axis=(1, 3, 5))
    out = np.full(occ.shape, FREE, np.uint8)
    out[unk] = UNKNOWN
    out[occ] = OCCUPIED                          # occupied wins over unknown wins over free
    return out


def _edt(mask_obstacle, res, zscale):
    """Distance (m, anisotropy-corrected) from every cell to the nearest True cell of mask_obstacle. All-False -> +inf."""
    if not mask_obstacle.any():
        return np.full(mask_obstacle.shape, np.inf, np.float32)
    return ndimage.distance_transform_edt(~mask_obstacle, sampling=(res, res, res * zscale)).astype(np.float32)


def build_grid(states, origin, res, cfg: PlannerConfig, start_xyz=None):
    """states: uint8 (nx,ny,nz) from /mapping/voxel_grid; origin: map-frame min corner; res: voxel size. Returns PlanningGrid."""
    f = max(int(round(cfg.planning_resolution_m / res)), 1)
    st = _downsample(np.asarray(states, np.uint8), f)
    pres = res * f
    if start_xyz is not None:
        # The cell that holds the vehicle's own reference point cannot be an obstacle (the vehicle is in it). It is UNKNOWN whenever any of its 2x2x2 voxels is unobserved, which is
        # common (camera blind near field, narrow vertical FOV) and made every plan fail with START_BLOCKED. Only this one cell is cleared, and only from UNKNOWN: OCCUPIED stays.
        cs = tuple(int(v) for v in np.floor((np.asarray(start_xyz, float) - np.asarray(origin, float)) / pres))
        if all(0 <= cs[i] < st.shape[i] for i in range(3)) and st[cs] == UNKNOWN:
            st[cs] = FREE
    zscale = max(cfg.footprint_radius_m / max(cfg.body_half_height_m, 1e-3), 1.0)     # vertical distance counts this much more
    r_inf = cfg.footprint_radius_m + cfg.safety_margin_m + (0.5 * pres if cfg.quantization_allowance else 0.0)
    occ = st == OCCUPIED
    d_occ = _edt(occ, pres, zscale)
    blocked = d_occ < r_inf
    if start_xyz is not None:
        # The vehicle is physically at the start: cells inside its own footprint that are merely INFLATION (not occupied/unknown cells) are not an obstacle, so the
        # planner can plan an escape path when the drone hovers close to a wall. Raw occupied cells always stay blocked.
        c0 = (np.asarray(start_xyz, float) - np.asarray(origin, float)) / pres
        ii, jj, kk = np.indices(st.shape)
        d0 = np.sqrt(((ii + 0.5 - c0[0]) * pres) ** 2 + ((jj + 0.5 - c0[1]) * pres) ** 2 + ((kk + 0.5 - c0[2]) * pres * zscale) ** 2)
        blocked &= ~((d0 < r_inf + pres) & (st == FREE))
    d_unk = None
    if cfg.unknown_policy == 'blocked':
        unk = st == UNKNOWN
        pad = np.pad(unk, 1, mode='constant', constant_values=True)                    # outside the window is unknown
        d_unk = _edt(pad, pres, zscale)[1:-1, 1:-1, 1:-1]
        bu = d_unk < r_inf
        if start_xyz is not None:                                                      # start bubble: exempt from UNKNOWN inflation only
            c = (np.asarray(start_xyz, float) - np.asarray(origin, float)) / pres
            ii, jj, kk = np.indices(st.shape)
            dd = np.sqrt(((ii + 0.5 - c[0]) * pres) ** 2 + ((jj + 0.5 - c[1]) * pres) ** 2 + ((kk + 0.5 - c[2]) * pres * zscale) ** 2)
            bu &= ~(dd < r_inf + pres)
            bu &= ~((st != UNKNOWN) & (dd < r_inf + pres))
            # the unknown CELLS themselves right at the start are not traversable, only their inflation is exempted
            bu |= (unk & (dd < r_inf + pres))
        blocked |= bu
    elif cfg.unknown_policy != 'free':
        raise ValueError('unknown_policy must be blocked or free')
    zc = origin[2] + (np.arange(st.shape[2]) + 0.5) * pres
    band = (zc >= cfg.z_min_m) & (zc <= cfg.z_max_m)
    blocked |= ~band[None, None, :]
    d_inf = r_inf
    pen = np.clip((cfg.clearance_pref_m + d_inf - d_occ) / max(cfg.clearance_pref_m, 1e-6), 0.0, 1.0)
    cost = (1.0 + cfg.clearance_weight * pen).astype(np.float32)
    if d_unk is None:
        d_unk = np.full(st.shape, np.inf, np.float32)
    return PlanningGrid(pres, np.asarray(origin, float), blocked, cost, d_occ, st, cfg, r_inf, d_unk)
