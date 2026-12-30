"""Level 6: 2D occupancy grid DERIVED from the 3D voxel map (pure numpy, no ROS).

Rule for each 2D cell over the height band [z_lo, z_hi]: OCCUPIED if any voxel in the band column is occupied; else FREE if at least one
voxel is free; else UNKNOWN. Unknown voxels never turn a cell free, and an obstacle anywhere in the band wins over free space.
Obstacles outside the band (e.g. above the drone) are deliberately not in this map - the 3D map keeps them for clearance checks."""
import numpy as np

from .voxel_map import FREE, OCCUPIED, LocalVoxelMap

OG_FREE, OG_OCC, OG_UNKNOWN = 0, 100, -1


def band_indices(vm: LocalVoxelMap, z_lo, z_hi):
    """Z index range [k0,k1) of the voxel window covering z_lo..z_hi (empty if the band is outside the window)."""
    k0 = int(np.floor(z_lo / vm.res)) - int(vm.origin[2])
    k1 = int(np.ceil(z_hi / vm.res)) - int(vm.origin[2])
    k0, k1 = max(k0, 0), min(k1, vm.shape[2])
    return k0, max(k1, k0)


def project(vm: LocalVoxelMap, z_lo, z_hi, factor=1, include_prohibited=True):
    """Returns (grid int8 [row=y, col=x], origin_xy [m], resolution [m]). factor>1 merges factor x factor voxels per cell (occupied wins)."""
    if z_hi <= z_lo:
        raise ValueError('height band must have z_hi > z_lo')
    k0, k1 = band_indices(vm, z_lo, z_hi)
    nx, ny = vm.shape[0] // factor * factor, vm.shape[1] // factor * factor
    s = vm.state_grid(include_prohibited)[:nx, :ny, k0:k1]
    occ = (s == OCCUPIED).any(axis=2)
    free = (s == FREE).any(axis=2)
    if factor > 1:
        occ = occ.reshape(nx // factor, factor, ny // factor, factor).any(axis=(1, 3))
        free = free.reshape(nx // factor, factor, ny // factor, factor).any(axis=(1, 3))
    g = np.full(occ.shape, OG_UNKNOWN, np.int8)
    g[free] = OG_FREE
    g[occ] = OG_OCC
    origin_xy = (vm.origin[:2] * vm.res).astype(float)
    return g.T.copy(), origin_xy, vm.res * factor      # OccupancyGrid is row-major with x along the row: transpose (x,y) -> (y,x)
