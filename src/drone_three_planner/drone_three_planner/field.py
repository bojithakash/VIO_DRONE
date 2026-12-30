"""Distance field for the local planner (pure numpy/scipy): trilinear sampling of the planning grid's distance-to-occupied and distance-to-unknown arrays.
Metres, anisotropy-corrected like the global planner (the body is wide and short, so vertical distances count more). Values are clipped to D_MAX.
Outside the window: no occupied surface is known (D_MAX) but the point is UNKNOWN (0): leaving the observed window is never silently free."""
import numpy as np
from scipy import ndimage

try:
    from drone_three_fast import lib as _fast       # C++ versions of the hot loops, same results; None = the Python code below
except ImportError:
    _fast = None

D_MAX = 20.0


class DistanceField:
    def __init__(self, grid):
        self.res = grid.res
        self.origin = np.asarray(grid.origin, float)
        self.occ = np.minimum(np.asarray(grid.occ_dist, np.float32), D_MAX)
        self.unk = np.minimum(np.asarray(grid.unk_dist, np.float32), D_MAX)
        self.shape = np.array(self.occ.shape)
        self.upper = self.origin + self.shape * self.res

    def _coords(self, P):
        c = (np.asarray(P, float) - self.origin) / self.res - 0.5
        inside = np.all((c >= -0.5) & (c <= self.shape - 0.5), axis=-1)
        return c, inside

    def _sample(self, arr, P, outside_value):
        P = np.asarray(P, float); shp = P.shape[:-1]
        if _fast is not None:
            Q = np.ascontiguousarray(P.reshape(-1, 3)); v = np.empty(len(Q), np.float32)
            _fast.sample(np.ascontiguousarray(arr), self.shape.astype(np.int64), self.origin, float(self.res), len(Q), Q, float(outside_value), v); return v.reshape(shp)
        c, inside = self._coords(P.reshape(-1, 3))
        v = ndimage.map_coordinates(arr, c.T, order=1, mode='nearest')
        v = np.where(inside, v, outside_value)
        return v.reshape(shp)

    def d_occ(self, P):
        """Distance to the nearest OCCUPIED surface (incl. prohibited glass); no occupied surface known outside the window."""
        return self._sample(self.occ, P, D_MAX)

    def d_unk(self, P):
        """Distance to the nearest UNKNOWN cell; 0 outside the window."""
        return self._sample(self.unk, P, 0.0)

    def d_all(self, P):
        return np.minimum(self.d_occ(P), self.d_unk(P))
