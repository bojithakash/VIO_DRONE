"""lib = the C++ kernels (ctypes), or None: not built, or switched off with DRONE_FAST=0. Callers then use their Python code."""
import ctypes
import os

import numpy as np

lib = None
if os.environ.get('DRONE_FAST', '1') != '0':
    try:
        from ament_index_python.packages import get_package_prefix
        lib = ctypes.CDLL(os.path.join(get_package_prefix('drone_three_fast'), 'lib', 'libdrone_three_fast.so'))
        d, i, D = ctypes.c_double, ctypes.c_int64, np.ctypeslib.ndpointer(np.float64, flags='C')
        F, I, B = np.ctypeslib.ndpointer(np.float32, flags='C'), np.ctypeslib.ndpointer(np.int64, flags='C'), np.ctypeslib.ndpointer(np.bool_, flags='C')
        lib.rollout.argtypes = [i, i, D, D, D, D, D, D, D]; lib.rollout.restype = None
        lib.sample.argtypes = [F, I, D, d, i, D, d, F]; lib.sample.restype = None
        lib.project.argtypes = [i, D, i, D, D, D, D, D, D, D]; lib.project.restype = None
        lib.mark_rays.argtypes = [i, D, D, I, D, d, d, I, I, B]; lib.mark_rays.restype = None
    except Exception:            # package not found / not built for this CPU
        lib = None
