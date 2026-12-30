"""Single-thread numeric libraries: on an embedded board (and on the dev PC) multi-threaded BLAS/OpenMP spin-waits on the tiny matrices these nodes
use and burned 5.9 CPU cores for a ~6 frames/s workload (measured). Must run before numpy/scipy/cv2 are imported."""
import os

for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
