"""Single-thread numeric libraries (see drone_three_mapping/__init__.py: multi-threaded BLAS/OpenMP spin-waits on small workloads). Must run before numpy/scipy."""
import os

for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
