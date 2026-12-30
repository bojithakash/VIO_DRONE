import math
import numpy as np
import pytest
from drone_three_control.align import FrameAlignment, wrap


@pytest.mark.parametrize('delta', [0.0, 0.7, -2.5, 3.0])
def test_fit_round_trips_positions_vectors_and_yaw(delta):
    yaw = 0.3
    a = FrameAlignment.fit([-8, -1, 0.17], yaw, [0.0, 0.0, 0.0], wrap(math.pi / 2 - yaw + delta))
    assert np.allclose(a.pos_to_px4([-8, -1, 0.17]), 0, atol=1e-9)                   # the fit point maps to the PX4 point
    for p in ([-5, 3, 1.7], [10, -4, 0.0]):
        p = np.array(p, float)
        assert np.allclose(a.pos_from_px4(a.pos_to_px4(p)), p) and np.allclose(a.vec_from_px4(a.vec_to_px4(p)), p)
    for y in (-3.0, 0.0, 1.1, 3.1):
        assert abs(wrap(a.yaw_from_px4(a.yaw_to_px4(y)) - y)) < 1e-9


def test_simulation_convention_unrotated():
    """PX4 SITL: local NED origin at the take-off point, north-aligned. ENU map: x east, y north. spawn yaw 0 (east) = NED heading 90 deg."""
    a = FrameAlignment.fit([-8, -1, 0.17], 0.0, [0, 0, 0], math.pi / 2)
    assert abs(a.delta) < 1e-12
    assert np.allclose(a.pos_to_px4([-6, 2, 1.17]), [3.0, 2.0, -1.0])              # north = dy, east = dx, down = -dz
    assert np.allclose(a.vec_to_px4([1, 0, 0]), [0, 1, 0]) and np.allclose(a.vec_to_px4([0, 0, 1]), [0, 0, -1])
    assert abs(a.yaw_to_px4(0.0) - math.pi / 2) < 1e-12 and abs(a.yaw_to_px4(math.pi / 2)) < 1e-12      # facing north = heading 0
    assert a.yawrate_to_px4(0.5) == -0.5


def test_rotated_world_keeps_distances_and_heading_consistency():
    a = FrameAlignment.fit([2, 3, 1.0], 0.0, [10.0, -4.0, -1.0], 1.0)
    p, q = np.array([5.0, 7.0, 1.5]), np.array([1.0, 1.0, 1.0])
    assert abs(np.linalg.norm(a.pos_to_px4(p) - a.pos_to_px4(q)) - np.linalg.norm(p - q)) < 1e-9
    d = a.vec_to_px4([math.cos(0.4), math.sin(0.4), 0.0])                             # a vector along map yaw 0.4 must point along PX4 heading yaw_to_px4(0.4)
    assert abs(wrap(math.atan2(d[1], d[0]) - a.yaw_to_px4(0.4))) < 1e-9
