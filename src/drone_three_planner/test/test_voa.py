"""VOA pie binner: direction slices, nearest ring with enough points, height band, memory, vehicle motion, PX4 layout, stopping speed."""
import numpy as np

from drone_three_planner.voa import PieBinner, VoaConfig, distance_in_direction, speed_limit, to_px4_obstacle_distance


def _wall(x, y0=-1.0, y1=1.0, z0=0.5, z1=1.5):
    yy, zz = np.meshgrid(np.arange(y0, y1, 0.05), np.arange(z0, z1, 0.05)); return np.c_[np.full(yy.size, x), yy.ravel(), zz.ravel()]


def test_wall_ahead_is_in_the_forward_slices_only():
    b = PieBinner(); b.add(0.0, _wall(3.0)); d = b.distances(0.1, (0, 0, 1.0), 0.0)
    assert abs(d[0] - 3.0) < 0.1 and np.isinf(d[36]) and np.isinf(d[18]) and np.isinf(d[54]), 'forward 3 m; nothing behind, left, right'
    assert abs(distance_in_direction(d, 0.0) - 3.0) < 0.1 and np.isinf(distance_in_direction(d, np.pi))


def test_slices_follow_the_vehicle_yaw_and_position():
    b = PieBinner(); b.add(0.0, _wall(3.0))
    d = b.distances(0.1, (0, 0, 1.0), np.pi / 2)                        # facing +y: the wall at +x is on the RIGHT = slice 54 (270 deg counter-clockwise)
    assert abs(d[54] - 3.0) < 0.1 and np.isinf(d[0])
    d = b.distances(0.1, (1.5, 0, 1.0), 0.0); assert abs(d[0] - 1.5) < 0.1, 'the vehicle flew 1.5 m toward the wall since the cloud was taken'


def test_height_band_noise_threshold_range_and_memory():
    b = PieBinner(); b.add(0.0, _wall(3.0, z0=1.6, z1=2.2)); assert np.isinf(b.distances(0.1, (0, 0, 1.0), 0.0)).all(), 'above the height band'
    b = PieBinner(); b.add(0.0, np.array([[2.0, 0.0, 1.0], [2.0, 0.01, 1.0]])); assert np.isinf(b.distances(0.1, (0, 0, 1.0), 0.0)).all(), '2 points < threshold 3'
    b = PieBinner(); b.add(0.0, _wall(0.15)); b.add(0.0, _wall(9.0)); assert np.isinf(b.distances(0.1, (0, 0, 1.0), 0.0)[0]), 'closer than min / farther than max'
    b = PieBinner(); b.add(0.0, _wall(3.0)); assert np.isfinite(b.distances(0.9, (0, 0, 1.0), 0.0)[0]) and np.isinf(b.distances(1.2, (0, 0, 1.0), 0.0)).all(), 'forgotten after memory_s'


def test_nearest_ring_wins_and_px4_layout_is_clockwise_centimetres():
    b = PieBinner(); b.add(0.0, _wall(4.0)); b.add(0.0, np.c_[np.full(200, 0.0), np.linspace(1.95, 2.05, 200), np.full(200, 1.0)])     # wall ahead 4 m, post on the LEFT 2 m
    d = b.distances(0.1, (0, 0, 1.0), 0.0); assert abs(d[0] - 4.0) < 0.1 and abs(d[18] - 2.0) < 0.1
    cm, inc, lo, hi = to_px4_obstacle_distance(d, VoaConfig())
    assert inc == 5.0 and lo == 25 and hi == 600 and abs(int(cm[0]) - 400) <= 10 and abs(int(cm[54]) - 200) <= 10 and cm[18] == 601, 'left = 270 deg clockwise; empty slice = max + 1'


def test_speed_limit_is_the_stopping_speed():
    v = speed_limit(3.0, 0.5, 1.5, 0.25); assert abs(v * 0.25 + v * v / 3.0 - 2.5) < 1e-6
    assert speed_limit(0.4, 0.5, 1.5) == 0.0 and np.isinf(speed_limit(np.inf, 0.5, 1.5))
