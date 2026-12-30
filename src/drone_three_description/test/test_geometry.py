import math

import numpy as np
import pytest

from conftest import XACRO
from drone_three_description.urdf_tools import Urdf, xacro_to_urdf


def Ry(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def axis_x(urdf, link):
    return urdf.pose(link)[:3, 0]


def test_motors_are_520mm_diagonal_quad_x(urdf, cfg):
    pos = {i: urdf.pose('motor_%d' % i)[:3, 3] for i in range(1, 5)}
    for i, p in pos.items():
        assert math.hypot(p[0], p[1]) == pytest.approx(0.260, abs=1e-9)
    assert np.linalg.norm(pos[1][:2] - pos[2][:2]) == pytest.approx(0.520, abs=1e-9)   # diagonal pair 1-2
    assert np.linalg.norm(pos[3][:2] - pos[4][:2]) == pytest.approx(0.520, abs=1e-9)   # diagonal pair 3-4
    # 45 degrees (X configuration)
    for p in pos.values():
        assert abs(p[0]) == pytest.approx(abs(p[1]), abs=1e-9)
    assert len({round(p[2], 9) for p in pos.values()}) == 1


def test_px4_motor_layout_and_spin(urdf):
    # PX4 quad-X: M1 front-right CCW, M2 rear-left CCW, M3 front-left CW, M4 rear-right CW (FLU: front=+x, left=+y)
    expect = {1: (+1, -1, 'ccw'), 2: (-1, +1, 'ccw'), 3: (+1, +1, 'cw'), 4: (-1, -1, 'cw')}
    for i, (sx, sy, spin) in expect.items():
        p = urdf.pose('motor_%d' % i)[:3, 3]
        assert np.sign(p[0]) == sx and np.sign(p[1]) == sy
        assert 'propeller_%d_%s' % (i, spin) in urdf.links
        # propeller hub sits on the motor axis, above the motor
        ph = urdf.pose('propeller_%d_%s' % (i, spin))[:3, 3]
        assert ph[:2] == pytest.approx(p[:2]) and ph[2] > p[2]


def test_front_camera_pitched_10_deg_down(urdf):
    x = axis_x(urdf, 'front_camera_link')
    assert x == pytest.approx([math.cos(math.radians(10)), 0, -math.sin(math.radians(10))], abs=1e-9)
    assert x[2] < 0, 'positive pitch in this convention must look DOWN'
    assert urdf.pose('front_camera_link')[0, 3] > 0, 'front camera is at the front'


def test_rear_camera_faces_backward_and_level(urdf):
    x = axis_x(urdf, 'rear_camera_link')
    assert x == pytest.approx([-1, 0, 0], abs=1e-9)
    assert urdf.pose('rear_camera_link')[0, 3] < 0, 'rear camera is at the rear'
    assert urdf.pose('rear_camera_link')[:3, 2] == pytest.approx([0, 0, 1], abs=1e-9)   # not rolled


def test_tof_points_straight_down(urdf):
    assert axis_x(urdf, 'downward_tof_link') == pytest.approx([0, 0, -1], abs=1e-9)
    assert urdf.pose('downward_tof_link')[2, 3] < 0


@pytest.mark.parametrize('cam', ['front_camera', 'rear_camera'])
def test_optical_frames_follow_rep103(urdf, cam):
    """Optical frame: z forward (= camera link +x), x right (= link -y), y down (= link -z)."""
    Tl = urdf.pose(cam + '_link')
    for sub in ('depth', 'color', 'infra1', 'infra2'):
        To = urdf.pose('%s_%s_optical_frame' % (cam, sub))
        assert To[:3, 2] == pytest.approx(Tl[:3, 0], abs=1e-9)
        assert To[:3, 0] == pytest.approx(-Tl[:3, 1], abs=1e-9)
        assert To[:3, 1] == pytest.approx(-Tl[:3, 2], abs=1e-9)
        assert np.linalg.det(To[:3, :3]) == pytest.approx(1.0)


@pytest.mark.parametrize('cam', ['front_camera', 'rear_camera'])
def test_stereo_baseline_50mm(urdf, cam):
    p1 = urdf.pose(cam + '_infra1_frame')[:3, 3]
    p2 = urdf.pose(cam + '_infra2_frame')[:3, 3]
    assert np.linalg.norm(p1 - p2) == pytest.approx(0.050, abs=1e-9)
    # infra2 is the RIGHT imager as seen by the camera, so it is on the camera's -y side
    d = urdf.pose(cam + '_link')[:3, :3].T @ (p2 - p1)
    assert d[1] < 0


def test_extrinsics_in_urdf_match_yaml_independently(urdf, ext):
    f = ext['front_camera']
    assert urdf.pose('front_camera_link')[:3, 3] == pytest.approx(f['xyz'])
    assert urdf.pose('front_camera_link')[:3, :3] == pytest.approx(Ry(f['rpy_deg'][1]))
    r = ext['rear_camera']
    assert urdf.pose('rear_camera_link')[:3, 3] == pytest.approx(r['xyz'])
    assert urdf.pose('rear_camera_link')[:3, :3] == pytest.approx(Rz(r['rpy_deg'][2]))
    t = ext['downward_tof']
    assert urdf.pose('downward_tof_link')[:3, 3] == pytest.approx(t['xyz'])
    assert urdf.pose('downward_tof_link')[:3, :3] == pytest.approx(Ry(t['rpy_deg'][1]))


def test_rear_extrinsics_never_change_front_frames(modified_config, urdf):
    """Spec: the rear camera must not overwrite the front camera's calibration or transform."""
    import yaml, os
    p = os.path.join(modified_config, 'camera_extrinsics.yaml')
    d = yaml.safe_load(open(p))
    d['rear_camera']['xyz'] = [-0.2, 0.05, 0.1]
    d['rear_camera']['rpy_deg'] = [5.0, -7.0, 170.0]
    yaml.safe_dump(d, open(p, 'w'))
    changed = Urdf(xacro_to_urdf(XACRO, modified_config))
    assert not np.allclose(changed.pose('rear_camera_link'), urdf.pose('rear_camera_link')), 'edit had no effect'
    for l in urdf.links:
        if l.startswith('front_camera'):
            assert changed.pose(l) == pytest.approx(urdf.pose(l)), l


def test_front_camera_frames_are_distinct_from_rear(urdf):
    f = {l for l in urdf.links if l.startswith('front_camera')}
    r = {l for l in urdf.links if l.startswith('rear_camera')}
    assert f and r and not (f & r)
    # identical structure, separate names - except the IMU frame, which only the front D435i has (rear is a D435, 2026-11-10)
    assert {l.replace('front', 'rear') for l in f} - {'rear_camera_imu_frame'} == r


def test_footprint_radius_matches_documented_value(urdf, cfg):
    a = cfg['airframe']
    reach = max(math.hypot(*urdf.pose('motor_%d' % i)[:2, 3]) for i in range(1, 5)) + a['propeller_diameter_m'] / 2
    assert reach == pytest.approx(0.387, abs=1e-9)


def test_landing_gear_feet_define_ground_clearance(urdf):
    for i in range(1, 5):
        T = urdf.pose('landing_leg_%d' % i)
        foot_z = T[2, 3] - 0.170 / 2
        assert foot_z == pytest.approx(-0.170, abs=1e-9)
    # ToF sensor sits above the feet so it measures height above ground, not leg contact
    assert urdf.pose('downward_tof_link')[2, 3] > -0.170


def test_sonars_point_straight_ahead_and_straight_back_and_are_independent(urdf, ext):
    import numpy as np
    for name, sign in (('front_sonar', 1), ('rear_sonar', -1)):
        T = urdf.pose(name + '_link')
        assert axis_x(urdf, name + '_link') == pytest.approx([sign, 0, 0], abs=1e-9), name   # beam level, forward / backward
        assert np.sign(T[0, 3]) == sign
        assert T[:3, 3] == pytest.approx(ext[name]['xyz'])
        assert T[2, 3] > -0.170        # above the feet
