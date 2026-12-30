import subprocess
import xml.etree.ElementTree as ET

from conftest import XACRO, CONFIG
from drone_three_description.urdf_tools import Urdf, xacro_to_urdf

REQUIRED_FRAMES = [
    'base_link', 'imu_link', 'pixhawk_6x_link', 'sbc_link', 'battery_link', 'downward_tof_link',
    'front_sonar_link', 'rear_sonar_link',
    'front_camera_link', 'front_camera_depth_optical_frame', 'front_camera_color_optical_frame',
    'front_camera_infra1_optical_frame', 'front_camera_infra2_optical_frame', 'front_camera_imu_frame',
    'rear_camera_link', 'rear_camera_depth_optical_frame', 'rear_camera_color_optical_frame',
    'rear_camera_infra1_optical_frame', 'rear_camera_infra2_optical_frame',
] + ['%s_%d' % (p, i) for p in ('arm', 'motor', 'esc', 'landing_leg') for i in range(1, 5)]


def test_check_urdf_accepts_model(tmp_path, urdf_text):
    f = tmp_path / 'd3.urdf'
    f.write_text(urdf_text)
    res = subprocess.run(['check_urdf', str(f)], capture_output=True, text=True)
    assert res.returncode == 0, res.stdout + res.stderr
    assert 'Successfully Parsed XML' in res.stdout


def test_required_frames_exist_and_are_unique(urdf_text, urdf):
    names = [l.get('name') for l in ET.fromstring(urdf_text).findall('link')]
    assert len(names) == len(set(names)), 'duplicate link names'
    for f in REQUIRED_FRAMES:
        assert f in urdf.links, 'missing frame ' + f
    assert any(n.startswith('propeller_') for n in names)


def test_rear_d435_has_no_imu_frame_front_d435i_has_one(urdf):
    # [USER 2026-11-10] rear camera is a D435 (no IMU); config/drone_three.yaml camera_devices is the single source
    assert 'front_camera_imu_frame' in urdf.links
    assert 'rear_camera_imu_frame' not in urdf.links


def test_tree_has_single_root_base_link(urdf):
    assert urdf.root_link() == 'base_link'
    # every link reaches the root (no orphan sub-trees)
    for l in urdf.links:
        urdf.pose(l)


def test_hardware_variant_omits_driver_published_frames():
    hw = Urdf(xacro_to_urdf(XACRO, CONFIG, include_camera_internal_frames='false'))
    for cam in ('front_camera', 'rear_camera'):
        assert cam + '_link' in hw.links
        assert cam + '_depth_optical_frame' in hw.links       # always kept
        for sub in ('color', 'infra1', 'infra2', 'imu'):
            assert '%s_%s_frame' % (cam, sub) not in hw.links, 'driver publishes this on hardware'


def test_only_one_parent_per_link(urdf_text):
    children = [j.find('child').get('link') for j in ET.fromstring(urdf_text).findall('joint')]
    assert len(children) == len(set(children))
