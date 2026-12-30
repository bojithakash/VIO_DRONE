import importlib.util
import os

import pytest
import yaml

from conftest import CONFIG, load
from drone_three_camera.health import DEFAULTS
from drone_three_camera.usb_bandwidth import camera_bandwidth, check_budget

RS_LAUNCH = '/opt/ros/jazzy/share/realsense2_camera/launch/rs_launch.py'
SPEC_KEYS = ['enabled', 'primary_vio', 'mapping_enabled', 'obstacle_detection']
INDEPENDENT = ['topics', 'frames', 'extrinsics_key', 'calibration_file_sim', 'calibration_file_hw', 'depth_scale_m_per_unit', 'timestamp_domain', 'driver', 'health']
EXTRA_HEALTH = {'sync_depth_stream', 'sync_slop_s', 'report_rate_hz', 'depth_sample_stride'}


def test_spec_example_keys_and_roles(cams):
    f, r = cams['front_camera'], cams['rear_camera']
    for k in SPEC_KEYS:
        assert k in f and k in r
    assert f['primary_vio'] is True and r['primary_vio'] is False          # spec: front = primary VIO, rear = not
    assert f['tilt_degrees'] == 10.0 and r['orientation'] == 'backward'


def test_every_spec_independent_item_exists_per_camera(cams):
    for c in cams.values():
        for k in INDEPENDENT:
            assert k in c, k
        for k in ('color', 'color_info', 'depth', 'depth_info', 'aligned_depth', 'infra1', 'infra2', 'health'):
            assert k in c['topics']
    # imu topic exactly where the device has an IMU (front D435i yes, rear D435 no - config/drone_three.yaml camera_devices)
    dev = load('drone_three.yaml')['camera_devices']
    for name, c in cams.items():
        assert ('imu' in c['topics']) == dev[name]['has_imu'], name
        if not dev[name]['has_imu']:
            assert c['health']['imu_required'] is False and c['driver']['enable_gyro'] is False and c['driver']['enable_accel'] is False, name


def test_front_and_rear_share_nothing_by_value(cams):
    f, r = cams['front_camera'], cams['rear_camera']
    for k, v in f['topics'].items():
        assert v.startswith('/front_camera/') and (k not in r['topics'] or r['topics'][k].startswith('/rear_camera/'))
    for v in r['topics'].values():
        assert v.startswith('/rear_camera/')
    assert not set(f['topics'].values()) & set(r['topics'].values())
    assert not set(f['frames'].values()) & set(r['frames'].values())
    assert f['calibration_file_sim'] != r['calibration_file_sim'] and f['calibration_file_hw'] != r['calibration_file_hw']
    assert f['extrinsics_key'] == 'front_camera' and r['extrinsics_key'] == 'rear_camera'
    assert f['driver']['camera_name'] != r['driver']['camera_name']
    # the front file never mentions the rear camera's identity and vice versa (no accidental cross-reference of calibration/topics)
    front_txt = open(os.path.join(CONFIG, 'front_camera.yaml')).read()
    rear_txt = open(os.path.join(CONFIG, 'rear_camera.yaml')).read()
    assert 'rear_camera' not in front_txt and 'front_camera' not in rear_txt


def test_extrinsics_referenced_exist_and_are_separate_entries(cams):
    ext = load('camera_extrinsics.yaml')
    assert ext[cams['front_camera']['extrinsics_key']] is not ext[cams['rear_camera']['extrinsics_key']]
    assert ext['front_camera']['rpy_deg'] != ext['rear_camera']['rpy_deg']


def test_topics_match_the_spec_and_the_simulation_bridge(cams):
    bridge = {e['ros_topic_name'] for e in load('gz_bridge.yaml')}
    sim_published = bridge | {'/%s/%s' % (c, t) for c in cams for t in ('depth/image_rect_raw', 'aligned_depth_to_color/image_raw')}   # depth topics come from the sensor model
    for c in cams.values():
        for k in ('color', 'color_info', 'depth', 'depth_info', 'aligned_depth', 'aligned_depth_info', 'infra1', 'infra2', 'imu'):
            if k in c['topics']:                      # rear D435 has no imu topic
                assert c['topics'][k] in sim_published, (c['topics'][k])
    assert '/rear_camera/imu' not in bridge and '/front_camera/imu' in bridge


def test_driver_parameter_names_are_valid_for_the_installed_realsense_driver(cams):
    spec = importlib.util.spec_from_file_location('rs_launch', RS_LAUNCH)
    rs = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rs)
    supported = {p['name'] for p in rs.configurable_parameters}
    for name, c in cams.items():
        unknown = set(c['driver']) - supported
        assert not unknown, '%s: parameters unknown to realsense2_camera: %s' % (name, sorted(unknown))


def test_driver_profiles_match_the_usb_budget_streams(cams):
    for name, c in cams.items():
        d = c['driver']
        prof = {s['name']: s for s in c['streams_hw']}
        w, h, fps = [int(x) for x in d['depth_module.depth_profile'].split(',')]
        assert (prof['depth']['width'], prof['depth']['height'], prof['depth']['fps']) == (w, h, fps), name
        cw, ch, cf = [int(x) for x in d['rgb_camera.color_profile'].split(',')]
        assert (prof['color']['width'], prof['color']['height'], prof['color']['fps']) == (cw, ch, cf), name
        assert prof['infra1']['enabled'] == d['enable_infra1'] == d['enable_infra2'] == prof['infra2']['enabled']


def test_hardware_profile_fits_one_usb3_controller_but_requires_usb3(cams):
    totals = {n: camera_bandwidth(c['streams_hw'])[0] for n, c in cams.items()}
    ok, msg = check_budget(totals, 'usb3', shared=True)
    assert ok, msg
    assert not check_budget(totals, 'usb2', shared=True)[0]                 # USB 2 cannot carry this profile: the check script must demand USB 3
    assert totals['front_camera'] > totals['rear_camera']                   # rear has no IR pair


def test_front_imu_is_required_rear_is_not_and_vio_cam_has_infra(cams):
    assert cams['front_camera']['health']['imu_required'] is True and cams['rear_camera']['health']['imu_required'] is False
    assert cams['front_camera']['driver']['enable_infra1'] is True and cams['rear_camera']['driver']['enable_infra1'] is False


def test_health_keys_are_known_and_timeouts_ordered(cams):
    for name, c in cams.items():
        h = c['health']
        assert set(h) <= set(DEFAULTS) | EXTRA_HEALTH, set(h) - set(DEFAULTS) - EXTRA_HEALTH
        assert 0 < h['stale_timeout_s'] < h['lost_timeout_s'] < h['startup_timeout_s'] + 1
        assert h['recovery_hold_s'] > 0 and h['sync_slop_s'] > 0


def test_hardware_driver_settings_are_safe_defaults(cams):
    for c in cams.values():
        d = c['driver']
        assert d['serial_no'] == ''                                           # [REQUIRED-HW]: shipped empty on purpose, launch refuses to start
        assert d['wait_for_device_timeout'] < 0 and d['reconnect_timeout'] > 0
        assert d['pointcloud.enable'] is False                               # clouds come from our mapping nodes with calibrated TF
        assert d['align_depth.enable'] is True and c['respawn'] is True
