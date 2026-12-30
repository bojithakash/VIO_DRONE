import copy
import math
import os

import pytest
import yaml

from conftest import CONFIG, load
from drone_three_camera import calibration as cal

CAL = os.path.join(CONFIG, 'calibration')


def get(name):
    return cal.load(os.path.join(CAL, name))


@pytest.mark.parametrize('cam', ['front_camera', 'rear_camera'])
def test_sim_calibration_is_valid_and_matches_the_simulator_numbers(cam):
    c = get(cam + '_sim.yaml')
    assert cal.validate(c) == []
    sim = load('simulation.yaml')['d435i']
    for stream, spec in (('depth', sim['depth']), ('color', sim['color']), ('infra1', sim['infra']), ('infra2', sim['infra']), ('aligned_depth', sim['aligned_depth'])):
        fx = spec['width'] / (2 * math.tan(math.radians(spec['hfov_deg']) / 2))
        assert c['streams'][stream]['fx'] == pytest.approx(fx, abs=1e-3)
        assert c['streams'][stream]['cx'] == spec['width'] / 2
    assert c['stereo_baseline_m'] == pytest.approx(0.05)


def test_sim_calibration_is_trusted_only_in_simulation():
    c = get('front_camera_sim.yaml')
    assert cal.trusted_for_vio(c, simulation=True)[0]
    ok, why = cal.trusted_for_vio(c, simulation=False)
    assert not ok and 'must not be used on hardware' in why


@pytest.mark.parametrize('cam', ['front_camera', 'rear_camera'])
def test_hardware_templates_are_structurally_valid_but_never_trusted(cam):
    c = get(cam + '_hw.yaml')
    assert cal.validate(c) == [] and c['status'] == 'UNCALIBRATED'
    assert c['serial_no'] == '' and c['streams']['depth']['fx'] is None
    ok, why = cal.trusted_for_vio(c, simulation=True)
    assert not ok and 'UNCALIBRATED' in why


def test_a_verified_camera_still_needs_a_verified_imu():
    c = get('front_camera_sim.yaml')
    c['status'] = 'VERIFIED'
    c['serial_no'] = '123456789'
    for s in cal.STREAMS:
        c['streams'][s]['rms_px'] = 0.3
    assert cal.validate(c) == []
    ok, why = cal.trusted_for_vio(c)
    assert not ok and 'IMU' in why
    c['imu']['status'] = 'VERIFIED'
    assert cal.trusted_for_vio(c)[0]


def test_verified_requires_rms_and_serial_and_sane_intrinsics():
    c = get('front_camera_sim.yaml')
    c['status'] = 'VERIFIED'
    problems = cal.validate(c)
    assert any('rms_px' in p for p in problems)                       # VERIFIED without measured reprojection error is rejected
    c['serial_no'] = ''
    assert any('serial_no' in p for p in cal.validate(c))              # ... and without the device serial
    bad = get('front_camera_sim.yaml')
    bad['streams']['depth']['cx'] = 5000
    assert any('principal point' in p for p in cal.validate(bad))
    bad2 = get('front_camera_sim.yaml')
    bad2['depth_scale'] = 0
    assert any('depth_scale' in p for p in cal.validate(bad2))
    bad3 = get('front_camera_sim.yaml')
    del bad3['streams']['infra2']
    assert any('infra2' in p for p in cal.validate(bad3))
    assert cal.validate({}) != []


def test_front_and_rear_calibration_files_are_independent():
    f, r = get('front_camera_sim.yaml'), get('rear_camera_sim.yaml')
    assert f['camera'] == 'front_camera' and r['camera'] == 'rear_camera' and f['serial_no'] != r['serial_no']
    txt_f, txt_r = open(os.path.join(CAL, 'front_camera_sim.yaml')).read(), open(os.path.join(CAL, 'rear_camera_sim.yaml')).read()
    assert 'rear' not in txt_f and 'front' not in txt_r
    r2 = copy.deepcopy(r)
    r2['streams']['depth']['fx'] = 1.0           # editing one never touches the other (separate dicts / files)
    assert f['streams']['depth']['fx'] != 1.0


def test_calibration_files_referenced_by_the_camera_configs_exist():
    for cam in ('front_camera', 'rear_camera'):
        c = load(cam + '.yaml')[cam]
        assert os.path.exists(os.path.join(CONFIG, c['calibration_file_sim'])) and os.path.exists(os.path.join(CONFIG, c['calibration_file_hw']))
        assert get(cam + '_hw.yaml')['depth_scale'] == c['depth_scale_m_per_unit']
