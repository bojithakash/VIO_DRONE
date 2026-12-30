import importlib.util
import os

import pytest

from conftest import PKG, CONFIG, load


def load_launch(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(PKG, 'launch', name + '.launch.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


hw = load_launch('camera_hardware')


def with_serials(cams, a='_111', b='_222'):
    import copy
    c = copy.deepcopy(cams)
    c['front_camera']['driver']['serial_no'] = a
    c['rear_camera']['driver']['serial_no'] = b
    return c


def test_hardware_launch_refuses_to_start_without_serial_numbers(cams, switches):
    with pytest.raises(hw.ConfigError, match='serial_no is empty'):
        hw.build_nodes(cams, switches, CONFIG)


def test_hardware_launch_refuses_duplicate_serials(cams, switches):
    with pytest.raises(hw.ConfigError, match='share a serial'):
        hw.build_nodes(with_serials(cams, '_111', '_111'), switches, CONFIG)


def test_hardware_launch_builds_two_drivers_and_two_monitors_with_respawn(cams, switches):
    nodes = hw.build_nodes(with_serials(cams), switches, CONFIG)
    assert len(nodes) == 4
    drivers = [n for n in nodes if getattr(n, 'node_executable', '') == 'realsense2_camera_node' or 'realsense2_camera_node' in str(getattr(n, '_Node__node_executable', ''))]
    assert len(drivers) == 2
    for n in drivers:
        assert getattr(n, '_ExecuteLocal__respawn') is True and float(str(getattr(n, '_ExecuteLocal__respawn_delay'))) == 2.0
    names = sorted(str(n._Node__node_name) for n in nodes if hasattr(n, '_Node__node_name'))
    assert any('front_camera' in x for x in names) and any('rear_camera' in x for x in names)


def test_hardware_launch_never_uses_sim_time(cams, switches):
    for n in hw.build_nodes(with_serials(cams), switches, CONFIG):
        assert 'use_sim_time' not in str(getattr(n, '_Node__parameters', '')) or 'False' in str(getattr(n, '_Node__parameters', ''))
    src = open(os.path.join(PKG, 'launch', 'camera_hardware.launch.py')).read()
    assert 'sim_raw' not in src and "'use_sim_time': True" not in src and 'gz' not in src.lower().replace('config', '')


def test_hardware_launch_honours_camera_switches(cams, switches):
    sw = dict(switches, use_rear_camera=False)
    nodes = hw.build_nodes(with_serials(cams, '_111', ''), sw, CONFIG)      # rear disabled: its empty serial is irrelevant
    assert len(nodes) == 2


def test_driver_parameters_keep_the_serial_as_a_string(cams):
    p = hw.driver_parameters(with_serials(cams, '_123456789012')['front_camera'])
    assert isinstance(p['serial_no'], str) and p['serial_no'] == '_123456789012'


def test_sim_launch_has_monitors_with_sim_time_and_reports_disabled_cameras():
    sim = load_launch('camera_sim')
    assert sim.generate_launch_description() is not None
    src = open(os.path.join(PKG, 'launch', 'camera_sim.launch.py')).read()
    assert "'use_sim_time': True" in src and 'realsense2_camera' not in src      # never starts the real driver
    assert 'DISABLED by feature switch' in src                                     # a disabled camera is announced, not silently dropped
