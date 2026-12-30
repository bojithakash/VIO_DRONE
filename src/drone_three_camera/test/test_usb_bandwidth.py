import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from drone_three_camera.usb_bandwidth import camera_bandwidth, check_budget, stream_bytes_per_s  # noqa: E402


def test_wire_formats_are_computed_from_pixels_not_ros_encoding():
    assert stream_bytes_per_s(848, 480, 30, 'Z16') == 848 * 480 * 30 * 2 == 24_422_400
    assert stream_bytes_per_s(848, 480, 30, 'Y8') == 12_211_200
    assert stream_bytes_per_s(640, 480, 30, 'RGB8') == stream_bytes_per_s(640, 480, 30, 'YUYV')     # carried as YUYV on the wire


def test_front_camera_profile_total():
    streams = [dict(name='depth', width=848, height=480, fps=30, format='Z16'),
               dict(name='infra1', width=848, height=480, fps=30, format='Y8'),
               dict(name='infra2', width=848, height=480, fps=30, format='Y8'),
               dict(name='color', width=640, height=480, fps=30, format='YUYV'),
               dict(name='disabled', width=1920, height=1080, fps=30, format='YUYV', enabled=False)]
    total, per = camera_bandwidth(streams)
    assert 'disabled' not in per
    assert total == pytest.approx((24_422_400 + 2 * 12_211_200 + 18_432_000) / 1e6 + 0.0128, rel=1e-6)    # ~67.3 MB/s


def test_two_cameras_fit_one_usb3_controller_but_not_usb2():
    front, _ = camera_bandwidth([dict(name='depth', width=848, height=480, fps=30, format='Z16'),
                                 dict(name='infra1', width=848, height=480, fps=30, format='Y8'),
                                 dict(name='infra2', width=848, height=480, fps=30, format='Y8'),
                                 dict(name='color', width=640, height=480, fps=30, format='YUYV')])
    rear, _ = camera_bandwidth([dict(name='depth', width=848, height=480, fps=30, format='Z16'),
                                dict(name='color', width=640, height=480, fps=30, format='YUYV')])
    assert check_budget({'front': front, 'rear': rear}, 'usb3', shared=True)[0]
    ok, msg = check_budget({'front': front, 'rear': rear}, 'usb2', shared=True)
    assert not ok and 'usb2' in msg


def test_unrealistic_load_is_rejected():
    big, _ = camera_bandwidth([dict(name='color', width=1920, height=1080, fps=60, format='YUYV')] * 1)
    assert not check_budget({'a': big, 'b': big, 'c': big}, 'usb3', shared=True)[0]
