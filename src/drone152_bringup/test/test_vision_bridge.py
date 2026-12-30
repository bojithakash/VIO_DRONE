"""Frame maths of the VIO -> PX4 vision bridge: map ENU / body FLU  ->  PX4 NED / body FRD. Expected values are worked out by hand."""
import math

import numpy as np

from drone152_bringup.vision_bridge_node import enu_flu_to_ned_frd, quat_to_R, R_to_wxyz, yaw_ned


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def conv(p=(0, 0, 0), R=np.eye(3), v=(0, 0, 0), w=(0, 0, 0)):
    return enu_flu_to_ned_frd(p, R, v, w)


def test_position_is_enu_to_ned():
    p, _, _, _ = conv(p=(1.0, 2.0, 3.0))
    assert np.allclose(p, [2.0, 1.0, -3.0])                       # N = y, E = x, D = -z


def test_facing_map_x_is_heading_east():
    _, R, _, _ = conv(R=np.eye(3))                                  # body forward = map +x = East
    assert math.isclose(math.degrees(yaw_ned(R)), 90.0, abs_tol=1e-6)
    assert np.allclose(R[:, 2], [0, 0, 1])                          # body down axis = NED down (level)


def test_facing_map_y_is_heading_north():
    _, R, _, _ = conv(R=Rz(math.pi / 2))                            # body forward = map +y = North
    assert math.isclose(math.degrees(yaw_ned(R)), 0.0, abs_tol=1e-6)
    assert np.allclose(R, np.eye(3), atol=1e-9)


def test_yaw_left_in_map_is_yaw_left_in_ned():
    # turning left (CCW seen from above) by 30 deg: ENU yaw +30, NED yaw decreases by 30 (clockwise-positive heading)
    _, R0, _, _ = conv(R=Rz(0.0)); _, R1, _, _ = conv(R=Rz(math.radians(30)))
    d = math.degrees(yaw_ned(R1) - yaw_ned(R0))
    assert math.isclose(d, -30.0, abs_tol=1e-6)


def test_forward_velocity_points_where_the_nose_points():
    _, _, v, _ = conv(R=np.eye(3), v=(1.0, 0.0, 0.0))               # 1 m/s forward, facing East
    assert np.allclose(v, [0, 1, 0])
    _, _, v, _ = conv(R=Rz(math.pi / 2), v=(1.0, 0.0, 0.0))         # facing North
    assert np.allclose(v, [1, 0, 0])
    _, _, v, _ = conv(R=np.eye(3), v=(0.0, 1.0, 0.0))               # 1 m/s to the body LEFT while facing East = North
    assert np.allclose(v, [1, 0, 0])
    _, _, v, _ = conv(R=np.eye(3), v=(0.0, 0.0, 1.0))               # climbing = negative D
    assert np.allclose(v, [0, 0, -1])


def test_angular_velocity_flu_to_frd():
    _, _, _, w = conv(w=(0.1, 0.2, 0.3))
    assert np.allclose(w, [0.1, -0.2, -0.3])


def test_pitch_and_roll_signs():
    # nose UP by 20 deg in the map (rotation about +y by -20 deg in FLU/ENU: nose-up) must be nose-up (negative pitch-down) in NED/FRD too: body forward axis gets negative D
    a = math.radians(20)
    Ry = np.array([[math.cos(-a), 0, math.sin(-a)], [0, 1, 0], [-math.sin(-a), 0, math.cos(-a)]])   # nose up = rotation about y by -a in a z-up frame
    _, R, _, _ = conv(R=Ry)
    fwd_ned = R[:, 0]
    assert fwd_ned[2] < 0 and math.isclose(fwd_ned[2], -math.sin(a), abs_tol=1e-9)


def test_quaternion_roundtrip_and_w_positive():
    for yaw in (-170, -90, -10, 0, 45, 135, 179):
        _, R, _, _ = conv(R=Rz(math.radians(yaw)))
        q = R_to_wxyz(R)
        assert q[0] >= 0 and math.isclose(sum(x * x for x in q), 1.0, abs_tol=1e-9)
        assert np.allclose(quat_to_R(q[1], q[2], q[3], q[0]), R, atol=1e-9)
