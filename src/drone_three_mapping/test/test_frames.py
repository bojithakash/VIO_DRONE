"""Both cameras -> ONE map frame, verified with a known target and the REAL mount extrinsics (config/camera_extrinsics.yaml)."""
import math
import numpy as np
import pytest
from drone_three_description.urdf_tools import rpy_to_matrix
from drone_three_mapping.pipeline import CameraPipeline
from drone_three_mapping.voxel_map import LocalVoxelMap, VoxelMapConfig, OCCUPIED
from conftest import load

# optical (x right, y down, z fwd) -> link FLU (x fwd, y left, z up)
R_LINK_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
K = (400.0, 400.0, 424.0, 240.0)
SIZE = (480, 848)


def cam_pose(cam, body_R, body_t):
    e = load('camera_extrinsics.yaml')[cam]
    Rc = rpy_to_matrix(*[math.radians(v) for v in e['rpy_deg']])
    R_link = body_R @ Rc
    return R_link @ R_LINK_OPT, body_t + body_R @ np.array(e['xyz'])


def Rz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def render_point_depth(Rm, tm, target_world):
    """Depth image (z-depth) that sees exactly one target point at its projected pixel."""
    p = Rm.T @ (np.asarray(target_world) - tm)
    assert p[2] > 0, 'target behind camera'
    u, v = K[0] * p[0] / p[2] + K[2], K[1] * p[1] / p[2] + K[3]
    d = np.full(SIZE, np.nan, np.float32)
    iu, iv = int(round(u)), int(round(v))
    d[iv - 1:iv + 2, iu - 1:iu + 2] = p[2]
    return d, p


@pytest.mark.parametrize('yaw', [0.0, 0.9, -2.2])
def test_front_and_rear_points_land_on_the_same_world_target(mcfg, yaw):
    pc = dict(mcfg['per_camera']); pc.update(mcfg['ground'], voxel_filter_m=0.02, stride=1, outlier_removal={'enabled': False})
    body_t, body_R = np.array([3.0, -1.0, 1.2]), Rz(yaw)
    fwd = body_R @ np.array([1.0, 0, 0])
    up_tilt = np.array([0, 0, 0.0])
    for cam, sign in (('front_camera', 1), ('rear_camera', -1)):
        target = body_t + sign * 2.5 * fwd + np.array([0, 0, 0.1])
        if cam == 'front_camera':
            target = target + np.array([0, 0, -0.3])         # front is tilted down 10 deg: keep the target inside its FOV
        Rm, tm = cam_pose(cam, body_R, body_t)
        depth, _ = render_point_depth(Rm, tm, target)
        out = CameraPipeline(cam, pc).process(depth, K, Rm, tm)
        err = np.linalg.norm(out['points_map'] - target, axis=1).min()
        assert err < 0.02, '%s: nearest mapped point %.3f m from the true target' % (cam, err)
        assert np.allclose(out['origin'], tm)


def test_wrong_frame_would_be_detected(mcfg):
    """Sensitivity check of the test itself: using the FRONT pose for rear data must miss the target by metres."""
    pc = dict(mcfg['per_camera']); pc.update(mcfg['ground'], voxel_filter_m=0.02, stride=1, outlier_removal={'enabled': False})
    body_t, body_R = np.array([0.0, 0, 1.2]), np.eye(3)
    target = np.array([-2.6, 0, 1.2])
    Rr, tr = cam_pose('rear_camera', body_R, body_t)
    Rf, tf = cam_pose('front_camera', body_R, body_t)
    depth, _ = render_point_depth(Rr, tr, target)
    bad = CameraPipeline('rear_camera', pc).process(depth, K, Rf, tf)
    assert np.linalg.norm(bad['points_map'] - target, axis=1).min() > 1.0


def test_two_cameras_update_one_map_and_rear_does_not_disturb_front(mcfg):
    pc = dict(mcfg['per_camera']); pc.update(mcfg['ground'], voxel_filter_m=0.05, stride=2, outlier_removal={'enabled': False})
    v = mcfg['voxel_map']
    m = LocalVoxelMap(VoxelMapConfig(resolution=v['resolution_m'], size_m=tuple(v['window_size_m']), decay_time_constant_s=0), center=(0, 0, 1.2))
    body_R, body_t = Rz(0.3), np.array([0.0, 0, 1.2])
    targets = {}
    for cam, s in (('front_camera', 1), ('rear_camera', -1)):
        fwd = body_R @ np.array([s, 0, 0.0])
        targets[cam] = body_t + 2.0 * fwd + np.array([0, 0, -0.25 if s > 0 else 0.0])
        Rm, tm = cam_pose(cam, body_R, body_t)
        depth = np.full(SIZE, np.nan, np.float32)
        d1, _ = render_point_depth(Rm, tm, targets[cam])
        # a small wall patch around the target so voxels get hits
        for du in range(-30, 31, 3):
            for dv in range(-30, 31, 3):
                p = Rm.T @ (targets[cam] - tm); u = int(K[0] * p[0] / p[2] + K[2]) + du; w = int(K[1] * p[1] / p[2] + K[3]) + dv
                if 0 <= w < SIZE[0] and 0 <= u < SIZE[1]:
                    depth[w, u] = p[2]
        pipe = CameraPipeline(cam, pc)
        for _ in range(2):
            r = pipe.process(depth, K, Rm, tm)
            m.integrate(r['origin'], r['points_map'], r['hit_mask'])
        if cam == 'front_camera':
            front_after_front = m.state_at(targets['front_camera'][None])[0]
    assert front_after_front == OCCUPIED
    assert m.state_at(targets['front_camera'][None])[0] == OCCUPIED, 'rear update must not erase the front observation'
    assert m.state_at(targets['rear_camera'][None])[0] == OCCUPIED
