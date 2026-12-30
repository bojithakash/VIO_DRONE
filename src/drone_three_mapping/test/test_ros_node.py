"""mapping_node end-to-end on synthetic topics (real node, real TF buffer): pose-at-stamp rule, health gating, per-camera independence, glass-like NaN."""
import math, os, time
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from conftest import CONFIG, load
from drone_three_interfaces.msg import CameraHealth, MapStatus
from drone_three_mapping.mapping_node import MappingNode
from drone_three_mapping.voxel_map import OCCUPIED
from test_frames import R_LINK_OPT, SIZE, K, cam_pose, Rz

pytestmark = pytest.mark.skipif(os.environ.get('SKIP_ROS_TESTS') == '1', reason='ROS tests disabled')


def tfmsg(parent, child, R, t, stamp):
    m = TransformStamped(); m.header.frame_id, m.child_frame_id = parent, child; m.header.stamp = stamp
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, t)
    # rotation matrix -> quaternion
    w = math.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    m.transform.rotation.w = w; m.transform.rotation.x = (R[2, 1] - R[1, 2]) / (4 * w) if w > 1e-6 else 1.0
    m.transform.rotation.y = (R[0, 2] - R[2, 0]) / (4 * w) if w > 1e-6 else 0.0; m.transform.rotation.z = (R[1, 0] - R[0, 1]) / (4 * w) if w > 1e-6 else 0.0
    return m


class Rig:
    def __init__(self, with_pose=True):
        rclpy.init()
        self.node = MappingNode.__new__(MappingNode)
        os.environ['DRONE_THREE_CONFIG_DIR'] = CONFIG; os.environ['DRONE_THREE_NO_MAP_MEMORY'] = '1'    # tests start from an empty map, never the saved one
        MappingNode.__init__(self.node)
        self.h = Node('rig')
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node); self.ex.add_node(self.h)
        self.body_R, self.body_t = Rz(0.4), np.array([1.0, 2.0, 1.5])
        self.tfb = TransformBroadcaster(self.h)
        self.stat = StaticTransformBroadcaster(self.h)
        lat = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
        self.cams = {}
        for cam in ('front_camera', 'rear_camera'):
            c = load(cam + '.yaml')[cam]
            self.cams[cam] = dict(cfg=c, pub=self.h.create_publisher(Image, c['topics']['depth'], qos_profile_sensor_data),
                                  info=self.h.create_publisher(CameraInfo, c['topics']['depth_info'], qos_profile_sensor_data),
                                  health=self.h.create_publisher(CameraHealth, c['topics']['health'], lat))
        self.with_pose = with_pose

    def now(self):
        return self.h.get_clock().now().to_msg()

    def spin(self, s):
        t = time.time()
        while time.time() - t < s: self.ex.spin_once(timeout_sec=0.01)

    def publish_static(self):
        out = []
        for cam in self.cams:
            Rm, tm = cam_pose(cam, np.eye(3), np.zeros(3))
            out.append(tfmsg('base_link', self.cams[cam]['cfg']['frames']['depth_optical'], Rm, tm, self.now()))
        self.stat.sendTransform(out)

    def frame(self, cam, target_world, stamp, nan_patch=False):
        Rm, tm = cam_pose(cam, self.body_R, self.body_t)
        p = Rm.T @ (np.asarray(target_world) - tm)
        d = np.full(SIZE, np.nan, np.float32)
        u, v = int(K[0] * p[0] / p[2] + K[2]), int(K[1] * p[1] / p[2] + K[3])
        if not nan_patch:
            d[v - 25:v + 25, u - 25:u + 25] = p[2]
        m = Image(); m.header.stamp = stamp; m.header.frame_id = self.cams[cam]['cfg']['frames']['depth_optical']
        m.height, m.width, m.encoding, m.step = SIZE[0], SIZE[1], '32FC1', SIZE[1] * 4; m.data = d.tobytes()
        ci = CameraInfo(); ci.header = m.header; ci.k = [K[0], 0., K[2], 0., K[1], K[3], 0., 0., 1.]; ci.width, ci.height = SIZE[1], SIZE[0]
        return m, ci

    def health(self, cam, state_name):
        h = CameraHealth(); h.camera_name = cam; h.state_name = state_name
        self.cams[cam]['health'].publish(h)

    def close(self):
        self.node.destroy_node(); self.h.destroy_node(); rclpy.shutdown()


@pytest.fixture
def rig():
    r = Rig(); yield r; r.close()


def drive(r, cam, target, n=6, nan=False, health='OK'):
    r.health(cam, health)
    for _ in range(n):
        st = r.now(); r.tfb.sendTransform(tfmsg('map', 'base_link', r.body_R, r.body_t, st))
        m, ci = r.frame(cam, target, st, nan); r.cams[cam]['info'].publish(ci); r.cams[cam]['pub'].publish(m)
        r.spin(0.12)


def test_front_and_rear_frames_both_land_in_the_same_map(rig):
    rig.publish_static(); rig.spin(0.5)
    fwd = rig.body_R @ np.array([1.0, 0, 0])
    tf_ = rig.body_t + 2.5 * fwd + np.array([0, 0, -0.35]); tr = rig.body_t - 2.5 * fwd
    drive(rig, 'front_camera', tf_); drive(rig, 'rear_camera', tr)
    st = rig.node.map.state_at(np.array([tf_, tr]))
    assert list(st) == [OCCUPIED, OCCUPIED]
    assert rig.node.cams['front_camera'].n['ok'] > 0 and rig.node.cams['rear_camera'].n['ok'] > 0


def test_unhealthy_camera_frames_are_not_integrated(rig):
    rig.publish_static(); rig.spin(0.5)
    t = rig.body_t - 2.5 * (rig.body_R @ np.array([1.0, 0, 0]))
    drive(rig, 'rear_camera', t, health='LOST')
    assert rig.node.cams['rear_camera'].n['ok'] == 0 and rig.node.cams['rear_camera'].n['health'] > 0
    assert rig.node.map.state_at(t[None])[0] != OCCUPIED


def test_missing_pose_frame_is_skipped_not_guessed(rig):
    rig.publish_static(); rig.spin(0.5)
    t = rig.body_t + 2.5 * (rig.body_R @ np.array([1.0, 0, 0])) + np.array([0, 0, -0.35])
    rig.health('front_camera', 'OK')
    for _ in range(5):                                  # frames stamped in the future relative to the available map->base_link pose
        st = rig.now(); st.sec += 100
        m, ci = rig.frame('front_camera', t, st); rig.cams['front_camera']['info'].publish(ci); rig.cams['front_camera']['pub'].publish(m); rig.spin(0.12)
    c = rig.node.cams['front_camera']
    assert c.n['ok'] == 0 and (c.n['tf'] + c.n['old']) > 0
    assert rig.node.map.counts()[0] == 0


def test_depth_with_no_returns_leaves_map_unknown(rig):
    rig.publish_static(); rig.spin(0.5)
    t = rig.body_t + 2.5 * (rig.body_R @ np.array([1.0, 0, 0])) + np.array([0, 0, -0.35])
    drive(rig, 'front_camera', t, nan=True)
    o, f, u = rig.node.map.counts()
    assert o == 0, 'an all-NaN depth frame (e.g. glass) must create no obstacle'
    # 2026-11-10 body_clear: the only free voxels allowed are the vehicle's own body volume (pose-based, not from the empty depth frame)
    from drone_three_mapping.voxel_map import FREE
    vm = rig.node.map; fr = vm.index_to_world_center(np.argwhere(vm.state_grid() == FREE))
    r, hh = rig.node.body_clear[1], rig.node.body_clear[2]
    assert np.all(np.hypot(fr[:, 0] - rig.body_t[0], fr[:, 1] - rig.body_t[1]) <= r + 1e-6) and np.all(np.abs(fr[:, 2] - rig.body_t[2]) <= hh + 1e-6), \
        'free space only inside the body cylinder'


def test_status_message(rig):
    rig.publish_static(); rig.spin(0.5)
    got = []
    rig.h.create_subscription(MapStatus, '/mapping/map_status', got.append, QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1))
    t = rig.body_t + 2.5 * (rig.body_R @ np.array([1.0, 0, 0])) + np.array([0, 0, -0.35])
    drive(rig, 'front_camera', t)
    rig.spin(1.5)
    assert got and got[-1].memory_bytes == rig.node.map.memory_bytes and list(got[-1].camera_names) == ['front_camera', 'rear_camera']
    assert got[-1].state in (MapStatus.DEGRADED,) and 'rear_camera' in got[-1].reason       # rear sent nothing -> reported, not hidden


def test_map_topic_derived_from_3d_and_metadata(rig):
    from nav_msgs.msg import MapMetaData, OccupancyGrid
    tl = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
    maps, metas = [], []
    rig.h.create_subscription(OccupancyGrid, '/map', maps.append, tl)
    rig.h.create_subscription(MapMetaData, '/map_metadata', metas.append, tl)
    rig.publish_static(); rig.spin(0.5)
    t = rig.body_t + 2.5 * (rig.body_R @ np.array([1.0, 0, 0])) + np.array([0, 0, -0.1])
    drive(rig, 'front_camera', t); rig.spin(1.5)
    assert maps and metas
    g = maps[-1]; mi = g.info
    assert g.header.frame_id == 'map' and mi.width * mi.height == len(g.data) and abs(mi.resolution - 0.1) < 1e-6
    col = int((t[0] - mi.origin.position.x) / mi.resolution); row = int((t[1] - mi.origin.position.y) / mi.resolution)
    d = np.array(g.data).reshape(mi.height, mi.width)
    assert d[row - 1:row + 2, col - 1:col + 2].max() == 100, 'obstacle seen by the front camera is occupied in /map at its map position'
    assert (d == 0).any() and (d == -1).any() and (d == 100).any()
    assert metas[-1].width == mi.width


def test_no_map_without_pose():
    from nav_msgs.msg import OccupancyGrid
    r = Rig(with_pose=False)
    try:
        got = []
        r.h.create_subscription(OccupancyGrid, '/map', got.append, QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1))
        r.spin(1.5)
        assert not got, '/map must not be published at a guessed height when no pose exists'
    finally:
        r.close()
