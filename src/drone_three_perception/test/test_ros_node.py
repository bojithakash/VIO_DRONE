"""perception_node on synthetic scans (real node, real TF): moving blob with evidence -> confirmed moving track, velocity, risk; static wall -> no dynamic track."""
import os, time
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from conftest import CONFIG
from drone_three_interfaces.msg import CollisionRisk, DynamicObjectArray, ObstacleArray
from drone_three_perception.perception_node import PerceptionNode

FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'dynamic_evidence'))]


class Rig:
    def __init__(self):
        rclpy.init()
        os.environ['DRONE_THREE_CONFIG_DIR'] = CONFIG
        self.n = PerceptionNode()
        self.h = Node('rig')
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.n); self.ex.add_node(self.h)
        self.tf = TransformBroadcaster(self.h)
        self.pub = {c: self.h.create_publisher(PointCloud2, '/mapping/%s_scan' % c, 5) for c in ('front', 'rear')}
        self.got = dict(dyn=[], obs=[], risk=[])
        self.h.create_subscription(DynamicObjectArray, '/perception/dynamic_objects', self.got['dyn'].append, 5)
        self.h.create_subscription(ObstacleArray, '/perception/obstacles', self.got['obs'].append, 5)
        self.h.create_subscription(CollisionRisk, '/perception/collision_risk', self.got['risk'].append, 5)
        self.rng = np.random.default_rng(0)

    def spin(self, s):
        t = time.time()
        while time.time() - t < s: self.ex.spin_once(timeout_sec=0.005)

    def scan(self, cam, center, evidence, wall=True, floor=False, t=None):
        stamp = self.h.get_clock().now().to_msg()
        tf = TransformStamped(); tf.header.stamp = stamp; tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
        tf.transform.translation.z = 1.5; tf.transform.rotation.w = 1.0; self.tf.sendTransform(tf)
        blob = np.asarray(center) + self.rng.normal(0, 0.1, (60, 3))
        pts = [np.c_[blob, np.full(60, 1.0 if evidence else 0.0)]]
        if wall:
            y, z = np.meshgrid(np.linspace(-3, 3, 30), np.linspace(0.3, 2.5, 20))
            pts.append(np.c_[np.full(y.size, 5.0), y.ravel(), z.ravel(), np.zeros(y.size)])
        if floor:                                                   # floor plane right under the object's feet (z noise 2 cm)
            gx, gy = np.meshgrid(np.linspace(0, 6, 60), np.linspace(-3, 3, 60))
            pts.append(np.c_[gx.ravel(), gy.ravel(), self.rng.normal(0.0, 0.02, gx.size), np.zeros(gx.size)])
        h = Header(); h.stamp, h.frame_id = stamp, 'map'
        self.pub[cam].publish(point_cloud2.create_cloud(h, FIELDS, np.vstack(pts).astype(np.float32)))

    def close(self):
        self.n.destroy_node(); self.h.destroy_node(); rclpy.shutdown()


@pytest.fixture
def rig():
    r = Rig(); r.spin(0.5); yield r; r.close()


def test_moving_object_tracked_and_risk_reported(rig):
    t0 = time.time()
    while time.time() - t0 < 3.0:
        t = time.time() - t0
        rig.scan('front', [4.0 - 0.9 * t, 0.0, 1.5], True)        # walks towards the drone (at x=0) at 0.9 m/s
        rig.spin(1 / 15)
    rig.spin(0.3)
    d = rig.got['dyn'][-1]
    mov = [o for o in d.objects if o.is_moving]
    assert len(mov) == 1, [(o.id, o.state, o.speed) for o in d.objects]
    assert abs(mov[0].velocity.x + 0.9) < 0.25 and abs(mov[0].velocity.y) < 0.25
    ob = rig.got['obs'][-1].obstacles
    assert any(o.is_dynamic and o.track_id == mov[0].id for o in ob)
    assert any((not o.is_dynamic) and o.size.y > 2.5 for o in ob), 'the wall is an obstacle but never dynamic'
    r = rig.got['risk'][-1]
    assert r.objects_considered == 1 and r.level >= CollisionRisk.LOW


def test_object_without_evidence_is_never_a_dynamic_track(rig):
    t0 = time.time()
    while time.time() - t0 < 2.0:
        rig.scan('front', [3.0, 0.0, 1.5], False); rig.spin(1 / 15)
    rig.spin(0.3)
    assert all(len(d.objects) == 0 for d in rig.got['dyn'])
    assert rig.got['obs'][-1].obstacles, 'static clusters still reported as obstacles'
    assert rig.got['risk'][-1].level == CollisionRisk.NONE


def test_rear_scan_object_tracked(rig):
    t0 = time.time()
    while time.time() - t0 < 2.5:
        t = time.time() - t0
        rig.scan('rear', [-3.0 + 0.0 * t, 1.0 - 0.8 * t, 1.5], True, wall=False); rig.spin(1 / 15)
    rig.spin(0.3)
    mov = [o for o in rig.got['dyn'][-1].objects if o.is_moving]
    assert len(mov) == 1 and mov[0].velocity.y < -0.4
    assert any(o.camera == 'rear_camera' for o in rig.got['obs'][-1].obstacles)


def test_floor_contact_does_not_merge_object_into_floor_cluster(rig):
    t0 = time.time()
    while time.time() - t0 < 3.0:
        t = time.time() - t0
        rig.scan('front', [4.0 - 0.9 * t, 0.0, 0.3], True, wall=False, floor=True)     # blob 0.3 m above a dense noisy floor
        rig.spin(1 / 15)
    rig.spin(0.3)
    mov = [o for o in rig.got['dyn'][-1].objects if o.is_moving]
    assert len(mov) == 1 and abs(mov[0].velocity.x + 0.9) < 0.25
    assert all(o.size.x < 2.5 for o in rig.got['obs'][-1].obstacles)
