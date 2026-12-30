"""ROS-level test of camera_sync_node with FAKE cameras (no Gazebo, no hardware). Two cameras run side by side; faults are injected into one
(outage, blind depth, desync) and the other must stay healthy. Wall-clock based with short timeouts; generous polling to tolerate a loaded host.
Run with an isolated domain (set by CMake: ROS_DOMAIN_ID=77) and localhost-only discovery."""
import copy
import os
import tempfile
import threading
import time

os.environ.setdefault('ROS_DOMAIN_ID', '77')
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import numpy as np
import pytest
import rclpy
import yaml
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu

from conftest import load

pytest.importorskip('drone_three_interfaces', reason='source install/setup.bash after building drone_three_interfaces')
from drone_three_interfaces.msg import CameraHealth, SyncedPair  # noqa: E402
from drone_three_camera.sync_node import CameraSyncNode  # noqa: E402

STATE = {0: 'STARTING', 1: 'OK', 2: 'DEGRADED', 3: 'STALE', 4: 'LOST', 5: 'RECOVERING'}


class FakeCamera(Node):
    def __init__(self, name):
        super().__init__('fake_' + name)
        self.name = name
        self.ctl = dict(color=True, depth=True, blind=False, skew=0.0, imu=True)
        self.pc = self.create_publisher(Image, '/%s/color/image_raw' % name, qos_profile_sensor_data)
        self.pd = self.create_publisher(Image, '/%s/aligned_depth_to_color/image_raw' % name, qos_profile_sensor_data)
        self.pi = self.create_publisher(Imu, '/%s/imu' % name, qos_profile_sensor_data)
        self.create_timer(1 / 30.0, self.tick)

    def _img(self, enc, stamp, data, step):
        m = Image()
        m.header.stamp = stamp
        m.header.frame_id = self.name + '_color_optical_frame'
        m.height, m.width, m.encoding, m.step, m.data = 24, 32, enc, step, data
        return m

    def tick(self):
        now = self.get_clock().now()
        if self.ctl['color']:
            self.pc.publish(self._img('rgb8', now.to_msg(), bytes(32 * 24 * 3), 32 * 3))
        if self.ctl['depth']:
            v = 0.0 if self.ctl['blind'] else 2.0
            st = (now + rclpy.duration.Duration(seconds=self.ctl['skew'])).to_msg()
            self.pd.publish(self._img('32FC1', st, np.full(32 * 24, v, np.float32).tobytes(), 32 * 4))
        if self.ctl['imu']:
            m = Imu()
            m.header.stamp = now.to_msg()
            self.pi.publish(m)


class Collector(Node):
    def __init__(self, names):
        super().__init__('collector')
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.health = {n: [] for n in names}
        self.pairs = {n: [] for n in names}
        self.lock = threading.Lock()
        for n in names:
            self.create_subscription(CameraHealth, '/%s/health' % n, lambda m, n=n: self._h(n, m), latched)
            self.create_subscription(SyncedPair, '/%s/sync/pair' % n, lambda m, n=n: self.pairs[n].append(m), qos_profile_sensor_data)

    def _h(self, n, m):
        with self.lock:
            self.health[n].append((time.time(), m))

    def states(self, n, since=0.0):
        with self.lock:
            return [(t, m) for t, m in self.health[n] if t >= since]


def wait_for(pred, timeout, step=0.05):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(step)
    return False


@pytest.fixture(scope='module')
def rig():
    rclpy.init()
    fast = dict(stale_timeout_s=0.3, lost_timeout_s=1.0, startup_timeout_s=5.0, recovery_hold_s=0.6, fps_window_s=1.0, drop_window_s=2.0,
                anomaly_window_s=2.0, report_rate_hz=20.0, pair_timeout_s=0.6, min_fps_ratio=0.5)
    tmp = tempfile.mkdtemp()
    base = load('front_camera.yaml')['front_camera']
    names = ['tcam_a', 'tcam_b']
    nodes = []
    for n in names:
        c = copy.deepcopy(base)
        c['topics'] = {k: v.replace('/front_camera/', '/%s/' % n) for k, v in c['topics'].items()}
        c['health'].update(fast)
        c['health']['imu_required'] = False
        path = os.path.join(tmp, n + '.yaml')
        yaml.safe_dump({n: c}, open(path, 'w'))
        nodes.append(CameraSyncNode('sync_' + n, [Parameter('camera', value=n), Parameter('config_file', value=path)]))
    fakes = {n: FakeCamera(n) for n in names}
    col = Collector(names)
    ex = MultiThreadedExecutor(num_threads=6)
    for x in nodes + list(fakes.values()) + [col]:
        ex.add_node(x)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    yield fakes, col
    ex.shutdown()
    for x in nodes + list(fakes.values()) + [col]:
        x.destroy_node()
    rclpy.shutdown()


def last_state(col, n):
    s = col.states(n)
    return STATE[s[-1][1].state] if s else None


def test_01_healthy_cameras_reach_ok_with_preserved_stamps_and_pairs(rig):
    fakes, col = rig
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'OK' and last_state(col, 'tcam_b') == 'OK', 15), (last_state(col, 'tcam_a'), last_state(col, 'tcam_b'))
    m = col.states('tcam_a')[-1][1]
    assert m.camera_name == 'tcam_a' and m.data_flowing and m.reason == '' and m.synced_pairs > 5
    assert 15 < m.color_fps < 40 and 15 < m.depth_fps < 40
    assert 0.5 < m.valid_depth_fraction <= 1.0
    p = col.pairs['tcam_a'][-1]
    assert p.camera_name == 'tcam_a' and p.header.stamp == p.color_stamp           # colour stamp preserved, untouched
    assert p.skew_s < 0.02 and abs((p.depth_stamp.sec + p.depth_stamp.nanosec * 1e-9) - (p.color_stamp.sec + p.color_stamp.nanosec * 1e-9)) < 0.02


def test_02_depth_outage_goes_stale_recovers_and_the_other_camera_is_unaffected(rig):
    fakes, col = rig
    t0 = time.time()
    fakes['tcam_a'].ctl['depth'] = False
    assert wait_for(lambda: last_state(col, 'tcam_a') in ('STALE', 'LOST'), 5)
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'LOST', 5)
    fakes['tcam_a'].ctl['depth'] = True
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'RECOVERING', 5)
    assert not col.states('tcam_a')[-1][1].data_flowing                              # not trustworthy while recovering
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'OK', 8)
    seq = [STATE[m.state] for _, m in col.states('tcam_a', t0)]
    assert seq.index('RECOVERING') > seq.index('LOST') and 'OK' not in seq[seq.index('LOST'):seq.index('RECOVERING')]   # LOST -> RECOVERING -> OK, never LOST -> OK
    assert col.states('tcam_a')[-1][1].stale_events >= 1
    other = {STATE[m.state] for _, m in col.states('tcam_b', t0)}
    assert not other & {'STALE', 'LOST', 'RECOVERING'}, other                       # independence: rear-style camera never noticed


def test_03_blind_depth_is_degraded_not_ok(rig):
    fakes, col = rig
    fakes['tcam_a'].ctl['blind'] = True
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'DEGRADED' and 'blind' in col.states('tcam_a')[-1][1].reason, 6)
    assert col.states('tcam_a')[-1][1].valid_depth_fraction < 0.05
    fakes['tcam_a'].ctl['blind'] = False
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'OK', 8)


def test_04_colour_outage_is_also_fatal_because_colour_is_required(rig):
    fakes, col = rig
    fakes['tcam_b'].ctl['color'] = False
    assert wait_for(lambda: last_state(col, 'tcam_b') in ('STALE', 'LOST'), 5)
    assert last_state(col, 'tcam_a') in ('OK', 'DEGRADED')
    fakes['tcam_b'].ctl['color'] = True
    assert wait_for(lambda: last_state(col, 'tcam_b') == 'OK', 10)


def test_05_desynchronised_streams_are_degraded(rig):
    fakes, col = rig
    fakes['tcam_a'].ctl['skew'] = -0.15                                             # depth stamps 150 ms in the past: not 'future', not an outage - only the latency mismatch shows it
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'DEGRADED' and 'latency' in col.states('tcam_a')[-1][1].reason, 8), col.states('tcam_a')[-1][1].reason
    fakes['tcam_a'].ctl['skew'] = 0.0
    assert wait_for(lambda: last_state(col, 'tcam_a') == 'OK', 10)


def test_06_optional_imu_loss_is_degraded_only(rig):
    fakes, col = rig
    fakes['tcam_b'].ctl['imu'] = False
    assert wait_for(lambda: last_state(col, 'tcam_b') == 'DEGRADED' and 'IMU' in col.states('tcam_b')[-1][1].reason, 5)
    assert col.states('tcam_b')[-1][1].data_flowing
    fakes['tcam_b'].ctl['imu'] = True
    assert wait_for(lambda: last_state(col, 'tcam_b') == 'OK', 8)
