"""camera_sync_node: ONE camera's colour/depth synchronisation + health (run one instance per camera => independent status).

  * matches colour with depth (message_filters ApproximateTime, window sync_slop_s) and publishes header-only SyncedPair on /<cam>/sync/pair;
    sensor timestamps are never modified, no pixels are copied (cheap on the ARM companion computer);
  * feeds drone_three_camera.health.CameraHealthMonitor with every frame and publishes drone_three_interfaces/CameraHealth on /<cam>/health
    (transient-local, so late joiners get the latest state) plus a diagnostic_msgs entry on /diagnostics;
  * measures depth content (valid-pixel fraction on a subsampled grid) so a covered or blind lens is detected, not assumed fine.
Works identically on simulated and real topics (names come from config/<camera>.yaml)."""
import time

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from drone_three_interfaces.msg import CameraHealth, SyncedPair
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu

from . import health as H


def stamp_s(t):
    return t.sec + t.nanosec * 1e-9


def valid_fraction(msg, stride):
    """Fraction of usable depth pixels (finite and > 0) on a subsampled grid; -1 if the encoding is unknown."""
    try:
        if msg.encoding == '32FC1':
            a = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)[::stride, ::stride]
            return float(np.count_nonzero(np.isfinite(a) & (a > 0))) / a.size
        if msg.encoding == '16UC1':
            a = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)[::stride, ::stride]
            return float(np.count_nonzero(a)) / a.size
    except ValueError:
        pass
    return -1.0


class CameraSyncNode(Node):
    def __init__(self, node_name='camera_sync_node', parameter_overrides=None):
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        self.declare_parameter('camera', 'front_camera')
        self.declare_parameter('config_file', '')
        self.declare_parameter('overrides_yaml', '')              # optional '{key: value}' health overrides (tests, tuning)
        cam = self.get_parameter('camera').value
        cfg = yaml.safe_load(open(self.get_parameter('config_file').value))[cam]
        h = dict(cfg['health'])
        ov = self.get_parameter('overrides_yaml').value
        if ov:
            h.update(yaml.safe_load(ov))
        self.cam, self.topics, self.hcfg = cam, cfg['topics'], h
        self.stride = int(h.get('depth_sample_stride', 8))
        t0 = self.now()
        self.mon = H.CameraHealthMonitor({k: v for k, v in h.items() if k in H.DEFAULTS}, t0=t0)

        depth_topic = self.topics['aligned_depth' if h['sync_depth_stream'] == 'aligned_depth' else 'depth']
        self.color_sub = Subscriber(self, Image, self.topics['color'], qos_profile=qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, depth_topic, qos_profile=qos_profile_sensor_data)
        self.color_sub.registerCallback(self._color)
        self.depth_sub.registerCallback(self._depth)
        self.sync = ApproximateTimeSynchronizer([self.color_sub, self.depth_sub], queue_size=10, slop=float(h['sync_slop_s']))
        self.sync.registerCallback(self._pair)
        # A camera without an IMU (rear D435) has no 'imu' topic: nothing is subscribed or monitored. A REQUIRED imu without a topic is a config error.
        imu_topic = self.topics.get('imu')
        if imu_topic:
            self.create_subscription(Imu, imu_topic, self._imu, qos_profile_sensor_data)
        elif h['imu_required']:
            raise RuntimeError('%s: imu_required is true but config has no imu topic' % cam)

        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_health = self.create_publisher(CameraHealth, self.topics['health'], latched)
        self.pub_pair = self.create_publisher(SyncedPair, '/%s/sync/pair' % cam, qos_profile_sensor_data)
        self.pub_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.cpu_s, self.frames = 0.0, 0
        self.create_timer(1.0 / float(h['report_rate_hz']), self._report)
        self.get_logger().info('%s: monitoring %s + %s (imu %s, required=%s)' % (cam, self.topics['color'], depth_topic, imu_topic or 'none (device has no IMU)', h['imu_required']))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _color(self, m):
        t = time.process_time()
        self.mon.on_color(self.now(), stamp_s(m.header.stamp))
        self.cpu_s += time.process_time() - t

    def _depth(self, m):
        t = time.process_time()
        self.mon.on_depth(self.now(), stamp_s(m.header.stamp), valid_fraction(m, self.stride))
        self.cpu_s += time.process_time() - t

    def _imu(self, m):
        self.mon.on_imu(self.now(), stamp_s(m.header.stamp))

    def _pair(self, c, d):
        skew = abs(stamp_s(c.header.stamp) - stamp_s(d.header.stamp))
        self.mon.on_pair(skew, self.now())
        out = SyncedPair()
        out.header = c.header                                      # original colour stamp + frame, untouched
        out.camera_name = self.cam
        out.color_stamp, out.depth_stamp = c.header.stamp, d.header.stamp
        out.skew_s = float(skew)
        self.pub_pair.publish(out)

    def _report(self):
        now = self.now()
        r = self.mon.evaluate(now)
        m = CameraHealth()
        m.header.stamp = self.get_clock().now().to_msg()
        m.camera_name = self.cam
        m.state, m.state_name, m.reason = r.state, r.name, r.reason
        m.data_flowing, m.color_ok, m.depth_ok, m.imu_ok, m.imu_required = r.data_flowing, r.color_ok, r.depth_ok, r.imu_ok, r.imu_required
        m.color_fps, m.depth_fps, m.imu_hz = float(r.color_fps), float(r.depth_fps), float(r.imu_hz)
        m.color_age_s, m.depth_age_s, m.imu_age_s = float(r.color_age), float(r.depth_age), float(r.imu_age)
        m.color_dropped_frames, m.depth_dropped_frames, m.drops_in_window = r.color_dropped, r.depth_dropped, r.drops_in_window
        m.timestamp_anomalies, m.stale_events = r.anomalies, r.stale_events
        m.valid_depth_fraction, m.sync_skew_s, m.synced_pairs = float(r.valid_depth_fraction), float(r.sync_skew), r.synced_pairs
        m.recovery_remaining_s = float(r.recovery_remaining)
        self.pub_health.publish(m)
        d = DiagnosticArray()
        d.header = m.header
        st = DiagnosticStatus()
        st.name, st.hardware_id = '%s camera' % self.cam, self.cam
        st.level = DiagnosticStatus.OK if r.state == H.OK else DiagnosticStatus.ERROR if r.state in (H.STALE, H.LOST) else DiagnosticStatus.WARN   # constants are bytes in Jazzy
        st.message = r.name + (': ' + r.reason if r.reason else '')
        st.values = [KeyValue(key='color_fps', value='%.1f' % r.color_fps), KeyValue(key='depth_fps', value='%.1f' % r.depth_fps),
                     KeyValue(key='dropped', value=str(r.color_dropped + r.depth_dropped)), KeyValue(key='valid_depth', value='%.3f' % r.valid_depth_fraction),
                     KeyValue(key='monitor_cpu_s', value='%.2f' % self.cpu_s)]
        d.status.append(st)
        self.pub_diag.publish(d)


def main():
    rclpy.init()
    rclpy.spin(CameraSyncNode())
