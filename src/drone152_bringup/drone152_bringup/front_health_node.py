"""front_health_node: /front_camera/health (CameraHealth) for the VIO D435i, which has NO colour stream.

drone_three's camera_sync_node judges colour+depth+IMU. The VIO camera (vio_test, unchanged) runs infra1/infra2/IMU/depth only, so this node feeds
the SAME drone_three_camera.health.CameraHealthMonitor from the depth stream alone (depth also stands in for the colour stream, and every frame is a
perfect 'pair'). The IMU is not monitored here: vio_guard already judges the IMU/VIO, and decoding 400 Hz IMU in Python costs about half a core.
What it still catches: depth silent (STALE/LOST), dropped frames, timestamp anomalies, blind/covered lens (valid depth fraction), slow rate."""
import os

import rclpy
import yaml
from drone_three_camera import health as H
from drone_three_camera.sync_node import stamp_s, valid_fraction
from drone_three_interfaces.msg import CameraHealth
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image


class FrontHealth(Node):
    def __init__(self):
        super().__init__('front_camera_health')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        cfg = yaml.safe_load(open(os.path.join(d, 'front_camera.yaml')))['front_camera']
        h = dict(cfg['health']); h['imu_required'] = False; h['require_pairs'] = False
        self.topic, self.health_topic = cfg['topics']['depth'], cfg['topics']['health']
        self.stride = int(h.get('depth_sample_stride', 8))
        self.mon = H.CameraHealthMonitor({k: v for k, v in h.items() if k in H.DEFAULTS}, t0=self.now())
        self.n, self.vf = 0, 1.0
        self.create_subscription(Image, self.topic, self._depth, qos_profile_sensor_data)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(CameraHealth, self.health_topic, latched)
        self.create_timer(1.0 / float(h['report_rate_hz']), self._report)
        self.get_logger().info('front camera health from %s (depth only; IMU judged by vio_guard)' % self.topic)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _depth(self, m):
        now, st = self.now(), stamp_s(m.header.stamp)
        self.n += 1
        if self.n % 10 == 1:                                    # content check on every 10th frame only (60 Hz stream)
            self.vf = valid_fraction(m, self.stride)
        self.mon.on_color(now, st)
        self.mon.on_depth(now, st, self.vf)
        self.mon.on_pair(0.0, now)

    def _report(self):
        r = self.mon.evaluate(self.now())
        m = CameraHealth()
        m.header.stamp = self.get_clock().now().to_msg()
        m.camera_name = 'front_camera'
        m.state, m.state_name, m.reason = r.state, r.name, r.reason
        m.data_flowing, m.color_ok, m.depth_ok, m.imu_ok, m.imu_required = r.data_flowing, r.color_ok, r.depth_ok, r.imu_ok, False
        m.color_fps, m.depth_fps, m.imu_hz = float(r.color_fps), float(r.depth_fps), float(r.imu_hz)
        m.color_age_s, m.depth_age_s, m.imu_age_s = float(r.color_age), float(r.depth_age), float(r.imu_age)
        m.color_dropped_frames, m.depth_dropped_frames, m.drops_in_window = r.color_dropped, r.depth_dropped, r.drops_in_window
        m.timestamp_anomalies, m.stale_events = r.anomalies, r.stale_events
        m.valid_depth_fraction, m.sync_skew_s, m.synced_pairs = float(r.valid_depth_fraction), float(r.sync_skew), r.synced_pairs
        m.recovery_remaining_s = float(r.recovery_remaining)
        self.pub.publish(m)


def main():
    rclpy.init()
    n = FrontHealth()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
