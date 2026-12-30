"""vio_adapter_node: vio_guard's JSON /vio/status (std_msgs/String, vio_test, unchanged) -> what the drone_three stack consumes.

  /vio_adapter/status    drone_three_interfaces/VioStatus  (mission manager; topic set by flight_controller.yaml mission.vio_status_topic)
  /vio/tracking_quality  std_msgs/Float32                  (local planner speed governor: <0.7 slows, <0.3 stops)
State map: INITIALIZING -> UNINITIALIZED, OK -> TRACKING, DEGRADED -> DEGRADED, LOST -> LOST; after LOST the first OK samples are RECOVERING for
recovery_hold_s. No status for stale_s => LOST (silence is never OK). Quality: TRACKING 1.0, DEGRADED 0.5, RECOVERING 0.4, else 0."""
import json
import math
import time

import rclpy
from drone_three_interfaces.msg import VioStatus
from rclpy.node import Node
from std_msgs.msg import Float32, String


def convert(js, age_s, was_lost_since, now, recovery_hold_s=1.0):
    """Pure function (unit-tested): decoded guard JSON (or None) -> (state, name, quality, usable, lost_since)."""
    if js is None or age_s > 0.5:
        st = 'LOST'
    else:
        st = str(js.get('state', 'LOST'))
    if st == 'LOST':
        return VioStatus.LOST, 'LOST', 0.0, False, now          # time of the LAST lost sample: the recovery hold counts from the end of the loss
    if st == 'INITIALIZING':
        return VioStatus.UNINITIALIZED, 'UNINITIALIZED', 0.0, False, was_lost_since
    if was_lost_since is not None and now - was_lost_since < recovery_hold_s:
        return VioStatus.RECOVERING, 'RECOVERING', 0.4, False, was_lost_since
    if st == 'OK':
        return VioStatus.TRACKING, 'TRACKING', 1.0, True, None
    if st == 'DEGRADED':
        return VioStatus.DEGRADED, 'DEGRADED', 0.5, True, None
    return VioStatus.LOST, 'LOST', 0.0, False, now


class VioAdapter(Node):
    def __init__(self):
        super().__init__('vio_adapter')
        self.declare_parameter('recovery_hold_s', 1.0)
        self.js, self.t_rx, self.lost_since, self.prev = None, -1e9, None, None
        self.create_subscription(String, '/vio/status', self._rx, 10)
        self.p_status = self.create_publisher(VioStatus, '/vio_adapter/status', 5)
        self.p_q = self.create_publisher(Float32, '/vio/tracking_quality', 5)
        self.create_timer(0.1, self._tick)

    def _rx(self, m):
        try:
            self.js = json.loads(m.data)
        except ValueError:
            self.js = None
        self.t_rx = time.monotonic()

    def _tick(self):
        now = time.monotonic()
        state, name, q, usable, self.lost_since = convert(self.js, now - self.t_rx, self.lost_since, now, float(self.get_parameter('recovery_hold_s').value))
        if name != self.prev:
            self.get_logger().info('VIO %s (%s)' % (name, (self.js or {}).get('reason', 'no /vio/status')))
            self.prev = name
        js = self.js or {}
        m = VioStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.backend, m.state, m.state_name, m.reason = 'openvins', state, name, str(js.get('reason', 'no status from vio_guard'))
        m.tracking_quality, m.features_tracked = float(q), int(js.get('features', 0) or 0)
        m.odom_rate_hz = float(js.get('odom_rate_hz', 0.0) or 0.0)
        m.odom_age_s = float(max(now - self.t_rx, 0.0))
        m.position_std_m = m.orientation_std_rad = m.speed_m_s = float('nan')      # not in the guard's status; the guard itself already gates on them
        m.reset_counter, m.pose_usable = int(js.get('epoch', 0) or 0), bool(usable)
        self.p_status.publish(m)
        self.p_q.publish(Float32(data=float(q)))


def main():
    rclpy.init()
    n = VioAdapter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
