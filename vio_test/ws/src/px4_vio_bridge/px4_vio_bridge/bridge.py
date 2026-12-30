"""STAGE H (optional, separate): /vio/odometry (odom ENU-like / base_link FLU) -> PX4 /fmu/in/vehicle_visual_odometry.

Requires px4_msgs built in the workspace, matching the PX4 firmware version, and MicroXRCEAgent running.
Only forwards samples while /vio/valid is true. Throttled (default 50 Hz) because EKF2 fuses EV at <= ~50 Hz.

Frames:
  odom (x fwd-at-init, y left, z up; yaw arbitrary)  ->  PX4 POSE_FRAME_FRD (x fwd-at-init, y right, z down)
  base_link FLU                                     ->  PX4 body FRD
  Because VIO heading is not referenced to north, POSE_FRAME_FRD is used (not NED): EKF2 then treats EV yaw
  as relative. Velocity is sent in BODY_FRD.
"""
import json
import math
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, String

try:
    from px4_msgs.msg import VehicleOdometry
except ImportError:  # pragma: no cover
    VehicleOdometry = None

F = np.diag([1.0, -1.0, -1.0])   # FLU<->FRD and (fwd,left,up)<->(fwd,right,down): same flip


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def R_to_wxyz(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[0] = (R[k, j] - R[j, k]) / s
    q[1 + i] = 0.25 * s
    q[1 + j] = (R[j, i] + R[i, j]) / s
    q[1 + k] = (R[k, i] + R[i, k]) / s
    return q


class Bridge(Node):
    def __init__(self):
        super().__init__('px4_vio_bridge')
        if VehicleOdometry is None:
            raise RuntimeError('px4_msgs not found: build px4_msgs (matching your PX4 version) in this workspace')
        self.rate = self.declare_parameter('rate_hz', 50.0).value
        self.topic = self.declare_parameter('px4_topic', '/fmu/in/vehicle_visual_odometry').value
        self.min_var = self.declare_parameter('min_variance', 1e-4).value
        self.valid = False
        self.epoch = 0
        self.state = 'INITIALIZING'
        self.last_t = 0.0
        self.sent = 0
        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(VehicleOdometry, self.topic, px4_qos)
        self.create_subscription(Odometry, '/vio/odometry', self.on_odom, 20)
        self.create_subscription(Bool, '/vio/valid', lambda m: setattr(self, 'valid', m.data), 10)
        self.create_subscription(String, '/vio/status', self.on_status, 10)
        self.create_timer(5.0, lambda: self.get_logger().info(f'sent {self.sent} msgs, vio state {self.state}'))

    def on_status(self, m):
        s = json.loads(m.data)
        self.epoch = int(s.get('epoch', 0))
        self.state = s.get('state', '?')

    def on_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not self.valid or t - self.last_t < 1.0 / self.rate:
            return
        self.last_t = t
        p, q, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        R_odom_flu = quat_to_R(q.x, q.y, q.z, q.w)
        R_frd = F @ R_odom_flu @ F            # pose frame FRD, body FRD
        o = VehicleOdometry()
        us = int(self.get_clock().now().nanoseconds / 1000)
        o.timestamp = us
        o.timestamp_sample = int(t * 1e6)
        o.pose_frame = VehicleOdometry.POSE_FRAME_FRD
        o.position = [float(x) for x in F @ np.array([p.x, p.y, p.z])]
        o.q = [float(x) for x in R_to_wxyz(R_frd)]
        o.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD
        o.velocity = [float(x) for x in F @ np.array([v.x, v.y, v.z])]
        o.angular_velocity = [float(x) for x in F @ np.array([w.x, w.y, w.z])]
        c = m.pose.covariance
        tc = m.twist.covariance
        o.position_variance = [max(float(c[i]), self.min_var) for i in (0, 7, 14)]
        o.orientation_variance = [max(float(c[i]), self.min_var) for i in (21, 28, 35)]
        o.velocity_variance = [max(float(tc[i]), self.min_var) for i in (0, 7, 14)]
        o.reset_counter = self.epoch & 0xFF
        o.quality = 100 if self.state == 'OK' else 30
        self.pub.publish(o)
        self.sent += 1


def main():
    rclpy.init()
    n = Bridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
