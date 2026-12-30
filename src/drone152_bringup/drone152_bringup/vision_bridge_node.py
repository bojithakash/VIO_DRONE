"""VIO -> PX4 vision bridge (replaces vio_test's px4_vio_bridge in drone_1.5.2; vio_test itself is untouched).

/vio/odometry (the VIO's map frame = ENU-like: x = forward at start, y left, z up; body = base_link FLU, the D435i IMU) is sent to PX4 as /fmu/in/vehicle_visual_odometry
in the PX4 local frame NED / body FRD:  N = y_map, E = x_map, D = -z_map   (map treated as ENU).  The same convention px4_bridge uses to send setpoints, so the map<->PX4 alignment
is the identity and "NED values to move" are plain NED.  EKF2 (EKF2_EV_CTRL) fuses position and yaw (velocity is sent as NaN = unknown, see send_velocity); mag/GPS/baro stay off, so EV yaw IS the heading.

  * pose_frame = POSE_FRAME_NED, q = rotation FRD body -> NED, velocity_frame = VELOCITY_FRAME_NED, angular velocity in FRD.
  * Only while the VIO says it is valid (state OK / DEGRADED); quality 100 / 40 so EKF2_EV_QMIN can reject a degraded estimate; reset_counter follows the VIO epoch
    (OpenVINS restart / re-initialisation -> EKF2 resets its EV states instead of seeing a jump).
  * Time: stamped on the NODE clock: timestamp = now, timestamp_sample = now - age of the measurement (so EKF2 compensates the VIO latency).
    Real drone: node clock = host wall clock, and PX4's uXRCE client converts both fields to PX4 time with its time sync (UXRCE_DDS_SYNCT=1, default).
    SITL: node clock = Gazebo sim time = PX4's clock (lockstep), and the SITL airframe sets UXRCE_DDS_SYNCT=0 (no conversion). Wall-clock stamps do NOT work in SITL:
    the wall<->sim offset drifts with the real-time factor, EKF2 got the vision samples at the wrong time, rejected them and the height drifted (up/down, crash).
  * <= 50 Hz (EKF2 fuses EV at most about that often)."""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

NAN = float('nan')

try:
    from px4_msgs.msg import VehicleOdometry
except ImportError:  # pragma: no cover
    VehicleOdometry = None

T_NED_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])      # ENU -> NED
F = np.diag([1.0, -1.0, -1.0])                                                     # FLU <-> FRD


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def R_to_wxyz(R):
    t = float(np.trace(R))
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R))); j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s; q[1 + i] = 0.25 * s; q[1 + j] = (R[j, i] + R[i, j]) / s; q[1 + k] = (R[k, i] + R[i, k]) / s
    if q[0] < 0:
        q = [-v for v in q]
    return q


def enu_flu_to_ned_frd(p_enu, R_enu_flu, v_flu, w_flu):
    """Position / orientation / velocity / angular velocity of the body in the map (ENU, FLU body) -> PX4 (NED, FRD body).
    returns p_ned, R_ned_frd, v_ned (velocity in the NED frame), w_frd"""
    p_ned = T_NED_ENU @ np.asarray(p_enu, float)
    R_ned_frd = T_NED_ENU @ R_enu_flu @ F
    v_ned = R_ned_frd @ (F @ np.asarray(v_flu, float))                              # twist is expressed in the body frame (nav_msgs/Odometry child frame)
    return p_ned, R_ned_frd, v_ned, F @ np.asarray(w_flu, float)


def yaw_ned(R_ned_frd):
    return math.atan2(R_ned_frd[1, 0], R_ned_frd[0, 0])


class VisionBridge(Node):
    def __init__(self):
        super().__init__('vision_bridge')
        if VehicleOdometry is None:
            raise RuntimeError('px4_msgs not found: build px4_msgs (matching the PX4 firmware) in this workspace')
        self.rate = float(self.declare_parameter('rate_hz', 50.0).value)
        self.topic = self.declare_parameter('px4_topic', '/fmu/in/vehicle_visual_odometry').value
        self.min_var = float(self.declare_parameter('min_variance', 1e-4).value)
        self.send_degraded = bool(self.declare_parameter('send_degraded', True).value)
        self.max_age = float(self.declare_parameter('max_age_s', 0.5).value)                # drop samples older than this (stalled VIO)
        # Velocity is NOT sent by default (NaN = unknown): vio_test's vio_guard rotates OpenVINS's twist, which is ALREADY in the IMU frame (Propagator.cpp: 'local frame v_iini'),
        # a second time, so /vio/odometry's linear velocity is wrong whenever the drone is tilted or has turned (pose and orientation are right). Fusing it made EKF2's height
        # drift in SITL (up/down, crash). EKF2 gets velocity from the IMU + the VIO pose. vio_test is not changed.
        self.send_velocity = bool(self.declare_parameter('send_velocity', False).value)
        self.valid, self.state, self.epoch = False, 'INITIALIZING', 0
        self.last_t, self.sent, self.dropped, self.last_age, self.last_ned, self.last_yaw = -1.0, 0, 0, 0.0, None, 0.0
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(VehicleOdometry, self.topic, qos)
        self.pub_dbg = self.create_publisher(PoseStamped, '/vision_bridge/pose_ned', 5)
        self.pub_st = self.create_publisher(String, '/vision_bridge/status', 5)
        self.create_subscription(Odometry, '/vio/odometry', self.on_odom, 20)
        self.create_subscription(String, '/vio/status', self.on_status, 10)
        self.create_timer(1.0, self._status)

    def on_status(self, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        self.state, self.valid, self.epoch = str(s.get('state', '?')), bool(s.get('valid', False)), int(s.get('epoch', 0))

    def build(self, m, now_wall_us, age_s):
        p, q, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        p_ned, R, v_ned, w_frd = enu_flu_to_ned_frd([p.x, p.y, p.z], quat_to_R(q.x, q.y, q.z, q.w), [v.x, v.y, v.z], [w.x, w.y, w.z])
        o = VehicleOdometry()
        o.timestamp = int(now_wall_us)
        o.timestamp_sample = int(now_wall_us - age_s * 1e6)
        o.pose_frame = VehicleOdometry.POSE_FRAME_NED
        o.position = [float(x) for x in p_ned]
        o.q = [float(x) for x in R_to_wxyz(R)]
        o.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        o.velocity = [float(x) for x in v_ned] if self.send_velocity else [NAN, NAN, NAN]
        o.angular_velocity = [float(x) for x in w_frd]
        c, tc = m.pose.covariance, m.twist.covariance
        mv = self.min_var
        o.position_variance = [max(float(c[7]), mv), max(float(c[0]), mv), max(float(c[14]), mv)]            # N = y_map, E = x_map, D = z_map
        o.orientation_variance = [max(float(c[21]), mv), max(float(c[28]), mv), max(float(c[35]), mv)]
        o.velocity_variance = [max(float(tc[7]), mv), max(float(tc[0]), mv), max(float(tc[14]), mv)] if self.send_velocity else [NAN, NAN, NAN]
        o.reset_counter = self.epoch & 0xFF
        o.quality = 100 if self.state == 'OK' else 40
        return o, p_ned, yaw_ned(R)

    def on_odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        ok = self.valid and (self.state == 'OK' or (self.send_degraded and self.state == 'DEGRADED'))
        if not ok or t - self.last_t < 1.0 / self.rate - 1e-4:
            return
        age = (self.get_clock().now().nanoseconds * 1e-9) - t                       # on the node clock (wall on the drone, sim time in simulation)
        if age > self.max_age or age < -0.05:
            self.dropped += 1
            return
        self.last_t, self.last_age = t, max(age, 0.0)
        o, p_ned, yaw = self.build(m, self.get_clock().now().nanoseconds / 1000.0, self.last_age)
        self.pub.publish(o); self.sent += 1; self.last_ned, self.last_yaw = p_ned, yaw
        d = PoseStamped(); d.header = m.header; d.header.frame_id = 'ned'
        d.pose.position.x, d.pose.position.y, d.pose.position.z = map(float, p_ned); d.pose.orientation.w = 1.0
        self.pub_dbg.publish(d)

    def _status(self):
        s = {'state': self.state, 'valid': self.valid, 'epoch': self.epoch, 'sent_total': self.sent, 'dropped_stale': self.dropped, 'last_age_ms': round(self.last_age * 1e3, 1),
             'ned_m': [round(float(x), 3) for x in self.last_ned] if self.last_ned is not None else None, 'yaw_ned_deg': round(math.degrees(self.last_yaw), 1)}
        self.pub_st.publish(String(data=json.dumps(s)))


def main():
    rclpy.init(); n = VisionBridge()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
