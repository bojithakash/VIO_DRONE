"""Gives PX4's EKF2 a global origin over the XRCE link (VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN), because the estimator runs on VISION ONLY (no GPS): without an origin EKF2 has no global
position and PX4's pre-flight checks / HOLD mode fail. Repeats once a second until EKF2 reports xy_global, then goes quiet. Identical on the real drone and in simulation: no MAVLink link needed.
The latitude / longitude are arbitrary (the vehicle never navigates globally); change them only if some other tool needs a real place.
IMPORTANT: altitude 0 and only AFTER EKF2's local position is valid - an origin with a non-zero altitude sent before the vision height is initialised shifts EKF2's local down-position by that amount
(seen in SITL: z = +488 m, the bridge then asked PX4 for a 488 m setpoint and offboard was refused)."""
import time

import rclpy
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class EkfOrigin(Node):
    def __init__(self):
        super().__init__('ekf_origin')
        self.lat = float(self.declare_parameter('lat', 47.397742).value)
        self.lon = float(self.declare_parameter('lon', 8.545594).value)
        self.alt = float(self.declare_parameter('alt', 0.0).value)
        lp = self.declare_parameter('local_position_topic', '/fmu/out/vehicle_local_position_v1').value
        self.done, self.sent, self.t0, self.valid = False, 0, time.monotonic(), False
        self.create_subscription(VehicleLocalPosition, lp, self.on_lp, QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1))
        self.pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=5))
        self.create_timer(1.0, self.tick)

    def on_lp(self, m):
        self.valid = bool(m.xy_valid and m.z_valid)
        if m.xy_global and m.z_global and not self.done:
            self.done = True
            self.get_logger().info('EKF2 has a global origin (ref %.6f, %.6f) after %d command(s)' % (m.ref_lat, m.ref_lon, self.sent))

    def tick(self):
        if self.done or not self.valid:
            return
        c = VehicleCommand()
        c.timestamp = int(self.get_clock().now().nanoseconds / 1000)   # node clock: wall on the drone (time-synced by uXRCE), sim time in SITL (sync off)
        c.command = VehicleCommand.VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN
        c.param5, c.param6, c.param7 = self.lat, self.lon, self.alt
        c.target_system, c.target_component, c.source_system, c.source_component, c.from_external = 1, 1, 1, 1, True
        self.pub.publish(c); self.sent += 1
        if self.sent % 10 == 0:
            self.get_logger().warn('still no global origin after %d s (is vision fusion running? EKF2 needs a valid local position first)' % int(time.monotonic() - self.t0))


def main():
    rclpy.init(); n = EkfOrigin()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
