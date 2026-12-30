#!/usr/bin/env python3
"""SITL and real Pixhawk: VIO -> PX4 (NED / FRD). drone152_bringup's vision_bridge_node (imported, not modified) + the camera mount. /vio/odometry is the pose of the D435i IMU, which looks 10 deg DOWN; PX4 sits level in the middle.
Sent as is, PX4 would believe the whole drone is pitched 10 deg. So the orientation and the body rates are turned from the camera into the PX4 body:  R_map_body = R_map_imu * R_body_imu^T.
The position stays the camera's: EKF2 removes the lever arm itself (EKF2_EV_POS_*, same numbers as mount.yaml: written by sitl/make_raw_model.py in SITL, pixhawk_vio.params on the drone)."""
import copy, math, os
import rclpy, yaml
from drone152_bringup.vision_bridge_node import VisionBridge


def quat_mul(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by, aw*by - ax*bz + ay*bw + az*bx, aw*bz + ax*by - ay*bx + az*bw, aw*bw - ax*bx - ay*by - az*bz)


class TiltedVisionBridge(VisionBridge):
    def __init__(self):
        super().__init__()
        self.pitch = math.radians(float(yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mount.yaml')))['d435i_pitch_down_deg']))
        self.get_logger().info('camera mount removed from the attitude sent to PX4: %.1f deg down' % math.degrees(self.pitch))

    def build(self, m, now_wall_us, age_s):
        m = copy.deepcopy(m); q, w, h = m.pose.pose.orientation, m.twist.twist.angular, self.pitch / 2
        q.x, q.y, q.z, q.w = quat_mul((q.x, q.y, q.z, q.w), (0.0, -math.sin(h), 0.0, math.cos(h)))        # * Ry(+pitch)^T
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        w.x, w.z = c * w.x + s * w.z, -s * w.x + c * w.z                                                  # Ry(+pitch) * w_imu
        return super().build(m, now_wall_us, age_s)


def main():
    rclpy.init(); n = TiltedVisionBridge()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass


if __name__ == '__main__':
    main()
