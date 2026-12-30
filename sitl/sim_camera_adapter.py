#!/usr/bin/env python3
"""SITL only. Turns the Gazebo sensor streams (/sim_raw/*) into exactly what the RealSense driver publishes for the UNCHANGED vio_test VIO and the nav stack:
  /camera/camera/infra1|infra2/image_rect_raw (mono8) + camera_info, /camera/camera/depth/image_rect_raw (16UC1, millimetres, 0 = invalid) + camera_info,
  /camera/camera/imu rotated from Gazebo's FLU sensor frame into the D435i IMU frame (camera_imu_optical_frame: x right, y down, z forward) - the frame vio_test's calibration assumes,
  and the static TFs camera_link -> optical frames that the driver publishes (base_link -> camera_link comes from vio_guard).
Stamps are Gazebo SIM time, untouched. Nothing here exists on the real drone: there the RealSense driver does all of this."""
import collections
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

B2C = (0.011740, 0.005520, -0.005100)               # vio_test base_to_camera_xyz (FLU): camera_link = base_link + B2C
BASELINE = 0.0445615136996                          # vio_test kalibr stereo baseline (infra2 is to the RIGHT of infra1)
Q_FLU_OPT = (-0.5, 0.5, -0.5, 0.5)                  # camera_link (FLU) -> optical (x right, y down, z forward), (x, y, z, w)
D_MIN, D_MAX = 0.28, 10.0
MAP_HOLD, MAP_EVERY = 0.35, 3                       # mapping_node's own feed (/sim/depth_map, see nav_sitl.launch.py): every 3rd frame (10 Hz), sent 0.35 s after its stamp (stamp unchanged) - the same
                                                    # idea as run_sim.sh's rig (10-15 Hz, 0.4 s): the node waits for TF inside its only thread, so an image that beats its pose is dropped and the map
                                                    # freezes. mapping.yaml max_pose_age_s is 0.5 s. /camera/camera/depth/image_rect_raw itself is 30 Hz without delay.


class Adapter(Node):
    def __init__(self):
        super().__init__('sim_camera_adapter')
        q = qos_profile_sensor_data                                                    # Gazebo bridge side (best effort)
        qo = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)             # OUTPUT: like the RealSense driver's default streams - OpenVINS subscribes RELIABLE, a best-effort publisher is silently incompatible
        P = lambda t, ty: self.create_publisher(ty, t, qo)
        self.p = {'i1': P('/camera/camera/infra1/image_rect_raw', Image), 'i2': P('/camera/camera/infra2/image_rect_raw', Image), 'd': P('/camera/camera/depth/image_rect_raw', Image),
                  'c1': P('/camera/camera/infra1/camera_info', CameraInfo), 'c2': P('/camera/camera/infra2/camera_info', CameraInfo), 'cd': P('/camera/camera/depth/camera_info', CameraInfo),
                  'imu': P('/camera/camera/imu', Imu)}
        S = lambda t, ty, cb: self.create_subscription(ty, t, cb, q)
        S('/sim_raw/infra1/image', Image, lambda m: self.img('i1', m, 'camera_infra1_optical_frame'))
        S('/sim_raw/infra2/image', Image, lambda m: self.img('i2', m, 'camera_infra2_optical_frame'))
        S('/sim_raw/infra1/camera_info', CameraInfo, lambda m: self.info('c1', m, 'camera_infra1_optical_frame'))
        S('/sim_raw/infra2/camera_info', CameraInfo, lambda m: self.info('c2', m, 'camera_infra2_optical_frame'))
        S('/sim_raw/depth/image', Image, self.depth)
        S('/sim_raw/depth/camera_info', CameraInfo, lambda m: self.info('cd', m, 'camera_depth_optical_frame'))
        S('/sim_raw/imu', Imu, self.imu)
        self.n = dict.fromkeys(self.p, 0); self.held = collections.deque(); self.pmap = P('/sim/depth_map', Image)
        st = StaticTransformBroadcaster(self); tfs = []
        for ch, xyz in (('camera_depth_optical_frame', (0, 0, 0)), ('camera_infra1_optical_frame', (0, 0, 0)), ('camera_infra2_optical_frame', (0, -BASELINE, 0)),
                        ('camera_imu_optical_frame', (-B2C[0], -B2C[1], -B2C[2]))):
            m = TransformStamped(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id, m.child_frame_id = 'camera_link', ch
            m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, xyz)
            m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = Q_FLU_OPT
            tfs.append(m)
        st.sendTransform(tfs)
        self.create_timer(5.0, lambda: self.get_logger().info('published ' + ' '.join('%s=%d' % kv for kv in self.n.items())))

    def img(self, k, m, frame):                       # crop 647x363 -> 640x360: principal point as on the real D435i (make_raw_model.py)
        m.header.frame_id = frame
        m.data = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:360, :640].tobytes(); m.width, m.height, m.step = 640, 360, 640
        self.p[k].publish(m); self.n[k] += 1

    def info(self, k, m, frame):
        if k != 'cd': m.width, m.height = 640, 360                     # K stays valid: the crop starts at pixel (0, 0)
        m.header.frame_id = frame; self.p[k].publish(m); self.n[k] += 1

    def depth(self, m):
        if m.encoding == '32FC1':
            a = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
            ok = np.isfinite(a) & (a >= D_MIN) & (a <= D_MAX)
            mm = np.where(ok, a * 1000.0 + 0.5, 0.0).astype(np.uint16)
        else:
            mm = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
        o = Image(); o.header = m.header; o.header.frame_id = 'camera_depth_optical_frame'
        o.height, o.width, o.encoding, o.is_bigendian, o.step, o.data = m.height, m.width, '16UC1', 0, m.width * 2, mm.tobytes()
        self.p['d'].publish(o); self.n['d'] += 1
        if self.n['d'] % MAP_EVERY == 0: self.held.append(o)               # released by imu(), the sim-time tick

    def imu(self, m):
        o = Imu(); o.header = m.header; o.header.frame_id = 'camera_imu_optical_frame'
        a, w = m.linear_acceleration, m.angular_velocity                  # FLU -> (right, down, forward) = (-y, -z, x)
        o.linear_acceleration.x, o.linear_acceleration.y, o.linear_acceleration.z = -a.y, -a.z, a.x
        o.angular_velocity.x, o.angular_velocity.y, o.angular_velocity.z = -w.y, -w.z, w.x
        o.orientation_covariance[0] = -1.0                                # no orientation, like the driver's raw stream
        o.linear_acceleration_covariance = m.linear_acceleration_covariance; o.angular_velocity_covariance = m.angular_velocity_covariance
        self.p['imu'].publish(o); self.n['imu'] += 1
        t = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
        while self.held and t(m.header) - t(self.held[0].header) >= MAP_HOLD: self.pmap.publish(self.held.popleft())


def main():
    rclpy.init(); n = Adapter()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass


if __name__ == '__main__':
    main()
