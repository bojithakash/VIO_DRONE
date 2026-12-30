#!/usr/bin/env python3
"""VIO output guard.

Sits between OpenVINS (/ov_msckf/odomimu, IMU-rate fast-propagated state) and everything else.

* converts OpenVINS output (IMU optical axes, global-frame velocity) into REP-103 conventions:
    odom (ENU-like, z up, gravity aligned, yaw arbitrary at init) -> base_link (FLU, origin = IMU)
* validates every sample (finite, speed limits, jump limits, covariance, feature count, staleness)
* publishes the ONLY dynamic TF of the system (odom->base_link) plus static map->odom and
  base_link->camera_link, so no other node fights over the tree
* holds the last valid TF while LOST (so TF lookups never throw) but stops publishing /vio/odometry
* optionally restarts the OpenVINS process after a long loss and splices the new run onto the
  last valid pose (yaw + translation only, both runs are gravity aligned); `epoch` counts restarts.

The output is LOCAL odometry: it drifts, it has no loop closure and no global (GPS-like) reference.
"""
import json
import math
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

# columns = FLU axes expressed in the D435i optical/IMU axes (x right, y down, z forward)
M = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])


def quat_to_R(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([[1 - yy - zz, xy - wz, xz + wy],
                     [xy + wz, 1 - xx - zz, yz - wx],
                     [xz - wy, yz + wx, 1 - xx - yy]])


def R_to_quat(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


class VioGuard(Node):
    def __init__(self):
        super().__init__('vio_guard')
        d = self.declare_parameter
        self.in_topic = d('input_odom_topic', '/ov_msckf/odomimu').value
        self.odom_frame = d('odom_frame', 'odom').value
        self.map_frame = d('map_frame', 'map').value
        self.base_frame = d('base_frame', 'base_link').value
        self.camera_frame = d('camera_frame', 'camera_link').value
        self.base_to_camera = list(d('base_to_camera_xyz', [0.01174, 0.00552, -0.0051]).value)
        self.v_max = d('max_speed', 15.0).value
        self.w_max = d('max_angular_speed', 20.0).value
        self.jump_speed = d('max_jump_speed', 40.0).value
        self.max_pos_std = d('max_position_std', 0.5).value
        self.min_features = d('min_features', 8).value
        self.stale_s = d('stale_timeout', 0.25).value
        self.lost_s = d('lost_timeout', 1.0).value
        self.auto_restart = d('auto_restart', True).value
        self.restart_after = d('restart_after', 3.0).value
        self.restart_cmd = d('restart_process_pattern', 'run_subscribe_msckf').value
        self.degraded_cov_scale = d('degraded_cov_scale', 10.0).value
        self.path_hz = d('path_rate', 5.0).value
        self.path_max = int(d('path_max_poses', 3000).value)
        self.publish_tf = d('publish_tf', True).value

        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=100)
        self.create_subscription(Odometry, self.in_topic, self.on_odom, be)
        self.create_subscription(PointCloud2, '/ov_msckf/points_msckf', lambda m: self._feat('msckf', m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/ov_msckf/points_slam', lambda m: self._feat('slam', m), qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, 'vio/odometry', 10)
        self.pub_pose = self.create_publisher(PoseStamped, 'vio/pose', 10)
        self.pub_path = self.create_publisher(Path, 'vio/path', 1)
        self.pub_status = self.create_publisher(String, 'vio/status', 10)
        self.pub_valid = self.create_publisher(Bool, 'vio/valid', 10)
        self.tfb = TransformBroadcaster(self)
        self.static_tfb = StaticTransformBroadcaster(self)
        self._publish_static()

        self.feat = {'msckf': 0, 'slam': 0}
        self.feat_t = {'msckf': 0.0, 'slam': 0.0}
        self.state = 'INITIALIZING'
        self.reason = 'waiting for OpenVINS initialisation (keep still, then move gently)'
        self.epoch = 0
        self.R_off = np.eye(3)
        self.t_off = np.zeros(3)
        self.need_splice = False
        self.last_valid = None      # (p, R) in odom frame
        self.last_tf_msg = None
        self.prev = None            # (t, p_in_G) previous raw sample
        self.last_rx = None         # monotonic time of last input
        self.lost_since = None
        self.n_in = 0
        self.n_out = 0
        self.age_ema = 0.0
        self.rate_t0 = time.monotonic()
        self.rate_n = 0
        self.rate = 0.0
        self.path = Path()
        self.path.header.frame_id = self.odom_frame
        self.last_path_t = 0.0
        self.restarts = 0
        self.create_timer(0.1, self.on_status_timer)
        self.create_timer(0.02, self.on_hold_timer)   # keeps TF alive at 50 Hz while LOST

    # ------------------------------------------------------------------ helpers
    def _publish_static(self):
        now = self.get_clock().now().to_msg()
        a = TransformStamped()
        a.header.stamp = now
        a.header.frame_id = self.map_frame
        a.child_frame_id = self.odom_frame
        a.transform.rotation.w = 1.0
        b = TransformStamped()
        b.header.stamp = now
        b.header.frame_id = self.base_frame
        b.child_frame_id = self.camera_frame
        b.transform.translation.x, b.transform.translation.y, b.transform.translation.z = self.base_to_camera
        b.transform.rotation.w = 1.0   # camera_link (FLU) is axis-aligned with base_link (FLU)
        self.static_tfb.sendTransform([a, b])

    def _feat(self, k, m):
        self.feat[k] = m.width * m.height
        self.feat_t[k] = time.monotonic()

    def _n_features(self):
        now = time.monotonic()
        return sum(self.feat[k] for k in self.feat if now - self.feat_t[k] < 0.5)

    def _set_state(self, s, reason):
        if s != self.state:
            self.get_logger().warn(f'VIO state {self.state} -> {s}: {reason}')
        self.state, self.reason = s, reason

    # ------------------------------------------------------------------ main callback
    def on_odom(self, msg):
        self.n_in += 1
        self.last_rx = time.monotonic()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        vals = (p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not all(math.isfinite(x) for x in vals):
            self._lost('non-finite estimate')
            return
        pg = np.array((p.x, p.y, p.z))
        vg = np.array((v.x, v.y, v.z))
        speed = float(np.linalg.norm(vg))
        wmag = math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z)
        # sample-to-sample jump check
        if self.prev is not None:
            dt = stamp - self.prev[0]
            jump = np.linalg.norm(pg - self.prev[1]) / dt if 0 < dt < 0.5 else 0.0
            if jump > self.jump_speed:
                self.prev = (stamp, pg)
                self._lost(f'position jump {jump:.0f} m/s equivalent')
                return
        self.prev = (stamp, pg)
        if speed > self.v_max:
            self._lost(f'speed {speed:.1f} m/s above limit {self.v_max}')
            return
        if wmag > self.w_max:
            self._lost(f'angular rate {wmag:.1f} rad/s above limit {self.w_max}')
            return
        cov = msg.pose.covariance
        pos_std = math.sqrt(max(cov[0] + cov[7] + cov[14], 0.0))
        if pos_std > self.max_pos_std * 4:
            self._lost(f'position std {pos_std:.2f} m')
            return
        nfeat = self._n_features()
        degraded = None
        if pos_std > self.max_pos_std:
            degraded = f'position std {pos_std:.2f} m'
        elif nfeat < self.min_features and not (nfeat == 0 and speed < 0.05):
            # nfeat == 0 at ~zero speed = OpenVINS zero-velocity (ZUPT) updates, which publish no feature clouds
            degraded = f'only {nfeat} tracked features'
        self.lost_since = None

        Rg = quat_to_R(q.x, q.y, q.z, q.w)
        if self.need_splice and self.last_valid is not None:
            R_new = Rg @ M
            self.R_off = Rz(yaw_of(self.last_valid[1]) - yaw_of(R_new))
            self.t_off = self.last_valid[0] - self.R_off @ pg
            self.need_splice = False
            self.epoch += 1
            self.get_logger().warn(f'OpenVINS re-initialised: spliced onto last pose, epoch={self.epoch}')
        p_out = self.R_off @ pg + self.t_off
        R_out = self.R_off @ Rg @ M
        v_body = R_out.T @ (self.R_off @ vg)
        w_body = M.T @ np.array((w.x, w.y, w.z))
        qo = R_to_quat(R_out)
        self.last_valid = (p_out, R_out)
        self._set_state('DEGRADED' if degraded else 'OK', degraded or 'tracking nominal')

        # ---- TF (single dynamic transform in the whole system)
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, p_out)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = qo
        self.last_tf_msg = t
        if self.publish_tf:
            self.tfb.sendTransform(t)

        # ---- Odometry
        o = Odometry()
        o.header.stamp = msg.header.stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, p_out)
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = qo
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = map(float, v_body)
        o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = map(float, w_body)
        scale = self.degraded_cov_scale if degraded else 1.0
        # rotate the 3x3 blocks (position, orientation) from global/optical axes to odom/FLU axes
        Roff = self.R_off
        pc = np.array(cov, dtype=float).reshape(6, 6)
        pc[:3, :3] = Roff @ pc[:3, :3] @ Roff.T
        pc[3:, 3:] = Roff @ pc[3:, 3:] @ Roff.T
        o.pose.covariance = (pc * scale).flatten().tolist()
        tc = np.array(msg.twist.covariance, dtype=float).reshape(6, 6)
        o.twist.covariance = (tc * scale).flatten().tolist()
        self.pub_odom.publish(o)
        ps = PoseStamped()
        ps.header = o.header
        ps.pose = o.pose.pose
        self.pub_pose.publish(ps)
        self.n_out += 1
        self.rate_n += 1
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        self.age_ema = 0.98 * self.age_ema + 0.02 * age
        if stamp - self.last_path_t > 1.0 / self.path_hz:
            self.last_path_t = stamp
            self.path.header.stamp = msg.header.stamp
            self.path.poses.append(ps)
            if len(self.path.poses) > self.path_max:
                self.path.poses = self.path.poses[len(self.path.poses) // 2:]
            self.pub_path.publish(self.path)

    def _lost(self, reason):
        self._set_state('LOST', reason)
        if self.lost_since is None:
            self.lost_since = time.monotonic()

    # ------------------------------------------------------------------ timers
    def on_hold_timer(self):
        """While LOST/stale keep the last valid TF alive so consumers never see a TF gap."""
        if self.last_tf_msg is None or not self.publish_tf:
            return
        stale = self.last_rx is None or time.monotonic() - self.last_rx > 0.05
        if stale or self.state == 'LOST':
            t = self.last_tf_msg
            t.header.stamp = self.get_clock().now().to_msg()
            self.tfb.sendTransform(t)

    def on_status_timer(self):
        now = time.monotonic()
        if self.last_rx is not None and now - self.last_rx > self.stale_s and self.state in ('OK', 'DEGRADED'):
            self._lost(f'no estimate for {now - self.last_rx:.2f} s')
        if self.state == 'LOST' and self.lost_since is None:
            self.lost_since = now
        if self.state == 'LOST' and self.auto_restart and self.lost_since and now - self.lost_since > self.restart_after:
            self.get_logger().error(f'LOST for {self.restart_after:.0f} s -> restarting OpenVINS process')
            subprocess.call(['pkill', '-f', self.restart_cmd])
            self.restarts += 1
            self.need_splice = self.last_valid is not None
            self.lost_since = now + 5.0   # grace period for respawn + re-init
            self.prev = None
            self.last_rx = None
        dt = now - self.rate_t0
        if dt >= 1.0:
            self.rate = self.rate_n / dt
            self.rate_n = 0
            self.rate_t0 = now
        valid = self.state in ('OK', 'DEGRADED')
        self.pub_valid.publish(Bool(data=valid))
        self.pub_status.publish(String(data=json.dumps({
            'state': self.state, 'reason': self.reason, 'valid': valid, 'epoch': self.epoch,
            'features': self._n_features(), 'odom_rate_hz': round(self.rate, 1),
            'publish_age_ms': round(self.age_ema * 1e3, 1), 'restarts': self.restarts,
            'frame': f'{self.odom_frame}->{self.base_frame} (local odometry, no global reference)'})))


def main():
    rclpy.init()
    n = VioGuard()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
