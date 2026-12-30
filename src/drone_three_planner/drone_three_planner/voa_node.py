"""VOA node: obstacle distances in 72 direction slices from the depth cameras' points (voa.py; method of ModalAI voxl-vision-hub, own code).

Inputs : /mapping/front_points, /mapping/rear_points (PointCloud2, map frame, already range-filtered and down-sampled by the mapping node), TF map->base_link.
Outputs: /voa/obstacle_distance (sensor_msgs/LaserScan in base_link: 72 ranges, counter-clockwise from forward; inf = nothing within range) - shown in RViz and
         used by the local planner as a speed limit in the direction of travel;
         /fmu/in/obstacle_distance (px4_msgs/ObstacleDistance) for PX4 Collision Prevention. PX4 uses it only in manual POSITION mode and only when the
         parameter CP_DIST is set (> 0); in OFFBOARD flight PX4 ignores it, which is why the local planner applies the limit itself."""
import os

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from .voa import PieBinner, VoaConfig, to_px4_obstacle_distance

try:
    from px4_msgs.msg import ObstacleDistance
except ImportError:                                                        # px4_msgs not built: the ROS output still works
    ObstacleDistance = None


class VoaNode(Node):
    def __init__(self):
        super().__init__('voa')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        nav = yaml.safe_load(open(os.path.join(self.get_parameter('config_dir').value, 'navigation.yaml')))['navigation']
        v = dict(nav.get('voa', {})); self.rate = v.pop('send_rate_hz', 10.0); self.to_px4 = v.pop('send_to_px4', True)
        for k in ('enabled', 'enable_speed_limit', 'cone_deg', 'standoff_extra_m', 'min_speed_m_s'):
            v.pop(k, None)                                                 # used by the local planner
        self.cfg = VoaConfig(**v); self.binner = PieBinner(self.cfg); self.map_frame = nav['map_frame']
        self.tf_buf = Buffer(); self.tf_listener = TransformListener(self.tf_buf, self)
        for t in ('/mapping/front_points', '/mapping/rear_points'):
            self.create_subscription(PointCloud2, t, self._cloud, 2)
        self.pub = self.create_publisher(LaserScan, '/voa/obstacle_distance', 5)
        self.pub_px4 = None
        if self.to_px4 and ObstacleDistance is not None:
            self.pub_px4 = self.create_publisher(ObstacleDistance, '/fmu/in/obstacle_distance', QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=5))
        self.create_timer(1.0 / self.rate, self._tick)
        self.get_logger().info('VOA: %d slices, rings %.2f m, range %.2f-%.1f m, height band -%.2f/+%.2f m, %d points per ring, memory %.1f s, PX4 output %s'
                               % (self.cfg.slices, self.cfg.bin_depth_m, self.cfg.min_dist_m, self.cfg.max_dist_m, self.cfg.lower_bound_m, self.cfg.upper_bound_m, self.cfg.threshold, self.cfg.memory_s, 'on' if self.pub_px4 else 'off'))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cloud(self, m):
        if m.width * m.height:
            self.binner.add(Time.from_msg(m.header.stamp).nanoseconds * 1e-9, np.asarray(point_cloud2.read_points_numpy(m, ['x', 'y', 'z']), np.float32).reshape(-1, 3))

    def _tick(self):
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, 'base_link', Time())
        except TransformException:
            return
        q = t.transform.rotation; yaw = float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        p = t.transform.translation
        d = self.binner.distances(self.now(), (p.x, p.y, p.z), yaw)
        s = LaserScan(); s.header.stamp = self.get_clock().now().to_msg(); s.header.frame_id = 'base_link'
        s.angle_min, s.angle_increment = 0.0, float(2 * np.pi / self.cfg.slices); s.angle_max = float(2 * np.pi - s.angle_increment)
        s.range_min, s.range_max = float(self.cfg.min_dist_m), float(self.cfg.max_dist_m); s.ranges = [float(x) for x in d]
        self.pub.publish(s)
        if self.pub_px4 is not None:
            cm, inc, lo, hi = to_px4_obstacle_distance(d, self.cfg)
            m = ObstacleDistance(); m.timestamp = int(self.now() * 1e6); m.frame = ObstacleDistance.MAV_FRAME_BODY_FRD; m.sensor_type = ObstacleDistance.MAV_DISTANCE_SENSOR_INFRARED
            m.distances = [int(x) for x in cm]; m.increment = float(inc); m.min_distance, m.max_distance = lo, hi; m.angle_offset = 0.0
            self.pub_px4.publish(m)


def main():
    rclpy.init(); rclpy.spin(VoaNode())


if __name__ == '__main__':
    main()
