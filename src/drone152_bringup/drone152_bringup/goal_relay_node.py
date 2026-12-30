"""goal_relay_node (HAND-CARRY / NO-PX4 mode only): RViz '2D Goal Pose' (/goal_pose, map frame) -> /navigation/goal at the flight height, repeated every 5 s,
exactly like the mission manager does in flight. Lets you carry the drone+camera by hand and watch the global path, the local MPPI trajectory and the
obstacle / moving-object reactions without a Pixhawk. Not started when the PX4 link + mission manager run."""
import os

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class GoalRelay(Node):
    def __init__(self):
        super().__init__('goal_relay')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        self.alt = float(yaml.safe_load(open(os.path.join(d, 'flight_controller.yaml')))['mission'].get('goal_altitude_m', 1.0))
        self.goal, self.sent = None, 0.0
        self.create_subscription(PoseStamped, '/goal_pose', self._goal, 5)
        self.pub = self.create_publisher(PoseStamped, '/navigation/goal', 5)
        self.create_timer(0.5, self._tick)

    def _goal(self, m):
        if m.header.frame_id not in ('map', ''):
            self.get_logger().warn('goal ignored: frame %r, expected map' % m.header.frame_id)
            return
        g = PoseStamped()
        g.header.frame_id, g.pose = 'map', m.pose
        g.pose.position.z = self.alt
        self.goal, self.sent = g, 0.0
        self.get_logger().info('goal (%.2f, %.2f) at %.1f m' % (g.pose.position.x, g.pose.position.y, self.alt))

    def _tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.goal is not None and t - self.sent > 5.0:
            self.goal.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(self.goal)
            self.sent = t


def main():
    rclpy.init()
    n = GoalRelay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
