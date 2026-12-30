"""RViz-only: republishes the 2D occupancy grid (/map, /map_updates) as /map_viz (+_updates) with the plane lowered to the FLOOR (default z = -0.105, the grid / drone-model floor).
The mapping node draws /map at z = 0, which is the drone's body frame (start height), so the plane cut the drone in half in RViz. Nothing in the autonomy reads /map_viz."""
import rclpy
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapViz(Node):
    def __init__(self):
        super().__init__('map_viz')
        self.z = float(self.declare_parameter('floor_z', -0.105).value)
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pm = self.create_publisher(OccupancyGrid, '/map_viz', q)
        self.pu = self.create_publisher(OccupancyGridUpdate, '/map_viz_updates', 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, q)
        self.create_subscription(OccupancyGridUpdate, '/map_updates', self.pu.publish, 10)

    def on_map(self, m):
        m.info.origin.position.z = self.z
        self.pm.publish(m)


def main():
    rclpy.init(); n = MapViz()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
