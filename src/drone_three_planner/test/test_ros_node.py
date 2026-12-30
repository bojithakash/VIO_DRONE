"""global_planner node end-to-end: synthetic VoxelGrid + TF + goal; checks path, failure codes, stale-map withdrawal and blocked-path withdrawal."""
import os, time
import numpy as np, pytest, rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from conftest import CONFIG
from drone_three_interfaces.msg import PlanStatus, VoxelGrid
from drone_three_planner.planner_node import PlannerNode


class Rig:
    def __init__(self):
        rclpy.init(); os.environ['DRONE_THREE_CONFIG_DIR'] = CONFIG
        self.n = PlannerNode(); self.h = Node('rig')
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.n); self.ex.add_node(self.h)
        self.pg = self.h.create_publisher(VoxelGrid, '/mapping/voxel_grid', 2)
        self.pgoal = self.h.create_publisher(PoseStamped, '/navigation/goal', 5)
        self.tf = TransformBroadcaster(self.h)
        self.paths, self.stat = [], []
        self.h.create_subscription(Path, '/navigation/global_path', self.paths.append, 5)
        self.h.create_subscription(PlanStatus, '/navigation/plan_status', self.stat.append, 20)
        self.st = np.ones((100, 100, 40), np.uint8)

    def spin(self, s):
        t = time.time()
        while time.time() - t < s:
            self.ex.spin_once(timeout_sec=0.01)

    def send_tf(self, x=2.0, y=5.0, z=1.5):
        t = TransformStamped(); t.header.stamp = self.h.get_clock().now().to_msg(); t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z; t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)

    def send_grid(self, stamp=None):
        m = VoxelGrid(); m.header.stamp = stamp or self.h.get_clock().now().to_msg(); m.header.frame_id = 'map'
        m.resolution = 0.1; m.origin_m = [0.0, 0.0, 0.0]; m.nx, m.ny, m.nz = self.st.shape; m.data = self.st.reshape(-1).tobytes()
        self.pg.publish(m)

    def goal(self, x, y, z):
        g = PoseStamped(); g.header.frame_id = 'map'; g.pose.position.x, g.pose.position.y, g.pose.position.z = x, y, z; g.pose.orientation.w = 1.0
        self.pgoal.publish(g)

    def close(self):
        self.n.destroy_node(); self.h.destroy_node(); rclpy.shutdown()


@pytest.fixture
def rig():
    r = Rig(); r.send_tf(); r.spin(0.4); yield r; r.close()


def test_path_status_and_withdrawal_on_blocked_map_and_stale_map(rig):
    rig.send_tf(); rig.send_grid(); rig.spin(0.5)
    rig.goal(8.0, 5.0, 1.5); rig.spin(1.0)
    assert rig.stat[-1].result == PlanStatus.OK and rig.stat[-1].waypoints >= 2 and rig.stat[-1].min_clearance_m > 0.4
    p = rig.paths[-1]
    assert len(p.poses) >= 2 and abs(p.poses[0].pose.position.x - 2.0) < 1e-6 and abs(p.poses[-1].pose.position.x - 8.0) < 1e-6
    t = [q.header.stamp.sec + q.header.stamp.nanosec * 1e-9 for q in p.poses]
    assert all(b > a for a, b in zip(t[:-1], t[1:])), 'pose stamps encode increasing arrival times'
    # the map changes: a wall (with prohibited glass-like cells) appears across the whole route
    rig.st[50:53, :, :] = 2; rig.send_tf(); rig.send_grid(); rig.spin(1.5)
    # approach_unreachable_goal (config default): the old path through the wall is replaced by a PARTIAL path that stops in front of the wall
    assert rig.stat[-1].result == PlanStatus.PARTIAL and 'no collision-free path' in rig.stat[-1].reason
    assert all(q.pose.position.x < 5.0 - 0.387 for q in rig.paths[-1].poses), 'the path that crossed the wall is gone; the new one stops before it'
    # stale map: stop sending grids
    rig.st[:] = 1; rig.send_tf(); rig.send_grid(); rig.spin(1.2); assert rig.stat[-1].result == PlanStatus.OK
    for _ in range(14):
        rig.send_tf(); rig.spin(0.2)
    assert rig.stat[-1].result == PlanStatus.STALE_MAP and len(rig.paths[-1].poses) == 0


def test_goal_in_unknown_and_goal_blocked_codes(rig):
    rig.st[60:80, :, :] = 0; rig.send_tf(); rig.send_grid(); rig.spin(0.5)
    rig.goal(7.0, 5.0, 1.5); rig.spin(1.0)
    assert rig.stat[-1].result == PlanStatus.PARTIAL and 'unobserved' in rig.stat[-1].reason
    assert all(q.pose.position.x < 6.0 for q in rig.paths[-1].poses), 'stops before the unobserved band (x 6..8 m)'
    rig.goal(5.0, 5.0, 3.4); rig.spin(1.0)
    assert rig.stat[-1].result == PlanStatus.GOAL_BLOCKED


def test_no_map_and_no_pose_codes():
    r = Rig()
    try:
        r.spin(0.3); r.goal(8.0, 5.0, 1.5); r.spin(0.8)
        assert r.stat and r.stat[-1].result == PlanStatus.NO_MAP
        r.send_grid(); r.spin(1.5)                                  # map but never a TF
        assert r.stat[-1].result == PlanStatus.NO_POSE
    finally:
        r.close()
