"""3D global planner node (navigation.global_planner_mode: rrt3d): RRT-Connect + two-level pruning, see rrt3d.py (method of ModalAI voxl-mapper, own code).

Inputs : /mapping/global_map_3d (PointCloud2, latched: occupied voxel centres of everything seen so far, depth-only, moving tracks excluded),
         /mapping/voxel_grid (the live 12 x 12 x 4 m window: freshest obstacles + the glass PROHIBITED layer; used as a TEMPORARY overlay, never stored),
         /perception/dynamic_objects (window voxels next to a moving track are not obstacles for the ROUTE: the local planner avoids people),
         /navigation/goal (PoseStamped, map frame; z <= 0.2 means 'the flight altitude'), TF map->base_link.
Outputs: /navigation/global_path (3D waypoints), /navigation/plan_status, /navigation/global_path_markers - the same interface as the other planners.

A random tree gives a different route on every run, so the route is planned ONCE and then KEPT: every period the remaining part is checked against the
newest map and re-published; a new search runs only for a new goal, when the kept route is blocked, or when the vehicle is far off it."""
import os
import threading

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_three_interfaces.msg import DynamicObjectArray, PlanStatus, VoxelGrid
from .rrt3d import OccupancyWorld, Rrt3DConfig, RrtConnect3D, project_on_path

CODES = {'OK': PlanStatus.OK, 'NO_MAP': PlanStatus.NO_MAP, 'NO_POSE': PlanStatus.NO_POSE, 'START_BLOCKED': PlanStatus.START_BLOCKED, 'GOAL_BLOCKED': PlanStatus.GOAL_BLOCKED,
         'GOAL_OUTSIDE': PlanStatus.GOAL_OUTSIDE_WINDOW, 'NO_PATH': PlanStatus.NO_PATH, 'STALE_MAP': PlanStatus.STALE_MAP}


class PlannerRrtNode(Node):
    def __init__(self):
        super().__init__('global_planner')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        load = lambda n: yaml.safe_load(open(os.path.join(d, n)))
        nav = load('navigation.yaml')['navigation']; a = load('drone_three.yaml')['airframe']
        c = dict(nav.get('rrt3d', {})); c['bounds_m'] = tuple(c.get('bounds_m', Rrt3DConfig.bounds_m))
        self.replan_off_path_m = c.pop('replan_off_path_m', 1.5); self.dyn_excl = c.pop('dynamic_exclusion_m', 0.4)
        self.cfg = Rrt3DConfig(footprint_radius_m=nav.get('footprint_radius_m') or (a['motor_radius_from_center_m'] + a['propeller_diameter_m'] / 2.0), **c)
        self.map_frame = nav['map_frame']; self.rp = nav['replanning']
        self.world = OccupancyWorld(self.cfg); self.rrt = RrtConnect3D(self.cfg); self.busy = threading.Lock()
        self.gpts = None; self.win = None; self.map_t = None; self.dyn = []; self.goal = None; self.path = None; self.replans = 0; self.path_ok = False; self.last = None
        self.tf_buf = Buffer(); self.tf_listener = TransformListener(self.tf_buf, self)
        tl = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(PointCloud2, '/mapping/global_map_3d', self._global, tl)
        self.create_subscription(VoxelGrid, '/mapping/voxel_grid', self._grid, 2)
        self.create_subscription(DynamicObjectArray, '/perception/dynamic_objects', self._dyn, 5)
        self.create_subscription(PoseStamped, '/navigation/goal', self._goal, 5)
        self.pub_path = self.create_publisher(Path, '/navigation/global_path', 2)
        self.pub_status = self.create_publisher(PlanStatus, '/navigation/plan_status', 5)
        self.pub_mark = self.create_publisher(MarkerArray, '/navigation/global_path_markers', 2)
        self.create_timer(self.rp['period_s'], self._tick)
        self.get_logger().info('3D RRT-Connect planner: footprint %.3f m, flight band %.2f-%.2f m (prefers %.2f m), step %.2f m, budget %.1f s'
                               % (self.cfg.footprint_radius_m, self.cfg.z_min_m, self.cfg.z_max_m, self.cfg.flight_altitude_m, self.cfg.rrt_min_distance_m, self.cfg.rrt_max_runtime_s))

    def now(self):
        return self.get_clock().now()

    def _global(self, m):
        self.gpts = np.asarray(point_cloud2.read_points_numpy(m, ['x', 'y', 'z']), float).reshape(-1, 3) if m.width * m.height else np.zeros((0, 3))

    def _grid(self, m):
        if len(m.data) != m.nx * m.ny * m.nz:
            return
        st = np.frombuffer(bytes(m.data), np.uint8).reshape(m.nx, m.ny, m.nz)
        self.win = (np.argwhere(st == 2) + 0.5) * m.resolution + np.asarray(m.origin_m, float)       # occupied voxel centres of the live window
        self.map_t = Time.from_msg(m.header.stamp)

    def _dyn(self, m):
        self.dyn = [(o.center.x, o.center.y, o.radius) for o in m.objects if o.state == 1 and o.is_moving]

    def _goal(self, m):
        if m.header.frame_id not in ('', self.map_frame):
            self.get_logger().error('goal frame %r is not %r: ignored' % (m.header.frame_id, self.map_frame)); return
        z = m.pose.position.z if m.pose.position.z > 0.2 else self.cfg.flight_altitude_m
        g = np.array([m.pose.position.x, m.pose.position.y, z])
        if self.goal is None or np.linalg.norm(g - self.goal) > 0.01:
            self.goal = g; self.path = None                                # a different goal: the kept route is void
            self.get_logger().info('goal (%.2f, %.2f, %.2f)' % tuple(g))
        self._tick()

    def _start(self):
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, 'base_link', Time())
        except TransformException:
            return None
        return np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])

    def _status(self, code, reason, r=None, length=0.0, n=0):
        s = PlanStatus(); s.header.stamp = self.now().to_msg(); s.header.frame_id = self.map_frame
        s.result, s.reason, s.algorithm = int(CODES[code]), reason, 'rrt_connect_3d'
        if r is not None:
            s.expanded_nodes, s.planning_ms = int(r.nodes), float(r.planning_ms)
        s.path_length_m, s.waypoints, s.replans, s.unknown_policy = float(length), int(n), int(self.replans), 'traversable (local planner stops before unseen space)'
        self.pub_status.publish(s)

    def _withdraw(self):
        p = Path(); p.header.stamp = self.now().to_msg(); p.header.frame_id = self.map_frame
        self.pub_path.publish(p); self.pub_mark.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self.path_ok = False

    def _tick(self):
        if self.goal is None:
            return
        if self.map_t is None or self.gpts is None:
            self._status('NO_MAP', 'no /mapping/voxel_grid or /mapping/global_map_3d received yet'); self._withdraw(); return
        if (self.now() - self.map_t).nanoseconds * 1e-9 > self.rp['max_map_age_s']:
            self._status('STALE_MAP', '/mapping/voxel_grid older than %.1f s' % self.rp['max_map_age_s']); self._withdraw(); return
        start = self._start()
        if start is None:
            self._status('NO_POSE', 'no map->base_link transform'); self._withdraw(); return
        if not self.busy.acquire(blocking=False):
            return                                                         # the previous cycle is still searching
        threading.Thread(target=self._work, args=(start, self.goal.copy()), daemon=True).start()

    def _work(self, start, goal):
        try:
            win = self.win
            if win is not None and len(win) and self.dyn:                  # a walking person is not part of the route's world
                keep = np.ones(len(win), bool)
                for x, y, r in self.dyn:
                    keep &= np.hypot(win[:, 0] - x, win[:, 1] - y) > r + self.dyn_excl
                win = win[keep]
            self.world.set_occupied(self.gpts, win)
            W = None; r = None
            if self.path is not None:                                      # keep the route we have while it is still good
                d, j, c = project_on_path(self.path, start)
                rest = [c] + [np.asarray(w, float) for w in self.path[j + 1:]]
                if d <= self.replan_off_path_m and self.world.path_free(rest, start):
                    W = rest
                else:
                    self.get_logger().info('route %s: searching again' % ('left by %.1f m' % d if d > self.replan_off_path_m else 'is blocked by the newer map'))
            if W is None:
                r = self.rrt.plan(self.world, start, goal); self.replans += 1
                if self.goal is None or not np.allclose(goal, self.goal):
                    return                                                 # the goal changed while searching
                if not r.ok:
                    if self.path_ok:
                        self.get_logger().warn('plan failed (%s: %s): path withdrawn' % (r.code, r.reason))
                    self.path = None; self._status(r.code, r.reason, r); self._withdraw(); return
                self.path = [np.asarray(w, float) for w in r.waypoints]; W = self.path
                self.get_logger().info('new route: %d waypoints, %.1f m, %s, %.0f ms, max height %.2f m'
                                       % (len(W), r.length_m, 'straight line' if r.straight else '%d tree nodes' % r.nodes, r.planning_ms, max(w[2] for w in W)))
            L = float(sum(np.linalg.norm(b - a) for a, b in zip(W[:-1], W[1:])))
            self._status('OK', '' if r is None else ('straight line' if r.straight else 'rrt-connect, pruned'), r, L, len(W))
            if L < 0.05:
                W = W[-1:]                                                 # at the goal: a one-pose path (the local planner holds the goal)
            p = Path(); p.header.stamp, p.header.frame_id = self.now().to_msg(), self.map_frame
            for w in W:
                ps = PoseStamped(); ps.header.frame_id = self.map_frame
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in w); ps.pose.orientation.w = 1.0
                p.poses.append(ps)
            self.pub_path.publish(p); self.path_ok = True
            mk = MarkerArray(); l = Marker(); l.header = p.header; l.ns, l.id, l.type = 'global_path', 0, Marker.LINE_STRIP
            l.scale.x = 0.05; l.color.g, l.color.a = 1.0, 1.0; l.pose.orientation.w = 1.0
            l.points = [Point(x=float(w[0]), y=float(w[1]), z=float(w[2])) for w in W]; mk.markers.append(l)
            self.pub_mark.publish(mk)
        except Exception as e:                                             # never let a planner bug kill the node silently
            self.get_logger().error('3D planning failed: %r' % (e,)); self._status('NO_PATH', 'planner exception: %r' % (e,)); self._withdraw()
        finally:
            self.busy.release()


def main():
    rclpy.init(); rclpy.spin(PlannerRrtNode())


if __name__ == '__main__':
    main()
