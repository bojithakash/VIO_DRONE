"""2D global planner node (navigation.planner.mode: 2d). Fixed flight height; see planner2d.py for the rules.

Inputs : /map (mapping node: 2D grid of the drone's height band, local window), /perception/dynamic_objects (moving tracks are not burnt into the map),
         /navigation/goal (PoseStamped, map frame; z is ignored - the flight altitude is fixed), TF map->base_link.
Outputs: /map_global (nav_msgs/OccupancyGrid, transient local: the whole explored area - set RViz '2D Goal Pose' on this),
         /navigation/global_path (waypoints at the flight altitude), /navigation/plan_status, /navigation/global_path_markers.
Same output interface as the 3D planner, so the local planner, the mission manager and the bridge are unchanged."""
import array
import copy
import os
import threading

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_three_interfaces.msg import DynamicObjectArray, PlanStatus
from . import planner2d as P2

CODES = {'OK': PlanStatus.OK, 'NO_MAP': PlanStatus.NO_MAP, 'NO_POSE': PlanStatus.NO_POSE, 'START_OUTSIDE': PlanStatus.START_BLOCKED,
         'START_BLOCKED': PlanStatus.START_BLOCKED, 'GOAL_BLOCKED': PlanStatus.GOAL_BLOCKED, 'GOAL_OUTSIDE': PlanStatus.GOAL_OUTSIDE_WINDOW,
         'NO_PATH': PlanStatus.NO_PATH, 'STALE_MAP': PlanStatus.STALE_MAP}


class Planner2DNode(Node):
    def __init__(self):
        super().__init__('global_planner')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        self.declare_parameter('map_only', False)                          # rrt3d mode: only keep and publish /map_global (RViz overview); another node plans
        self.map_only = bool(self.get_parameter('map_only').value)
        d = self.get_parameter('config_dir').value
        load = lambda n: yaml.safe_load(open(os.path.join(d, n)))
        nav = load('navigation.yaml')['navigation']; a = load('drone_three.yaml')['airframe']
        c2 = dict(nav['planner2d']); c2['bounds_m'] = tuple(c2['bounds_m'])
        self.cfg = P2.Nav2DConfig(footprint_radius_m=nav.get('footprint_radius_m') or (a['motor_radius_from_center_m'] + a['propeller_diameter_m'] / 2.0), **c2)
        self.map_frame = nav['map_frame']; self.rp = nav['replanning']
        self.busy = threading.Lock()                                     # A* runs in a worker thread: a slow search never blocks map/goal callbacks
        self.gm = P2.GlobalMap2D(self.cfg); self.map_t = None; self.goal = None; self.dyn = []; self.replans = 0; self.path_ok = False
        self.tf_buf = Buffer(); self.tf_listener = TransformListener(self.tf_buf, self)
        tl = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(OccupancyGrid, '/map', self._map, tl)
        self.create_subscription(DynamicObjectArray, '/perception/dynamic_objects', self._dyn, 5)
        if not self.map_only:
            self.create_subscription(PoseStamped, '/navigation/goal', self._goal, 5)
        self.glass = (np.zeros((0, 3)), None)                      # current glass prohibited points: a TEMPORARY overlay, never written into /map_global
        self.create_subscription(PointCloud2, '/perception/glass_prohibited', self._glass, tl)
        self.pub_global = self.create_publisher(OccupancyGrid, '/map_global', tl)
        self.pub_path = self.create_publisher(Path, '/navigation/global_path' if not self.map_only else '~/unused_path', 2)
        self.pub_status = self.create_publisher(PlanStatus, '/navigation/plan_status' if not self.map_only else '~/unused_status', 5)
        self.pub_mark = self.create_publisher(MarkerArray, '/navigation/global_path_markers' if not self.map_only else '~/unused_markers', 2)
        self.create_timer(self.rp['period_s'], self._tick)
        self.create_timer(1.0, self._pub_global)
        self.get_logger().info('2D planner: flight altitude %.2f m, footprint %.3f m, unknown cost x%.1f, bounds %s'
                               % (self.cfg.flight_altitude_m, self.cfg.footprint_radius_m, self.cfg.unknown_cost, self.cfg.bounds_m))

    def now(self):
        return self.get_clock().now()

    def _map(self, m):
        g = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        try:
            self.gm.update(g, (m.info.origin.position.x, m.info.origin.position.y), m.info.resolution, self.dyn)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=10.0); return
        self.map_t = Time.from_msg(m.header.stamp)

    def _dyn(self, m):
        self.dyn = [(o.center.x, o.center.y, o.radius) for o in m.objects if o.state == 1 and o.is_moving]

    def _glass(self, m):
        P = np.asarray(point_cloud2.read_points_numpy(m, ['x', 'y', 'z']), float).reshape(-1, 3) if m.width * m.height else np.zeros((0, 3))
        z = self.cfg.flight_altitude_m
        self.glass = (P[np.abs(P[:, 2] - z) <= 0.4], self.now())     # only what intersects the flight band (body + legs + margin)

    def _goal(self, m):
        if m.header.frame_id not in ('', self.map_frame):
            self.get_logger().error('goal frame %r is not %r: ignored' % (m.header.frame_id, self.map_frame)); return
        self.goal = np.array([m.pose.position.x, m.pose.position.y])
        self.get_logger().info('goal (%.2f, %.2f) at fixed altitude %.2f m' % (self.goal[0], self.goal[1], self.cfg.flight_altitude_m))
        self._plan()

    def _start(self):
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, 'base_link', Time())
        except TransformException:
            return None
        return np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])

    def _tick(self):
        if self.goal is not None:
            self._plan()

    def _status(self, code, reason, r=None):
        s = PlanStatus(); s.header.stamp = self.now().to_msg(); s.header.frame_id = self.map_frame
        s.result, s.reason, s.algorithm = int(CODES[code]), reason, 'astar2d'
        if r is not None:
            s.expanded_nodes, s.path_length_m, s.waypoints = int(r.expanded), float(r.length_m), len(r.waypoints)
        s.replans = int(self.replans); s.unknown_policy = 'cost x%.1f' % self.cfg.unknown_cost
        self.pub_status.publish(s)

    def _withdraw(self):
        p = Path(); p.header.stamp = self.now().to_msg(); p.header.frame_id = self.map_frame
        self.pub_path.publish(p); self.pub_mark.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self.path_ok = False

    def _plan(self):
        start = self._start()
        if self.map_t is None:
            self._status('NO_MAP', 'no /map received yet'); self._withdraw(); return
        if (self.now() - self.map_t).nanoseconds * 1e-9 > self.rp['max_map_age_s']:
            self._status('STALE_MAP', '/map older than %.1f s' % self.rp['max_map_age_s']); self._withdraw(); return
        if start is None:
            self._status('NO_POSE', 'no map->base_link transform'); self._withdraw(); return
        if not self.busy.acquire(blocking=False):
            return                                                       # previous search still running: skip this cycle
        goal = self.goal.copy()
        threading.Thread(target=self._search, args=(start, goal), daemon=True).start()

    def _search(self, start, goal):
        try:
            snap = copy.copy(self.gm); snap.s = self.gm.s.copy()           # consistent snapshot: /map updates continue during the search
            gl = self.glass[0] if self.glass[1] is not None and len(self.glass[0]) else None   # [USER 2026-11-18 'if glass is detected plan another way'] the latest latched glass layer stays a no-go until the glass node publishes a new one (it republishes on change; an empty cloud clears it). Was: dropped after 5 s -> the route swung back through the glass.
            r = P2.plan(snap, self.cfg, start[:2], goal, extra_occ_xy=gl); self.replans += 1
            if self.goal is None or not np.allclose(goal, self.goal):
                return                                                   # goal changed while searching: result is obsolete
            self._publish(r)
        except Exception as e:                                           # never let a planner bug kill the node silently
            self.get_logger().error('2D planning failed: %r' % (e,)); self._status('NO_PATH', 'planner exception: %r' % (e,)); self._withdraw()
        finally:
            self.busy.release()

    def _publish(self, r):
        if not r.ok:
            if self.path_ok:
                self.get_logger().warn('plan failed (%s: %s): path withdrawn' % (r.code, r.reason))
            self._status(r.code, r.reason, r); self._withdraw(); return
        reason = 'through %.0f %% unexplored space' % (100 * r.unknown_fraction) if r.unknown_fraction > 0 else ''
        if r.cleared_cells:
            reason = (reason + '; ' if reason else '') + 'no route in the stored map: %d cells of small/stale obstacles ignored' % r.cleared_cells
        self._status('OK', reason, r)
        p = Path(); p.header.stamp, p.header.frame_id = self.now().to_msg(), self.map_frame
        for w in r.waypoints:
            ps = PoseStamped(); ps.header.frame_id = self.map_frame
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = w; ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        self.pub_path.publish(p); self.path_ok = True
        mk = MarkerArray(); l = Marker(); l.header = p.header; l.ns, l.id, l.type = 'global_path', 0, Marker.LINE_STRIP
        l.scale.x = 0.05; l.color.g, l.color.a = 1.0, 1.0; l.pose.orientation.w = 1.0
        l.points = [Point(x=w[0], y=w[1], z=w[2]) for w in r.waypoints]; mk.markers.append(l)
        self.pub_mark.publish(mk)

    def _pub_global(self):
        if self.gm.updates == 0:
            return
        m = OccupancyGrid(); m.header.stamp = self.now().to_msg(); m.header.frame_id = self.map_frame
        m.info.resolution = float(self.cfg.resolution_m); m.info.width, m.info.height = self.gm.shape[0], self.gm.shape[1]
        m.info.origin.position.x, m.info.origin.position.y = float(self.gm.origin[0]), float(self.gm.origin[1])
        m.info.origin.position.z = float(self.cfg.flight_altitude_m) - 0.01; m.info.origin.orientation.w = 1.0
        m.data = array.array('b', self.gm.to_occupancy().tobytes())
        self.pub_global.publish(m)


def main():
    rclpy.init(); rclpy.spin(Planner2DNode())


if __name__ == '__main__':
    main()
