"""Global planner node: voxel map + goal -> /navigation/global_path (+ status, markers).

Safety rules: a path is published only for status OK. If the map goes stale, the pose is missing, or the current path becomes blocked and no replacement
exists, the published path is WITHDRAWN (empty Path) and the status says why. Unknown space is blocked (unknown_policy)."""
import os
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_three_interfaces.msg import PlanStatus, VoxelGrid
from . import planner as PL
from .grid import PlannerConfig
from .profile import Limits, segment_free


class PlannerNode(Node):
    def __init__(self):
        super().__init__('global_planner')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        load = lambda n: yaml.safe_load(open(os.path.join(d, n)))
        nav = load('navigation.yaml')['navigation']
        a = load('drone_three.yaml')['airframe']
        pl = dict(nav['planner']); alg = pl.pop('algorithm')
        self.cfg = PlannerConfig(footprint_radius_m=a['motor_radius_from_center_m'] + a['propeller_diameter_m'] / 2.0, **pl)
        self.limits = Limits(**nav['dynamics'])
        self.alg, self.rp, self.map_frame = alg, nav['replanning'], nav['map_frame']
        self.inc = PL.IncrementalPlanner(self.cfg, self.limits) if alg == 'dstar_lite' else None
        self.tf_buf = Buffer(); self.tf_listener = TransformListener(self.tf_buf, self)
        self.grid_msg = None; self.grid_arr = None; self.goal = None; self.last = None; self.replans = 0; self.path_ok = False; self.last_partial_reason = None
        self.create_subscription(VoxelGrid, '/mapping/voxel_grid', self._grid, 2)
        self.create_subscription(PoseStamped, '/navigation/goal', self._goal, 5)
        self.pub_path = self.create_publisher(Path, '/navigation/global_path', 2)
        self.pub_status = self.create_publisher(PlanStatus, '/navigation/plan_status', 5)
        self.pub_mark = self.create_publisher(MarkerArray, '/navigation/global_path_markers', 2)
        self.create_timer(self.rp['period_s'], self._tick)
        self.get_logger().info('planner %s, footprint radius %.3f m, unknown policy %s' % (alg, self.cfg.footprint_radius_m, self.cfg.unknown_policy))

    def now(self):
        return self.get_clock().now()

    def _grid(self, m):
        self.grid_msg = m
        self.grid_arr = np.frombuffer(bytes(m.data), np.uint8).reshape(m.nx, m.ny, m.nz) if len(m.data) == m.nx * m.ny * m.nz else None
        # a changed map that invalidates the current path triggers an immediate re-plan
        if self.goal is not None and self.last is not None and self.last.flyable and self.grid_arr is not None:
            from .grid import build_grid
            start = self._start()
            if start is not None:
                g = build_grid(self.grid_arr, m.origin_m, m.resolution, self.cfg, start_xyz=start)
                w = self.last.waypoints
                if any(not segment_free(g, p, q) for p, q in zip(w[:-1], w[1:])):
                    self.get_logger().warn('current path blocked by a map update: replanning')
                    self._plan()

    def _goal(self, m):
        if m.header.frame_id not in ('', self.map_frame):
            self.get_logger().error('goal frame %r is not %r: ignored' % (m.header.frame_id, self.map_frame))
            return
        self.goal = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        if self.inc: self.inc.reset()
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

    def _status(self, r, grid_age=None):
        s = PlanStatus(); s.header.stamp = self.now().to_msg(); s.header.frame_id = self.map_frame
        s.result, s.reason, s.algorithm = int(r.code), r.reason, r.algorithm or self.alg
        s.expanded_nodes, s.planning_ms = int(r.expanded), float(r.ms)
        s.path_length_m = float(r.length_m); s.min_clearance_m = float(min(r.min_clearance_m, 99.0))
        s.waypoints, s.replans, s.replanned_incrementally = len(r.waypoints), int(self.replans), bool(r.incremental)
        s.unknown_policy = self.cfg.unknown_policy
        self.pub_status.publish(s)

    def _withdraw(self):
        p = Path(); p.header.stamp = self.now().to_msg(); p.header.frame_id = self.map_frame
        self.pub_path.publish(p); self.pub_mark.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self.path_ok = False

    def _plan(self):
        r = PL.PlanResult(code=PL.NO_MAP, reason='no map received', algorithm=self.alg)
        if self.grid_msg is not None and self.grid_arr is not None:
            age = (self.now() - Time.from_msg(self.grid_msg.header.stamp)).nanoseconds * 1e-9
            start = self._start()
            if age > self.rp['max_map_age_s']:
                r = PL.PlanResult(code=PL.STALE_MAP, reason='map snapshot %.1f s old' % age, algorithm=self.alg)
            elif start is None:
                r = PL.PlanResult(code=PL.NO_POSE, reason='no map->base_link transform', algorithm=self.alg)
            else:
                m = self.grid_msg
                if self.inc is not None:
                    r = self.inc.plan(self.grid_arr, m.origin_m, m.resolution, start, self.goal)
                else:
                    r = PL.plan_once(self.grid_arr, m.origin_m, m.resolution, start, self.goal, self.cfg, self.limits, self.alg)
                self.replans += 1
        self.last = r
        self._status(r)
        if r.code == PL.PARTIAL and (self.last_partial_reason is None or r.reason.split(':')[0] != self.last_partial_reason):
            self.get_logger().info('partial plan: %s' % r.reason); self.last_partial_reason = r.reason.split(':')[0]
        if r.code == PL.OK: self.last_partial_reason = None
        if not r.flyable:
            if self.path_ok:
                self.get_logger().warn('plan failed (%s): path withdrawn' % PL.NAMES[r.code])
            self._withdraw()
            return
        p = Path(); t0 = self.now(); p.header.stamp, p.header.frame_id = t0.to_msg(), self.map_frame
        for w, tt in zip(r.waypoints, r.times):
            ps = PoseStamped(); ps.header.frame_id = self.map_frame
            ps.header.stamp = (t0 + rclpy.duration.Duration(seconds=float(tt))).to_msg()      # stamps encode the dynamically-limited arrival time
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in w)
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        self.pub_path.publish(p); self.path_ok = True
        mk = MarkerArray(); l = Marker(); l.header = p.header; l.ns, l.id, l.type = 'global_path', 0, Marker.LINE_STRIP
        l.scale.x = 0.05; l.color.g, l.color.a = 1.0, 1.0; l.pose.orientation.w = 1.0
        l.points = [Point(x=float(w[0]), y=float(w[1]), z=float(w[2])) for w in r.waypoints]
        mk.markers.append(l)
        for i, (w, v) in enumerate(zip(r.waypoints, r.speeds)):
            s = Marker(); s.header = p.header; s.ns, s.id, s.type = 'global_path_speed', i, Marker.SPHERE
            s.pose.position = Point(x=float(w[0]), y=float(w[1]), z=float(w[2])); s.pose.orientation.w = 1.0
            s.scale.x = s.scale.y = s.scale.z = 0.12; s.color.r, s.color.g, s.color.a = 1.0, float(min(v / max(self.limits.max_horizontal_speed, 1e-6), 1.0)), 1.0
            mk.markers.append(s)
        self.pub_mark.publish(mk)


def main():
    rclpy.init()
    n = PlannerNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.try_shutdown()
