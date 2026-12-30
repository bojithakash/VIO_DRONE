"""2D exploration node: fly to unexplored areas of the 2D map at the fixed flight height; an operator goal from RViz always wins.

Behaviour
* Operator goal: RViz '2D Goal Pose' (/goal_pose) is handled by the mission manager (it flies it at goal_altitude_m). This node sees it too and pauses
  exploration until that goal is reached or has clearly failed; then exploration resumes (if auto_explore is true).
* Auto exploration: frontiers on /map_global (free cells next to unexplored cells, planner2d.frontiers). Utility = frontier size - distance weight x
  distance from the drone. The goal is sent on /mission/goal. A frontier that is reached, unreachable (planner failure for fail_after_s) or stalled
  (no progress_m progress for stall_s) is skipped for blacklist_s.
* Start: with autostart the node requests /mission/start once the mission manager is in PRE_FLIGHT_CHECK with nothing blocking.
  PX4 pre-flight checks, arming and take-off are still gated by the mission manager.
* Done: no reachable frontier left for done_after_s -> 'exploration complete', the drone hovers (the mission manager lands after its idle timeout).
* Speed: publishes the operator speed cap (/planner/speed_limit) continuously; the local planner's governor can only lower it further.
Outputs: /mission/goal, /planner/speed_limit, /exploration/frontiers (markers), /exploration/status (std_msgs/String)."""
import math
import os
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_three_interfaces.msg import MissionState, PlanStatus
from . import planner2d as P2

AIR_OK = ('AUTONOMOUS_NAVIGATION', 'GOAL_REACHED', 'OBSTACLE_AVOIDANCE')
# safety pauses of the mission manager: the drone is airborne and the goal is still valid, but progress is NOT expected - goal timers are frozen
HAZARDS = ('OBSTACLE_AVOIDANCE', 'COLLISION_RISK', 'GLASS_DETECTED', 'CAMERA_FAILURE', 'VIO_FAILURE')


class Explorer2DNode(Node):
    def __init__(self):
        super().__init__('explorer2d')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        load = lambda n: yaml.safe_load(open(os.path.join(d, n)))
        nav = load('navigation.yaml')['navigation']; a = load('drone_three.yaml')['airframe']
        c2 = dict(nav['planner2d']); c2['bounds_m'] = tuple(c2['bounds_m'])
        self.cfg = P2.Nav2DConfig(footprint_radius_m=nav.get('footprint_radius_m') or (a['motor_radius_from_center_m'] + a['propeller_diameter_m'] / 2.0), **c2)
        self.e = dict(nav['exploration'])
        for k, v in self.e.items():
            self.declare_parameter(k, v)
        self.e = {k: self.get_parameter(k).value for k in self.e}
        self.map_frame = nav['map_frame']
        self.gm = None; self.state = None; self.plan = None; self.plan_t = None
        self.goal = None; self.goal_kind = None; self.goal_t = 0.0; self.best_d = 1e9; self.prog_t = 0.0; self.fail_since = None
        self.blacklist = []; self.no_frontier_since = None; self.start_req_t = -1e9; self.done = False; self.last_status = ''
        self.tf_buf = Buffer(); self.tf_listener = TransformListener(self.tf_buf, self)
        tl = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(OccupancyGrid, '/map_global', self._map, tl)
        self.create_subscription(MissionState, '/mission/state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(PlanStatus, '/navigation/plan_status', self._plan_status, 5)
        self.create_subscription(PoseStamped, '/goal_pose', self._operator_goal, 5)
        self.p_goal = self.create_publisher(PoseStamped, '/mission/goal', 5)
        self.p_cap = self.create_publisher(Float32, '/planner/speed_limit', 5)
        self.p_front = self.create_publisher(MarkerArray, '/exploration/frontiers', 2)
        self.p_status = self.create_publisher(String, '/exploration/status', 5)
        self.cli_start = self.create_client(Trigger, '/mission/start')
        self.create_timer(0.5, self._tick)
        self.create_timer(0.5, lambda: self.p_cap.publish(Float32(data=float(self.e['speed_m_s']))))
        self.get_logger().info('explorer2d: auto_explore=%s autostart=%s speed cap %.2f m/s' % (self.e['auto_explore'], self.e['autostart'], self.e['speed_m_s']))

    # ------------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _map(self, m):
        if self.gm is None:
            self.gm = P2.GlobalMap2D(self.cfg)
        g = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width).T          # [ix, iy]
        if g.shape != self.gm.shape:
            self.get_logger().error('map_global shape %s != configured %s' % (g.shape, self.gm.shape), throttle_duration_sec=10.0); return
        s = np.zeros(g.shape, np.uint8); s[(g >= 0) & (g < 50)] = P2.FREE; s[g >= 50] = P2.OCC
        self.gm.s = s; self.gm.updates += 1

    def _plan_status(self, m):
        self.plan = m; self.plan_t = self.now()

    def _operator_goal(self, m):
        self.goal = np.array([m.pose.position.x, m.pose.position.y]); self.goal_kind = 'operator'
        self._reset_goal_timers(); self.done = False
        self._say('operator goal (%.1f, %.1f): exploration paused until it is reached' % tuple(self.goal))

    def _pose(self):
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, 'base_link', Time())
        except TransformException:
            return None
        return np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])

    # ------------------------------------------------------------------ helpers
    def _say(self, s):
        if s != self.last_status:
            self.get_logger().info(s); self.last_status = s
        self.p_status.publish(String(data=s))

    def _reset_goal_timers(self):
        t = self.now(); self.goal_t = t; self.prog_t = t; self.best_d = 1e9; self.fail_since = None

    def _send(self, xy):
        m = PoseStamped(); m.header.frame_id = self.map_frame; m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(xy[0]), float(xy[1]), float(self.cfg.flight_altitude_m)
        m.pose.orientation.w = 1.0; self.p_goal.publish(m)

    def _skip(self, xy, ttl):
        self.blacklist.append((np.asarray(xy, float), self.now(), ttl))

    def _blacklisted(self, xy):
        t = self.now(); self.blacklist = [b for b in self.blacklist if t - b[1] < b[2]]
        return any(np.linalg.norm(np.asarray(xy) - b[0]) < self.e['blacklist_radius_m'] for b in self.blacklist)

    def _show(self, fr):
        ma = MarkerArray(); d = Marker(); d.action = Marker.DELETEALL; ma.markers.append(d)
        for i, f in enumerate(fr):
            mk = Marker(); mk.header.frame_id = self.map_frame; mk.ns = 'frontier'; mk.id = i + 1; mk.type = Marker.SPHERE
            mk.pose.position.x, mk.pose.position.y = f['goal']; mk.pose.position.z = self.cfg.flight_altitude_m; mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = min(0.2 + 0.005 * f['n'], 0.7)
            mk.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.5) if self._blacklisted(f['goal']) else ColorRGBA(r=1.0, g=0.85, b=0.0, a=0.9)
            ma.markers.append(mk)
        self.p_front.publish(ma)

    def save_map(self, tag):
        """map_server format (.pgm + .yaml, 0.65/0.196 thresholds) plus a .png preview, in exploration.map_save_dir (relative = process cwd)."""
        d = os.path.abspath(os.path.expanduser(self.e.get('map_save_dir', 'run/maps'))); os.makedirs(d, exist_ok=True)
        base = os.path.join(d, 'explore2d_%s_%s' % (time.strftime('%Y%m%d_%H%M%S'), tag))
        s = self.gm.s.T[::-1]                                                              # rows = y, top row = max y (image convention)
        img = np.full(s.shape, 205, np.uint8); img[s == P2.FREE] = 254; img[s == P2.OCC] = 0
        with open(base + '.pgm', 'wb') as f:
            f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0])); f.write(img.tobytes())
        with open(base + '.yaml', 'w') as f:
            yaml.safe_dump({'image': os.path.basename(base) + '.pgm', 'mode': 'trinary', 'resolution': float(self.cfg.resolution_m),
                            'origin': [float(self.gm.origin[0]), float(self.gm.origin[1]), 0.0], 'negate': 0,
                            'occupied_thresh': 0.65, 'free_thresh': 0.196}, f, sort_keys=False)
        try:
            import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
            plt.imsave(base + '.png', img, cmap='gray', vmin=0, vmax=255)
        except Exception:
            pass
        self.get_logger().info('2D map saved: %s.{pgm,yaml,png}' % base)
        return base + '.pgm'

    # ------------------------------------------------------------------ main loop
    def _tick(self):
        st = self.state
        if st is None or self.gm is None:
            return
        pose = self._pose()
        if pose is None:
            return
        want_flight = self.e['auto_explore'] or self.goal_kind == 'operator'
        if st.state == 'PRE_FLIGHT_CHECK' and self.e['autostart'] and want_flight and not self.done:
            if st.blocking == '' and self.now() - self.start_req_t > 5.0 and self.cli_start.service_is_ready():
                self.cli_start.call_async(Trigger.Request()); self.start_req_t = self.now(); self._say('requesting mission start')
            elif st.blocking:
                self._say('waiting for pre-flight: %s' % st.blocking)
            return
        t = self.now()
        if st.airborne and st.state in HAZARDS:                   # freeze goal timers during safety pauses (2026-11-10: an operator goal was dropped
            dt = t - getattr(self, '_last_tick', t)               # because COLLISION_RISK / GLASS_DETECTED pauses counted as 'no progress')
            self.goal_t += dt; self.prog_t += dt
            if self.fail_since is not None: self.fail_since += dt
        self._last_tick = t
        if not st.airborne or st.state not in AIR_OK:
            if st.state not in ('TAKEOFF', 'ARM'):
                self._say('waiting (mission state %s)' % st.state)
            return
        if self.goal is not None:
            self._watch_goal(pose, t); return
        if not self.e['auto_explore'] or self.done:
            return
        fr = P2.frontiers(self.gm, self.cfg, min_cells=int(self.e['min_frontier_cells']))
        self._show(fr)
        cand = [f for f in fr if not self._blacklisted(f['goal']) and np.linalg.norm(np.asarray(f['goal']) - pose[:2]) > self.e['min_goal_distance_m']]
        if not cand:
            self.no_frontier_since = self.no_frontier_since or t
            if t - self.no_frontier_since > self.e['done_after_s']:
                self.done = True
                path = self.save_map('final')
                self._say('exploration complete: no reachable frontier left (%d skipped); map saved to %s; hovering' % (len(fr), path))
            else:
                self._say('no frontier available right now (%d skipped)' % len(fr))
            return
        self.no_frontier_since = None
        w = float(self.e['distance_weight'])
        best = max(cand, key=lambda f: f['n'] * self.cfg.resolution_m - w * np.linalg.norm(np.asarray(f['goal']) - pose[:2]))
        self.goal = np.asarray(best['goal'], float); self.goal_kind = 'frontier'; self._reset_goal_timers(); self._send(self.goal)
        self._say('exploring: frontier goal (%.1f, %.1f), %d cells; %d frontiers open' % (self.goal[0], self.goal[1], best['n'], len(cand)))

    def _watch_goal(self, pose, t):
        d = float(np.linalg.norm(pose[:2] - self.goal))
        if d < self.best_d - self.e['progress_m']:
            self.best_d = d; self.prog_t = t
        kind = self.goal_kind
        if d < self.e['reach_tolerance_m']:
            self._say('%s goal (%.1f, %.1f) reached' % (kind, self.goal[0], self.goal[1]))
            if kind == 'frontier':
                self._skip(self.goal, self.e['blacklist_s'])
            self.goal = None; self.goal_kind = None; return
        p = self.plan
        failing = p is not None and self.plan_t is not None and t - self.plan_t < 3.0 and p.result not in (PlanStatus.OK,) and t - self.goal_t > 2.0
        self.fail_since = (self.fail_since or t) if failing else None
        why = None
        if self.fail_since is not None and t - self.fail_since > (self.e['fail_after_s'] if kind == 'frontier' else self.e['operator_fail_after_s']):
            why = 'planner: %s' % (p.reason or p.result)
        elif kind == 'frontier' and t - self.prog_t > self.e['stall_s']:      # operator goals are never dropped for being slow
            why = 'no progress for %.0f s' % self.e['stall_s']
        elif kind == 'frontier' and t - self.goal_t > self.e['goal_timeout_s']:
            why = 'timeout %.0f s' % self.e['goal_timeout_s']
        if why:
            self._say('%s goal (%.1f, %.1f) abandoned: %s' % (kind, self.goal[0], self.goal[1], why))
            if kind == 'frontier':
                self._skip(self.goal, self.e['blacklist_s'])
            self.goal = None; self.goal_kind = None


def main():
    rclpy.init(); rclpy.spin(Explorer2DNode())


if __name__ == '__main__':
    main()
