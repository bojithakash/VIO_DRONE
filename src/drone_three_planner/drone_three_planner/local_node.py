"""Local planner node (Level 10): MPPI trajectory around the global path, with the speed governor and the braking-distance invariant.

Inputs : /mapping/voxel_grid, /navigation/global_path, TF map->base_link (position, yaw; velocity by least squares until the VIO velocity exists),
         /perception/dynamic_objects, /perception/collision_risk, /perception/glass_detections, /<camera>/health, optional /vio/tracking_quality (Float32).
Output : /planner/local_trajectory (LocalTrajectory), /planner/local_markers.
Rules  : the published trajectory is always verified-feasible or a full brake; missing/stale map, state or path => brake (never continue blind)."""
import os
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped, Vector3
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_three_interfaces.msg import (CameraHealth, CollisionRisk, DynamicObjectArray, GlassDetectionArray, LocalTrajectory, VoxelGrid)
from .field import DistanceField
from .governor import GovernorConfig, GovernorInputs, SpeedGovernor
from .grid import PlannerConfig, build_grid
from .local_mppi import LocalConfig, LocalPlanner, PathRef
from .profile import Limits
from .voa import distance_in_direction, speed_limit

STATUS = dict(OK=LocalTrajectory.OK, BRAKING=LocalTrajectory.BRAKING, NO_REFERENCE=LocalTrajectory.NO_REFERENCE, NO_MAP=LocalTrajectory.NO_MAP, STALE_MAP=LocalTrajectory.STALE_MAP,
              NO_STATE=LocalTrajectory.NO_STATE, STATE_UNSAFE=LocalTrajectory.STATE_UNSAFE, GOAL_REACHED=LocalTrajectory.GOAL_REACHED, SENSOR_STOP=LocalTrajectory.SENSOR_STOP)


class EgoState:
    """Position/yaw from TF, velocity by least squares over a short window (replace by the VIO velocity when Level 4 provides it)."""
    def __init__(self, window_s=0.4, min_samples=4):
        self.buf, self.w, self.n, self.yaw = [], window_s, min_samples, 0.0

    def add(self, t, p, yaw):
        if self.buf and t <= self.buf[-1][0]:
            return
        self.buf.append((t, np.asarray(p, float))); self.buf = [b for b in self.buf if t - b[0] <= self.w]; self.yaw = yaw

    def velocity(self):
        """Velocity AT THE LATEST SAMPLE from a quadratic fit over the window (a plain least-squares slope is the velocity at the window centre, i.e. ~0.2 s late,
        which made the closed loop hover restlessly). Replace by the VIO velocity when Level 4 provides it."""
        if len(self.buf) < max(self.n, 5) or self.buf[-1][0] - self.buf[0][0] < 0.2:
            return None
        t = np.array([b[0] for b in self.buf]); t = t - t[-1]; p = np.array([b[1] for b in self.buf])
        return np.array([np.polyfit(t, p[:, k], 2)[1] for k in range(3)])         # d/dt of c2 t^2 + c1 t + c0 at t = 0 is c1


def lateral_clearances(field, P, T, rc, reach=1.5, step=0.1):
    """Free lateral distance (left, right) at points P with unit forward tangents T."""
    n = np.stack([-T[:, 1], T[:, 0], np.zeros(len(T))], 1)
    out = []
    for sgn in (1.0, -1.0):
        r = np.arange(step, reach + 1e-9, step)
        Q = P[:, None, :] + sgn * n[:, None, :] * r[None, :, None]
        blocked = field.d_occ(Q) < rc
        first = np.where(blocked.any(1), np.argmax(blocked, axis=1), len(r))
        out.append(np.where(first < len(r), r[np.minimum(first, len(r) - 1)], reach))
    return out


class LocalNode(Node):
    def __init__(self):
        super().__init__('local_planner')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        load = lambda n: yaml.safe_load(open(os.path.join(d, n)))
        nav = load('navigation.yaml')['navigation']; loc = dict(nav['local'])
        if nav.get('global_planner_mode') == 'rrt3d':                # the 3D route climbs over / dives under obstacles: the local planner must be free in height too
            loc['fixed_altitude_m'] = None
        vo = nav.get('voa', {}); self.voa_on = bool(vo.get('enabled', False) and vo.get('enable_speed_limit', True)); self.voa = None
        self.voa_cone = float(vo.get('cone_deg', 20.0)); self.voa_extra = float(vo.get('standoff_extra_m', 0.05)); self.voa_min = float(vo.get('min_speed_m_s', 0.2))
        a = load('drone_three.yaml')['airframe']; foot = nav.get('footprint_radius_m') or (a['motor_radius_from_center_m'] + a['propeller_diameter_m'] / 2.0)
        self.map_frame = nav['map_frame']
        self.cam_stale = loc.pop('camera_health_stale_s', 3.0); self.glass_stale = loc.pop('glass_stale_s', 2.0)
        gov = loc.pop('governor'); self.rate = loc.pop('rate_hz'); self.max_state_age = loc.pop('max_state_age_s'); self.require_vio = loc.pop('require_vio_quality')
        self.limits = Limits(**nav['dynamics'])
        pl = nav['planner']
        self.pcfg = PlannerConfig(footprint_radius_m=foot, **{k: v for k, v in pl.items() if k != 'algorithm'})
        self.lcfg = LocalConfig(footprint_radius_m=foot, **loc)
        self.gcfg = GovernorConfig(**gov)
        self.gov = SpeedGovernor(self.gcfg)
        self.gov.cap = 0.0                                           # start from zero: the cap rises slowly
        self.lp = LocalPlanner(self.lcfg, self.limits)
        self.tf_buf = Buffer(); self.tf_listener = TransformListener(self.tf_buf, self)
        self.ego = EgoState()
        self.field = None; self.grid_t = None; self.ref = None; self.ref_poses = 0
        self.dyn = None; self.dyn_t = None; self.risk = (0, None); self.glass = (False, None); self.vio = (None, None)
        self.cam = {'front_camera': ('UNKNOWN', None), 'rear_camera': ('UNKNOWN', None)}
        self.t_last = None
        # [USER 2026-11-13 'stop and position hold on the goal pose'] once the goal is reached it is LATCHED: the setpoint is the goal itself (not the drifting current position),
        # the vehicle leaves only to sidestep a moving object and comes straight back. Released by a new goal only.
        self.hold_goal = None; self.at_goal = False; self.hold_yaw = None; self.hold_phase = ''; self.goal_xy = None
        self.hold_return_m = 0.3                                     # farther than this from the latched goal (after an evasion / a gust): plan a checked route back; closer: the goal is the setpoint
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(VoxelGrid, '/mapping/voxel_grid', self._grid, 2)
        self.create_subscription(Path, '/navigation/global_path', self._path, 2)
        self.create_subscription(PoseStamped, '/navigation/goal', self._goal_msg, 5)
        if self.voa_on:                                                # VOA: nearest obstacle per direction slice (voa_node) -> speed limit in the direction of travel
            self.create_subscription(LaserScan, '/voa/obstacle_distance', lambda m: setattr(self, 'voa', (np.asarray(m.ranges, float), self.now())), 5)
        self.create_subscription(DynamicObjectArray, '/perception/dynamic_objects', self._dyn, 5)
        self.create_subscription(CollisionRisk, '/perception/collision_risk', lambda m: setattr(self, 'risk', (int(m.level), self.now())), 5)
        self.create_subscription(GlassDetectionArray, '/perception/glass_detections', self._glass_msg, 5)
        self.operator_cap = None
        self.create_subscription(Float32, '/planner/speed_limit', lambda m: setattr(self, 'operator_cap', max(float(m.data), 0.0)), 5)      # operator/mission speed limit [m/s] (min with the governor)
        self.create_subscription(Float32, '/vio/tracking_quality', lambda m: setattr(self, 'vio', (float(m.data), self.now())), 5)
        for c in self.cam:
            self.create_subscription(CameraHealth, '/%s/health' % c, lambda m, c=c: self.cam.__setitem__(c, (m.state_name, self.now())), latched)
        self.pub = self.create_publisher(LocalTrajectory, '/planner/local_trajectory', 5)
        self.pub_mark = self.create_publisher(MarkerArray, '/planner/local_markers', 2)
        self.create_timer(1.0 / self.rate, self._tick)
        self.get_logger().info('local planner: footprint %.3f m, %d samples x %d steps, vio_quality %s' % (foot, self.lcfg.samples, self.lcfg.horizon_steps, 'REQUIRED' if self.require_vio else 'optional (Level 4 incomplete: no VIO quality input -> speed not limited by VIO)'))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _fresh(self, t, limit=None):
        return t is not None and self.now() - t <= (limit if limit is not None else self.gcfg.stale_input_s)

    def _grid(self, m):
        if len(m.data) != m.nx * m.ny * m.nz:
            return
        st = np.frombuffer(bytes(m.data), np.uint8).reshape(m.nx, m.ny, m.nz)
        pos = self.ego.buf[-1][1] if self.ego.buf else None
        g = build_grid(st, m.origin_m, m.resolution, self.pcfg, start_xyz=pos)
        self.field = DistanceField(g); self.grid_t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9

    def _path(self, m):
        if len(m.poses) < 2:
            self.ref = None; return
        W = [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in m.poses]
        self.ref = PathRef(W, self.limits, arrival_gain=self.lcfg.arrival_gain, arrival_floor=self.lcfg.arrival_floor_m_s)

    def _goal_msg(self, m):
        """A DIFFERENT goal releases the hold and drops the old route (the mission manager re-sends the same goal every few seconds: that changes nothing)."""
        xy = np.array([m.pose.position.x, m.pose.position.y])
        if self.goal_xy is None or np.linalg.norm(xy - self.goal_xy) > 0.01:
            self.goal_xy = xy; self.at_goal = False; self.hold_goal = None; self.hold_phase = ''; self.ref = None

    def _dyn(self, m):
        # CONFIRMED tracks that really move. [2026-11-11] static clutter tracks (is_moving False, 0.3-0.57 m/s speed noise, radius 0.5) were treated as moving obstacles and
        # pushed the vehicle off a goal next to them; static things are already obstacles in the voxel map.
        # A track counts as moving when PERCEPTION flagged it moving now or within the last 2 s (the flag flickers on a real walker; speed alone is not enough:
        # a static clutter track's speed estimate spiked above 0.6 m/s and the vehicle 'evaded' it, flying 2.7 m away from its goal).
        now = self.now(); seen = getattr(self, 'moving_seen', {})
        for o in m.objects:
            if o.state == 1 and o.is_moving:
                seen[o.id] = now
        self.moving_seen = {k: t for k, t in seen.items() if now - t < 10.0}
        # [2026-11-13] ... AND the track itself must have TRAVELLED. Measured in two_rooms: table/chair/shelf tracks 4 m away were flagged moving for one message
        # (speed estimate 0.3-0.8 m/s, or the track hopped 1 m from the table to the chair) and the vehicle left its goal for them again and again.
        hist = getattr(self, 'track_hist', {})
        for o in m.objects:                                              # every track, also tentative ones: the history is ready when the track is confirmed
            h = hist.setdefault(o.id, [])
            if not h or now > h[-1][0]:
                h.append((now, o.center.x, o.center.y))
        self.track_hist = hist = {k: [q for q in h if now - q[0] <= 2.0] for k, h in hist.items() if now - h[-1][0] <= 2.0}
        objs = [o for o in m.objects if o.state == 1 and now - self.moving_seen.get(o.id, -1e9) < 2.0 and self._travelled(hist.get(o.id, []))]
        if objs:
            self.dyn = dict(pos=np.array([[o.center.x, o.center.y, o.center.z] for o in objs]), vel=np.array([[o.velocity.x, o.velocity.y, o.velocity.z] for o in objs]),
                            pos_std=np.array([max(o.position_std) for o in objs]), vel_std=np.array([max(o.velocity_std) for o in objs]), radius=np.array([o.radius for o in objs]),
                            moving=np.ones(len(objs), bool))   # evasion from a hover reacts to MOVING objects only (static clutter tracks have 0.3-0.57 m/s speed noise)
        else:
            self.dyn = None
        self.dyn_t = self.now()

    @staticmethod
    def _travelled(h, min_span_s=0.6, min_net_m=0.35, min_speed=0.25, max_step_m=0.6):
        """Has this track (list of (t, x, y), last 2 s) really moved? Steady travel in one direction: enough net displacement, both halves of the window contribute and agree in
        direction, and no single jump (a jump is the tracker re-attaching the track to another piece of furniture, not motion)."""
        if len(h) < 4 or h[-1][0] - h[0][0] < min_span_s:
            return False
        a = np.asarray(h, float); p = a[:, 1:]; span = a[-1, 0] - a[0, 0]
        net = float(np.linalg.norm(p[-1] - p[0]))
        step = np.linalg.norm(np.diff(p, axis=0), axis=1)
        if net < min_net_m or net / span < min_speed or bool((step > np.maximum(max_step_m, 3.0 * np.diff(a[:, 0]))).any()):      # (a long step after a coasting gap is fine)
            return False
        k = int(np.argmin(np.abs(a[:, 0] - 0.5 * (a[0, 0] + a[-1, 0])))); d1, d2 = p[k] - p[0], p[-1] - p[k]
        return bool(np.linalg.norm(d1) >= 0.1 and np.linalg.norm(d2) >= 0.1 and float(d1 @ d2) > 0.0)

    def _glass_msg(self, m):
        self.glass = (bool(m.detections), (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, [(d.center.x, d.center.y, d.center.z, d.prohibited) for d in m.detections]))
        self.glass_t = self.now()

    def _state(self):
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, 'base_link', Time())
        except TransformException:
            return None
        ts = Time.from_msg(t.header.stamp).nanoseconds * 1e-9
        p = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]); q = t.transform.rotation
        yaw = float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.ego.add(ts, p, yaw)
        return ts, p, yaw

    def _brake_msg(self, status, reason, p, v, yaw):
        Ub = self.lp.brake_controls(v); P, V, A = self.lp.rollout(np.asarray(p, float), np.asarray(v, float), Ub, 0.0)
        return self._publish(status, reason, P, V, A, self.lp.plan_yaw(V, yaw), 0.0, [], float(np.linalg.norm(v)), 0.0, 0.0, 0, 0, 0.0)

    def _hold_at_goal(self, p, v, yaw):
        """Latched at the goal. Position hold ON the goal; sidestep only while a moving object's predicted path comes too close; then return to the goal and hold again."""
        g = np.array([self.hold_goal[0], self.hold_goal[1], self.lcfg.fixed_altitude_m if self.lcfg.fixed_altitude_m is not None else self.hold_goal[2]])
        dyn = self.dyn if (self.dyn is not None and self._fresh(self.dyn_t)) else None
        cap = min(1.5, self.operator_cap) if self.operator_cap is not None else 1.5
        pub = lambda r, why, tag, c: self._publish(STATUS[r.status], r.reason or why, r.positions, r.velocities, r.accelerations, r.yaws, c, [tag], r.braking_distance, r.min_clearance, r.cost, r.feasible, r.samples, r.compute_ms)
        threat = dyn is not None and self.lp._dyn_threat(p, dyn)
        self.threat_ticks = min(getattr(self, 'threat_ticks', 0) + 1, 100) if threat else 0
        if threat and (self.threat_ticks >= 3 or self.hold_phase == 'evade'):        # a moving object is closing in on the vehicle (seen in 3 cycles in a row, not a one-cycle blip): step away
            self.hold_phase = 'evade'
            pub(self.lp.plan(self.field, None, p, v, yaw, cap, dyn), 'moving object close', 'evade', cap); return
        d = float(np.linalg.norm(p[:2] - g[:2]))
        if d > self.hold_return_m or (self.hold_phase in ('evade', 'wait', 'return') and d > self.lcfg.goal_tolerance_m):
            if dyn is not None and self.lp._dyn_threat(g, dyn):                      # the object is still at / heading for the goal: wait here, do not fly back into it
                self.hold_phase = 'wait'
                Ub = self.lp.brake_controls(v); P, V, A = self.lp.rollout(p, v, Ub, 0.0)
                self._publish(LocalTrajectory.OK, 'waiting for the moving object to leave the goal', P, V, A, self.lp.plan_yaw(V, yaw), 0.0, ['wait_goal_clear'], float(np.linalg.norm(v)), 0.0, 0.0, 0, 0, 0.0); return
            self.hold_phase = 'return'
            n = max(int(d / 0.1), 2); line = p[None, :] + (np.array([g[0], g[1], p[2]]) - p)[None, :] * np.linspace(0.0, 1.0, n)[:, None]
            ref = None
            if (self.field.d_occ(line) >= self.lp.r_coll()).all() and (self.field.d_unk(line) >= self.lcfg.probe_unknown_m).all():
                ref = PathRef([p, np.array([g[0], g[1], p[2]])], self.limits, arrival_gain=self.lcfg.arrival_gain, arrival_floor=self.lcfg.arrival_floor_m_s)      # straight back
            elif self.ref is not None and np.linalg.norm(np.asarray(self.ref.goal)[:2] - g[:2]) < self.hold_return_m:
                ref = self.ref                                                           # straight line blocked: the global planner's current route to the same goal
            if ref is None:
                self._brake_msg(LocalTrajectory.NO_REFERENCE, 'away from the goal and no free route back yet', p, v, yaw); return
            pub(self.lp.plan(self.field, ref, p, v, yaw, 1.0, dyn), 'returning to the goal', 'return_to_goal', 1.0); return
        if self.field.d_occ(g[None])[0] < self.lcfg.footprint_radius_m:                 # the map now shows an obstacle on the goal itself: never command a position inside it
            self._brake_msg(LocalTrajectory.STATE_UNSAFE, 'goal position is no longer free: holding here', p, v, yaw); return
        if self.hold_phase != 'hold':
            self.hold_phase = 'hold'; self.hold_yaw = yaw; self.lp.reset()
        N = self.lcfg.horizon_steps                                                    # POSITION HOLD: every sample of the trajectory is the goal itself, zero velocity, fixed heading
        self._publish(LocalTrajectory.GOAL_REACHED, 'holding position at the goal', np.repeat(g[None], N + 1, 0), np.zeros((N + 1, 3)), np.zeros((N, 3)), np.full(N + 1, self.hold_yaw), 0.0, ['hold_goal'], 0.0,
                      float(self.field.d_occ(g[None])[0] - self.lp.r_coll()), 0.0, 0, 0, 0.0)

    def _tick(self):
        s = self._state()
        if s is None:
            self._publish_empty(LocalTrajectory.NO_STATE, 'no map->base_link transform'); return
        ts, p, yaw = s
        v = self.ego.velocity()
        if v is None:
            self._publish_empty(LocalTrajectory.NO_STATE, 'velocity estimate not yet available'); return
        v = np.asarray(v, float)
        if self.now() - ts > self.max_state_age:
            self._brake_msg(LocalTrajectory.NO_STATE, 'pose is %.2f s old' % (self.now() - ts), p, v, yaw); return
        if self.field is None:
            self._brake_msg(LocalTrajectory.NO_MAP, 'no map received', p, v, yaw); return
        if self.now() - self.grid_t > 2.0:
            self._brake_msg(LocalTrajectory.STALE_MAP, 'map is %.1f s old' % (self.now() - self.grid_t), p, v, yaw); return
        if self.ref is not None:                                                       # the goal of the current route; while latched only a clearly different route end (> 0.3 m) releases the hold
            rg = np.asarray(self.ref.goal, float)                                      # (the global planner keeps re-planning from the hover point and its snapped goal may jitter by a cell)
            if not self.at_goal or self.hold_goal is None or np.linalg.norm(rg[:2] - self.hold_goal[:2]) > self.hold_return_m:
                if self.at_goal:
                    self.at_goal = False; self.hold_phase = ''
                self.hold_goal = rg.copy()
        if (not self.at_goal and self.hold_goal is not None and p[2] > 0.5 and np.linalg.norm(p[:2] - self.hold_goal[:2]) < self.lcfg.goal_tolerance_m
                and abs(p[2] - self.hold_goal[2]) < 0.3 and np.linalg.norm(v) < self.lcfg.goal_speed_m_s):
            self.at_goal = True; self.hold_phase = ''                                  # reached: latch
        if self.at_goal:
            self._hold_at_goal(p, v, yaw); return
        if self.ref is None:
            dyn0 = self.dyn if (self.dyn is not None and self._fresh(self.dyn_t)) else None
            if dyn0 is not None and self.lp._dyn_threat(p, dyn0):                  # no route but a moving object is closing in: sidestep, never just sit there
                cap0 = min(1.5, self.operator_cap) if self.operator_cap is not None else 1.5
                r = self.lp.plan(self.field, None, p, v, yaw, cap0, dyn0)
                self._publish(STATUS[r.status], r.reason or 'moving object close', r.positions, r.velocities, r.accelerations, r.yaws, cap0, ['evade'], r.braking_distance, r.min_clearance, r.cost, r.feasible, r.samples, r.compute_ms)
                return
            self._brake_msg(LocalTrajectory.NO_REFERENCE, 'no global path (withdrawn or never received)', p, v, yaw); return
        dt = (self.now() - self.t_last) if self.t_last else 1.0 / self.rate; self.t_last = self.now()
        rc = self.lp.r_coll()
        # governor inputs
        _, s_cur = self.ref.project(p[None]); sp = float(np.linalg.norm(v)); look = self.lp.stop_distance(sp) + 2.0
        pts, tan = self.ref.points_at(np.minimum(float(s_cur[0]) + np.arange(0.0, look + 1e-9, 0.2), self.ref.L))
        clear = float((self.field.d_occ(pts) - rc).min())
        left, right = lateral_clearances(self.field, pts, tan, rc)
        width = float((left + right).min())
        glass_near = False
        if self.glass[1] is not None and self._fresh(getattr(self, 'glass_t', None), self.glass_stale):
            glass_near = any(pr and np.linalg.norm(np.array([x, y, z]) - p) < self.gcfg.glass_radius_m for x, y, z, pr in self.glass[1][1])
        vio = self.vio[0] if self._fresh(self.vio[1]) else None
        gi = GovernorInputs(min_clearance_ahead_m=clear, corridor_width_m=width, glass_near=glass_near, vio_quality=vio,
                            front_camera=self.cam['front_camera'][0] if self._fresh(self.cam['front_camera'][1], self.cam_stale) or self.cam['front_camera'][1] is None else 'STALE',
                            rear_camera=self.cam['rear_camera'][0] if self._fresh(self.cam['rear_camera'][1], self.cam_stale) or self.cam['rear_camera'][1] is None else 'STALE',
                            risk_level=self.risk[0] if self._fresh(self.risk[1]) else 0, vio_required=self.require_vio)
        cap, why = self.gov.update(dt, gi)
        if self.operator_cap is not None and self.operator_cap < cap:
            cap = self.operator_cap; why = list(why) + ['operator_limit']
        if self.voa_on and self.voa is not None and self._fresh(self.voa[1]):       # independent of the voxel map: straight from the depth points of the last second
            hd = v[:2] if sp > 0.3 else tan[0][:2]
            if np.linalg.norm(hd) > 1e-3:
                d_voa = distance_in_direction(self.voa[0], float(np.arctan2(hd[1], hd[0])) - yaw, self.voa_cone)
                lim = max(speed_limit(d_voa, rc + self.voa_extra, self.limits.max_deceleration, self.lcfg.reaction_time_s), self.voa_min)   # never zero: the hard stop is the braking-distance invariant
                if lim < cap:
                    cap = lim; why = list(why) + ['voa']
        dyn = self.dyn if (self.dyn is not None and self._fresh(self.dyn_t)) else None
        r = self.lp.plan(self.field, self.ref, p, v, yaw, cap, dyn)
        self._publish(STATUS[r.status], r.reason, r.positions, r.velocities, r.accelerations, r.yaws, cap, why, r.braking_distance, r.min_clearance, r.cost, r.feasible, r.samples, r.compute_ms)

    def _publish_empty(self, status, reason):
        m = LocalTrajectory(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = self.map_frame
        m.status, m.reason, m.dt = status, reason, float(self.lcfg.dt)
        self.pub.publish(m)

    def _publish(self, status, reason, P, V, A, Y, cap, why, bd, mc, cost, feas, n, ms):
        m = LocalTrajectory(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = self.map_frame
        m.dt = float(self.lcfg.dt); m.status, m.reason = int(status), reason
        m.positions = [Point(x=float(q[0]), y=float(q[1]), z=float(q[2])) for q in P]
        m.velocities = [Vector3(x=float(q[0]), y=float(q[1]), z=float(q[2])) for q in V]
        m.accelerations = [Vector3(x=float(q[0]), y=float(q[1]), z=float(q[2])) for q in A]
        m.yaws = [float(y) for y in Y]
        m.speed_cap, m.speed_cap_reasons = float(cap), ','.join(why)
        m.braking_distance, m.min_clearance, m.cost = float(bd), float(min(mc, 99.0)), float(cost)
        m.feasible_samples, m.samples, m.compute_ms = int(feas), int(n), float(ms)
        self.pub.publish(m)
        mk = MarkerArray(); l = Marker(); l.header = m.header; l.ns, l.id, l.type = 'local_traj', 0, Marker.LINE_STRIP
        l.scale.x = 0.04; l.pose.orientation.w = 1.0
        l.color.r, l.color.g, l.color.b, l.color.a = (0.2, 0.6, 1.0, 1.0) if status == LocalTrajectory.OK else (1.0, 0.3, 0.1, 1.0)
        l.points = m.positions
        # [2026-11-11] the 2 s MPPI plan is re-optimised every cycle (it jitters and never reaches the goal): draw it thin, and draw the STABLE remaining route to the goal in blue
        l.scale.x = 0.06; l.color.r, l.color.g, l.color.b = (1.0, 0.65, 0.1) if status == LocalTrajectory.OK else (1.0, 0.1, 0.1)   # [USER 2026-12-04 'local planner is not drawn'] was 0.02: invisible in RViz, especially when the drone is slow and the 2 s plan is only centimetres long
        mk.markers.append(l)
        if self.ref is not None:
            r = Marker(); r.header = m.header; r.ns, r.id, r.type = 'route_to_goal', 1, Marker.LINE_STRIP
            r.scale.x = 0.07; r.pose.orientation.w = 1.0; r.color.r, r.color.g, r.color.b, r.color.a = 0.1, 0.45, 1.0, 1.0
            _, sc = self.ref.project(np.asarray(P[0], float)[None])
            pts = [P[0]] + [w for w, cs in zip(self.ref.W, self.ref.cum) if cs > float(sc[0]) + 0.05]
            r.points = [Point(x=float(q[0]), y=float(q[1]), z=float(q[2])) for q in pts]
            mk.markers.append(r)
        self.pub_mark.publish(mk)


def main():
    rclpy.init()
    n = LocalNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.try_shutdown()
