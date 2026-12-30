#!/usr/bin/env python3
"""Closed-loop SYNTHETIC rig for the drone_1.5.2 wiring (no camera / no Pixhawk needed).

Stands in for what vio_test publishes, with the SAME topic names, frames and TF tree:
  /camera/camera/depth/image_rect_raw (16UC1, 640x360, frame camera_depth_optical_frame) + /camera/camera/depth/camera_info
  /vio/status (JSON String, vio_guard format), TF map->odom (static), odom->base_link, base_link->camera_link (static, vio b2c), camera_link->optical (static)
Scene: a box room with floor, one static pillar and a person-sized box that walks across the route. Depth is ray-cast, quantised to mm.
Closed loop: the 'drone' is moved kinematically along /planner/local_trajectory (0.10 s lookahead), i.e. the real mapping / planners / perception run on it.
Prints a one-line result at the end (reached goal? min distance to pillar / person, dynamic tracks seen).
  python3 tests/synthetic_rig.py --goal 5 0 --seconds 90 [--no-person] [--hold]"""
import os
import argparse
import json
import collections, math
import threading
import time

import numpy as np
import rclpy
from drone_three_interfaces.msg import DynamicObjectArray, LocalTrajectory
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import DistanceSensor, VehicleOpticalFlow
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

W, H, FX, FY, CX, CY = 640, 360, 320.789, 320.789, 323.695, 181.430
DIV = 2                                      # render divisor: rendered at 1/DIV resolution (numpy ray casting); intrinsics divided accordingly in camera_info
RW, RH = W // DIV, H // DIV
B2C = (0.01174, 0.00552, -0.0051)
FLOOR_Z = -0.105
ROOM = dict(x=(-2.0, 7.5), y=(-2.5, 2.5), z=(FLOOR_Z, 2.6))     # every wall inside the mapper's 6 m range: missing depth never clears space, and the local planner will not fly into unknown space
PILLAR = (2.2, 0.0, 0.3)           # centre x, y, half-width -> 0.6 m square pillar, floor to ceiling
R_FLU_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)      # optical axes (x right, y down, z fwd) expressed in FLU: columns = optical x,y,z


def yaw_R(y):
    c, s = math.cos(y), math.sin(y)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def q_from_R(R):
    w = math.sqrt(max(1 + R[0, 0] + R[1, 1] + R[2, 2], 0)) / 2
    return ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)


def ray_box(o, D, lo, hi):
    """first positive hit distance of rays o + t*D (D: Nx3 unit-ish) with the AABB, inf if none"""
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (lo - o) / D, (hi - o) / D
    tn, tf = np.minimum(t1, t2).max(1), np.maximum(t1, t2).min(1)
    return np.where((tf >= tn) & (tf > 0), np.where(tn > 0, tn, np.inf), np.inf)


class Rig(Node):
    def __init__(self, a):
        super().__init__('synthetic_rig')
        self.a = a
        self.p = np.array([a.x0, a.y0, 0.0 if a.ground else a.z0]); self.v = np.zeros(3); self.yaw = a.yaw0          # a drone that has already taken off to the flight height (mission manager does that in flight)
        self.t0 = time.monotonic(); self.traj = None
        u, v = np.meshgrid(np.arange(RW) * DIV + 0.5, np.arange(RH) * DIV + 0.5)
        d = np.stack([(u - CX) / FX, (v - CY) / FY, np.ones_like(u, float)], -1).reshape(-1, 3)
        self.dopt = d
        self.world = None
        if a.world:                                                                  # Gazebo SDF world (boxes) rendered instead of the built-in room; map origin = spawn point
            import sim_world
            self.a_world = a.world; self.a_spawn = a.spawn
            self.world = sim_world.World(sim_world.resolve(a.world, a.worlds_dir), a.spawn)
            self.Dimg = d.reshape(RH, RW, 3); self.Kimg = (FX / DIV, FY / DIV, CX / DIV, CY / DIV)
            self.get_logger().info('world %s: %d boxes (spawn %s)' % (a.world, len(self.world.C), a.spawn))
            self._pub_world()
        self.pub_d = self.create_publisher(Image, '/camera/camera/depth/image_rect_raw', qos_profile_sensor_data)
        self.pub_i = self.create_publisher(CameraInfo, '/camera/camera/depth/camera_info', qos_profile_sensor_data)
        self.pub_s = self.create_publisher(String, '/vio/status', 10)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', 5)
        self.pub_flow = self.create_publisher(VehicleOpticalFlow, '/fmu/out/vehicle_optical_flow', qos_profile_sensor_data)      # simulated H-Flow, as PX4 would export it
        self.pub_rng = self.create_publisher(DistanceSensor, '/fmu/out/distance_sensor', qos_profile_sensor_data)
        self._hf_n = 0; self._hf_t = time.monotonic()
        self.tfb, self.stf = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.state = 'ground' if a.ground else 'fly'                       # ground -> (goal pose arrives) -> takeoff -> fly, like the mission manager on the real vehicle
        self.create_subscription(PoseStamped, '/goal_pose', self._on_goal, 5)
        self.create_subscription(LocalTrajectory, '/planner/local_trajectory', lambda m: setattr(self, 'traj', m), 5)
        self.create_subscription(DynamicObjectArray, '/perception/dynamic_objects', self._dyn, 5)
        self.dyn_seen, self.min_pillar, self.min_person, self.goal_sent, self.trail = 0, 9.0, 9.0, False, []; self.max_exc = 0.0; self.reached_once = False; self.reach_t = None
        st = []
        for par, ch, xyz, R in (('map', 'odom', (0, 0, 0), np.eye(3)), ('base_link', 'camera_link', B2C, np.eye(3)),
                                ('camera_link', 'camera_depth_optical_frame', (0, 0, 0), R_FLU_OPT)):
            m = TransformStamped(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id, m.child_frame_id = par, ch
            m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, xyz)
            q = q_from_R(R); m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
            st.append(m)
        self.stf.sendTransform(st)
        self.hist = collections.deque(maxlen=200); self.lock = threading.Lock(); self.pose_stamp = self.get_clock().now().to_msg(); self.last_loop = time.monotonic(); self.done = False
        threading.Thread(target=self._tf_loop, daemon=True).start()      # like vio_guard: its own process/thread, never blocked by depth rendering
        self.create_timer(1 / 15.0, self._depth)
        self.create_timer(0.1, self._status)
        self.create_timer(0.5, self._end)

    def person(self, t):
        if self.a.no_person:
            return None
        start = self.a.person_start
        if self.a.person_after_reach > 0:                                            # repeatable: the person appears N s after the drone has arrived and holds the goal
            if self.reach_t is None:
                return None
            start = self.reach_t + self.a.person_after_reach
        if t < start:
            return None
        s = (t - start) * self.a.person_speed
        if self.a.person_mode == 'head':                                             # walks straight at the goal, coming from the direction the drone FACES (front camera only)
            if getattr(self, 'p_u', None) is None:
                self.p_u = np.array([math.cos(self.yaw), math.sin(self.yaw)])       # latched when the person appears; --person-x = start distance from the goal
            ctr = np.array(self.a.goal) + self.p_u * (self.a.person_x - s)
            if self.a.person_x - s < -1.0:
                return None
            return np.array([ctr[0] - 0.2, ctr[1] - 0.2, FLOOR_Z]), np.array([ctr[0] + 0.2, ctr[1] + 0.2, 1.7])
        y = 2.2 - s
        if y < -2.2:
            return None
        return np.array([self.a.person_x - 0.2, y - 0.2, FLOOR_Z]), np.array([self.a.person_x + 0.2, y + 0.2, 1.7])

    def _pub_world(self):
        """The world walls as RViz markers (/sim_world, latched) so you can see where the drone is flying; the drone itself only ever sees depth."""
        from visualization_msgs.msg import Marker, MarkerArray
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        self.pub_w = self.create_publisher(MarkerArray, '/sim_world', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        ma = MarkerArray(); W_ = self.world
        for i in range(len(W_.C)):
            m = Marker(); m.header.frame_id = 'map'; m.ns, m.id, m.type, m.action = 'world', i, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, W_.C[i]); q = q_from_R(W_.R[i])
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = map(float, q)
            m.scale.x, m.scale.y, m.scale.z = map(float, 2 * W_.H[i]); m.color.r = m.color.g = m.color.b = 0.6; m.color.a = 0.35
            ma.markers.append(m)
        import yaml as _y                                                            # optional labels: worlds/<name>.yaml {wall_x, gaps: {width: y}} -> a width label on every opening
        ly = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', os.path.basename(self.a_world) + '.yaml')
        if os.path.isfile(ly):
            y = _y.safe_load(open(ly)); sh = [-self.a_spawn[0], -self.a_spawn[1]]
            for j, lb in enumerate(y.get('labels', [])):                              # generic labels: [{text, x, y}] in the world frame (e.g. waypoints)
                m = Marker(); m.header.frame_id = 'map'; m.ns, m.id, m.type, m.action = 'wp_label', j, Marker.TEXT_VIEW_FACING, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(lb['x'] + sh[0]), float(lb['y'] + sh[1]), 1.9
                m.pose.orientation.w = 1.0; m.scale.z = 0.3; m.color.r = m.color.g = 1.0; m.color.b = 0.2; m.color.a = 1.0; m.text = str(lb['text']); ma.markers.append(m)
            for j, (wd, cy) in enumerate(sorted(y.get('gaps', {}).items())):
                m = Marker(); m.header.frame_id = 'map'; m.ns, m.id, m.type, m.action = 'gap_label', j, Marker.TEXT_VIEW_FACING, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(y.get('wall_x', 0.0) + sh[0] - 0.4), float(cy + sh[1]), 2.2
                m.pose.orientation.w = 1.0; m.scale.z = 0.3; m.color.r = m.color.g = 1.0; m.color.b = 0.2; m.color.a = 1.0; m.text = '%s m' % wd
                ma.markers.append(m)
        self.pub_w.publish(ma)

    def _hflow(self, p, yaw):
        """Simulated bottom-facing H-Flow (wired to the Pixhawk on the real drone): ~30 Hz flow + ground distance from the simulated pose."""
        self._hf_n += 1
        if self._hf_n % 3:
            return
        now = time.monotonic(); dt = max(now - self._hf_t, 1e-3); self._hf_t = now
        h = max(float(p[2]) - FLOOR_Z, 0.0)                                         # height of base_link above the floor
        with self.lock:
            vw = self.v.copy()
        c, sn = math.cos(yaw), math.sin(yaw); vbx, vby = c * vw[0] + sn * vw[1], -sn * vw[0] + c * vw[1]        # body-frame velocity (FLU)
        good = 0.08 <= h <= 7.5
        us = int(now * 1e6)
        f = VehicleOpticalFlow(); f.timestamp = f.timestamp_sample = us; f.device_id = 1
        f.pixel_flow = [float(-vby / max(h, 0.08) * dt), float(vbx / max(h, 0.08) * dt)]                                # rad accumulated over dt (approximate sign convention)
        f.delta_angle = [0.0, 0.0, 0.0]; f.distance_m = float(h) if good else float('nan'); f.integration_timespan_us = int(dt * 1e6)
        f.quality = 200 if good else 0; f.max_flow_rate = 7.4; f.min_ground_distance = 0.08; f.max_ground_distance = 7.5
        self.pub_flow.publish(f)
        d = DistanceSensor(); d.timestamp = us; d.device_id = 2; d.min_distance = 0.08; d.max_distance = 7.5; d.current_distance = float(h)
        d.variance = 0.0004 if good else 0.0; d.signal_quality = 100 if good else 0; d.type = DistanceSensor.MAV_DISTANCE_SENSOR_LASER
        self.pub_rng.publish(d)

    def _on_goal(self, m):
        if self.state == 'ground':
            self.state = 'takeoff'; self.get_logger().info('goal received: taking off to %.1f m' % self.a.fly_z)

    def _dyn(self, m):
        self.dyn_seen = max(self.dyn_seen, sum(1 for o in m.objects if o.is_moving))

    def _tf_loop(self):
        while not self.done:
            time.sleep(0.01)
            self._step()

    def _end(self):
        t = time.monotonic() - self.t0
        dg = float(np.hypot(*(self.p[:2] - np.array(self.a.goal))))
        if dg < 0.15 and self.reach_t is None:
            self.reach_t = t
        self.reached_once = self.reached_once or dg < 0.15
        if self.reached_once:
            self.max_exc = max(self.max_exc, dg)                                   # how far it left the goal after arriving = sidestep size
        if getattr(self, '_lt', -1) != int(t) and int(t) % self.a.log_every == 0:
            self._lt = int(t); tr = self.traj
            print('t=%5.1f pos=(%.2f,%.2f,%.2f) yaw=%.2f pillar_gap=%.2f | traj st=%s feas=%s clr=%s cap=%s v0=%s why=%s [%s]' % (t, *self.p, self.yaw,
                  max(abs(self.p[0] - PILLAR[0]), abs(self.p[1] - PILLAR[1])) - PILLAR[2],
                  (tr.status if tr else None), (tr.feasible_samples if tr else None), (round(tr.min_clearance, 2) if tr else None), (round(tr.speed_cap, 2) if tr else None),
                  ([round(tr.velocities[0].x, 2), round(tr.velocities[0].y, 2)] if tr and len(tr.velocities) else None), (tr.speed_cap_reasons if tr else None), (tr.reason[:60] if tr else None)), flush=True)
        if t > self.a.seconds:
            d = float(np.hypot(*(self.p[:2] - np.array(self.a.goal))))
            print('RESULT reached=%s dist_to_goal=%.2f min_pillar_gap=%.2f min_person_dist=%.2f dyn_tracks_seen=%d max_excursion=%.2f end=(%.2f,%.2f,%.2f)' % (
                d < 0.4, d, self.min_pillar, self.min_person, self.dyn_seen, self.max_exc, *self.p), flush=True)
            self.done = True
            raise SystemExit(0)

    def _step(self):
        t = time.monotonic() - self.t0
        dt = max(min(time.monotonic() - self.last_loop, 0.1), 1e-3); self.last_loop = time.monotonic()
        if self.state == 'ground':
            pass                                                                    # sitting on the floor, motors off
        if self.state == 'takeoff':
            with self.lock:                                                         # vertical climb, slows down on approach to the flight height
                vz = float(np.clip(1.5 * (self.a.fly_z - self.p[2]), 0.12, 0.6)); self.v = np.array([0.0, 0.0, vz]); self.p = self.p + self.v * dt
                if self.p[2] >= self.a.fly_z - 0.01:
                    self.p[2] = self.a.fly_z; self.v = np.zeros(3); self.state = 'fly'
        traj = self.traj if self.state == 'fly' else None      # the pose/TF below is published in EVERY state (ground, takeoff, fly)
        if traj is not None and len(traj.positions) > 1 and not self.a.hold:
            age = self.get_clock().now().nanoseconds * 1e-9 - (traj.header.stamp.sec + traj.header.stamp.nanosec * 1e-9)
            if age < 0.3:
                k = min(int((age + 0.10) / traj.dt), len(traj.positions) - 2)
                f = np.clip((age + 0.10) / traj.dt - k, 0, 1)
                P = lambda i: np.array([traj.positions[i].x, traj.positions[i].y, traj.positions[i].z])
                Vv = lambda i: np.array([traj.velocities[i].x, traj.velocities[i].y, traj.velocities[i].z])
                tgt = P(k) * (1 - f) + P(k + 1) * f
                vcmd = Vv(k) * (1 - f) + Vv(k + 1) * f
                with self.lock:
                    # autopilot-like vehicle: velocity setpoint from the trajectory + position correction, first-order lag (tau 0.3 s), 1.2 m/s envelope like the bridge clamp
                    vdes = vcmd + 1.5 * (tgt - self.p)
                    n = np.linalg.norm(vdes[:2])
                    if n > 1.2:
                        vdes[:2] *= 1.2 / n
                    vdes[2] = np.clip(vdes[2], -1.0, 1.0)
                    self.v += (vdes - self.v) * min(dt / 0.3, 1.0)
                    self.p = self.p + self.v * dt
                    yw = traj.yaws[min(k, len(traj.yaws) - 1)]
                    self.yaw += float(np.clip(math.atan2(math.sin(yw - self.yaw), math.cos(yw - self.yaw)), -1.0 * dt, 1.0 * dt))
            else:
                with self.lock:
                    self.v += (np.zeros(3) - self.v) * min(dt / 0.3, 1.0); self.p = self.p + self.v * dt
        elif self.state == 'fly':
            with self.lock:                                                          # no fresh trajectory: the autopilot holds position (damps velocity)
                self.v += (np.zeros(3) - self.v) * min(dt / 0.3, 1.0); self.p = self.p + self.v * dt
        m = TransformStamped(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id, m.child_frame_id = 'odom', 'base_link'
        with self.lock:
            p, yaw = self.p.copy(), self.yaw
            self.pose_stamp = m.header.stamp; self.hist.append((time.monotonic(), self.p.copy(), self.yaw, m.header.stamp))
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, p)
        q = q_from_R(yaw_R(yaw)); m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
        self.tfb.sendTransform(m)
        self._hflow(p, yaw)
        self.min_pillar = min(self.min_pillar, max(abs(p[0] - PILLAR[0]), abs(p[1] - PILLAR[1])) - PILLAR[2])   # centre-to-box distance (Chebyshev); body radius 0.40 => must stay > 0.40 when passing
        pr = self.person(t)
        if pr is not None:
            c = (pr[0][:2] + pr[1][:2]) / 2
            self.min_person = min(self.min_person, float(np.linalg.norm(p[:2] - c)) - 0.2)
        if not self.goal_sent and t > self.a.goal_after:
            g = PoseStamped(); g.header.frame_id = 'map'; g.pose.position.x, g.pose.position.y = self.a.goal; g.pose.orientation.w = 1.0
            self.pub_goal.publish(g); self.goal_sent = True
            self.get_logger().info('goal sent: %s' % (self.a.goal,))

    def _status(self):
        self.pub_s.publish(String(data=json.dumps({'state': 'OK', 'reason': 'synthetic', 'valid': True, 'epoch': 0, 'features': 80, 'odom_rate_hz': 400.0,
                                                   'publish_age_ms': 1.0, 'restarts': 0})))

    def _depth(self):
        t = time.monotonic() - self.t0
        with self.lock:
            old = [h for h in self.hist if time.monotonic() - h[0] >= 0.4]      # a pose whose TF was published >= 0.4 s ago: the image never beats its own transform
            _, p, yaw, stamp = old[-1] if old else (0, self.p.copy(), self.yaw, self.pose_stamp)
        R = yaw_R(yaw) @ R_FLU_OPT
        o = p + yaw_R(yaw) @ np.array(B2C)
        D = self.dopt @ R.T
        if self.world is not None:
            hit = self.world.cast(o, (D.reshape(RH, RW, 3)), R, self.Kimg)
        else:
            hit = np.full(len(D), np.inf)
            lo, hi = np.array([ROOM['x'][0], ROOM['y'][0], ROOM['z'][0]]), np.array([ROOM['x'][1], ROOM['y'][1], ROOM['z'][1]])
            with np.errstate(divide='ignore', invalid='ignore'):                      # inside of the room box: far slab hit
                t1, t2 = (lo - o) / D, (hi - o) / D
            hit = np.minimum(hit, np.maximum(t1, t2).min(1))
            pl = np.array([PILLAR[0] - PILLAR[2], PILLAR[1] - PILLAR[2], FLOOR_Z]), np.array([PILLAR[0] + PILLAR[2], PILLAR[1] + PILLAR[2], 2.6])
            hit = np.minimum(hit, ray_box(o, D, *pl))
        pr = self.person(t)
        if pr is not None:
            hit = np.minimum(hit, ray_box(o, D, *pr))
        z = np.where(np.isfinite(hit) & (hit > 0.2) & (hit < 8.0), hit, 0.0)
        z += np.random.normal(0, 0.004, z.shape) * (z > 0)
        img = np.clip(np.rint(z * 1000), 0, 65535).astype(np.uint16).reshape(RH, RW)
        m = Image(); m.header.stamp = stamp; m.header.frame_id = 'camera_depth_optical_frame'     # stamped with the pose it was rendered from, like a VIO-stamped frame
        m.height, m.width, m.encoding, m.step, m.data = RH, RW, '16UC1', RW * 2, img.tobytes()
        self.pub_d.publish(m)
        ci = CameraInfo(); ci.header = m.header; ci.height, ci.width = RH, RW
        ci.k = [FX / DIV, 0.0, CX / DIV, 0.0, FY / DIV, CY / DIV, 0.0, 0.0, 1.0]
        self.pub_i.publish(ci)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goal', type=float, nargs=2, default=[4.2, 0.0])
    ap.add_argument('--seconds', type=float, default=90.0)
    ap.add_argument('--goal-after', type=float, default=12.0)
    ap.add_argument('--no-person', action='store_true')
    ap.add_argument('--person-start', type=float, default=30.0)
    ap.add_argument('--person-x', type=float, default=3.6)
    ap.add_argument('--person-mode', choices=['cross', 'head'], default='cross')
    ap.add_argument('--person-after-reach', type=float, default=0.0)
    ap.add_argument('--person-speed', type=float, default=0.6)
    ap.add_argument('--log-every', type=int, default=2)
    ap.add_argument('--z0', type=float, default=1.0)
    ap.add_argument('--world', default='', help='Gazebo SDF world name/path made of boxes (e.g. round_tunnel_1m); default = built-in room')
    ap.add_argument('--worlds-dir', default='')
    ap.add_argument('--spawn', type=float, nargs=3, default=[0.0, 0.0, 0.0])
    ap.add_argument('--render-div', type=int, default=0, help='depth render divisor (default 2; 4 with --world)')
    ap.add_argument('--ground', action='store_true', help='start on the ground (z=0) and take off when the first goal pose arrives')
    ap.add_argument('--fly-z', type=float, default=1.0)
    ap.add_argument('--x0', type=float, default=0.0)
    ap.add_argument('--y0', type=float, default=0.0)
    ap.add_argument('--yaw0', type=float, default=0.0)
    ap.add_argument('--hold', action='store_true', help='do not follow trajectories (static scene check)')
    a = ap.parse_args()
    global DIV, RW, RH, PILLAR
    DIV = a.render_div or (4 if a.world else 2); RW, RH = W // DIV, H // DIV
    if a.world:
        PILLAR = (1e3, 1e3, 0.3)                                                    # the built-in pillar does not exist in an SDF world
        import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    rclpy.init()
    n = Rig(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
