"""PX4 bridge node: FlightCommand + LocalTrajectory (ROS, map frame ENU) -> px4_msgs offboard setpoints (PX4 local frame NED) over uXRCE-DDS.

Publishes /fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint, /fmu/in/vehicle_command (stream_hz), /px4_bridge/status.
Reads    /fmu/out/vehicle_status, vehicle_local_position, vehicle_land_detected, battery_status, TF map->base_link (alignment fit and residual only).
PX4 keeps attitude/rate control and its own failsafes; this node never commands motors. The OffboardControlMode heartbeat is published for as long as the node lives."""
import math
import os
import re
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from px4_msgs.msg import (BatteryStatus, OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLandDetected, VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Range
from tf2_ros import Buffer, TransformException, TransformListener

from drone_three_control import setpoints as S
from drone_three_control.align import FrameAlignment
from drone_three_interfaces.msg import FlightCommand, LocalTrajectory, Px4BridgeStatus
from .logic import NAV_OFFBOARD, BridgeLogic, Command, Px4State
from .sonar_guard import FRONT, REAR, GuardConfig, Reading, SonarGuard

NAN = float('nan')


def load_cfg(config_dir):
    with open(os.path.join(config_dir, 'flight_controller.yaml')) as f:
        return yaml.safe_load(f)['px4_bridge']


def yaw_from_quat(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class BridgeNode(Node):
    def __init__(self):
        super().__init__('px4_bridge')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        cfg = load_cfg(self.get_parameter('config_dir').value); self.cfg = cfg; lim = cfg['limits']
        self.gen = S.SetpointGenerator(S.ControlConfig(
            lookahead_s=cfg['lookahead_s'], takeoff_climb_rate_m_s=cfg['takeoff_climb_rate_m_s'], takeoff_tolerance_m=cfg['takeoff_tolerance_m'], trajectory_max_age_s=cfg['trajectory_max_age_s'],
            max_horizontal_speed=lim['max_horizontal_speed'], max_vertical_speed=lim['max_vertical_speed'], max_acceleration=lim['max_acceleration'], max_yaw_rate=lim['max_yaw_rate'],
            max_lead_m=lim['max_lead_m'], brake_deceleration=lim['brake_deceleration'], min_hold_z_m=lim.get('min_hold_z_m'),
            acc_ff_gain=cfg.get('acc_feedforward_gain', 1.0), acc_ff_tau_s=cfg.get('acc_feedforward_tau_s', 0.0), max_jerk=cfg.get('max_jerk_m_s3')))
        self.logic = BridgeLogic(cfg)
        sg = cfg.get('sonar_guard', {})
        self.sonar_on = bool(sg.get('enabled', True))
        self.guard = SonarGuard(GuardConfig(**{k: v for k, v in sg.items() if k != 'enabled'}))
        self.sonar = {FRONT: Reading(), REAR: Reading()}; self.sonar_stop = ''
        if self.sonar_on:
            for side in (FRONT, REAR):
                self.create_subscription(Range, '/%s_sonar/range' % side, lambda m, s=side: self.on_sonar(s, m), qos_profile_sensor_data)
        else:
            self.get_logger().info('sonar guard removed in drone_1.5.2 (px4_bridge.sonar_guard.enabled: false): no ultrasonic stop; depth cameras + local planner only')
        self.align = None; self.residual = (NAN, NAN); self.cmd = Command(); self.traj = None
        self.st = None; self.st_t = -1e9; self.lp = None; self.lp_t = -1e9; self.ld = None; self.bat = None; self.cur_mode = S.IDLE; self.applied_alt = None
        self.n_sp = 0; self.t_rate = time.time(); self.sp_rate = 0.0; self.last = None; self.last_watchdog = ''; self.last_result = ''
        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)
        out_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.create_subscription(VehicleStatus, cfg['topics']['vehicle_status'], self.on_status, px4_qos)
        self.create_subscription(VehicleLocalPosition, cfg['topics']['vehicle_local_position'], self.on_lp, px4_qos)
        self.create_subscription(VehicleLandDetected, cfg['topics']['vehicle_land_detected'], lambda m: setattr(self, 'ld', m), px4_qos)
        self.create_subscription(BatteryStatus, cfg['topics']['battery_status'], lambda m: setattr(self, 'bat', m), px4_qos)
        self.create_subscription(FlightCommand, '/mission/flight_command', self.on_cmd, 5)
        self.create_subscription(LocalTrajectory, '/planner/local_trajectory', self.on_traj, 5)
        self.p_mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', out_qos)
        self.p_sp = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', out_qos)
        self.p_cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', out_qos)
        self.p_status = self.create_publisher(Px4BridgeStatus, '/px4_bridge/status', 5)
        self.tfb = Buffer(); self.tfl = TransformListener(self.tfb, self, spin_thread=True)
        self.create_timer(1.0 / cfg['stream_hz'], self.stream)
        self.create_timer(1.0 / cfg['status_hz'], self.publish_status)
        self.get_logger().info('px4 bridge: stream %.0f Hz, limits %s, command stale %.1f s, autonomy-loss land %.1f s' % (cfg['stream_hz'], lim, cfg['command_stale_s'], cfg['autonomy_loss_land_s']))

    # ---- inputs -----------------------------------------------------------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, m): self.st, self.st_t = m, self.now()
    def on_lp(self, m): self.lp, self.lp_t = m, self.now()

    def on_sonar(self, side, m):
        # the bridge's own clock stamps the arrival: a frozen driver or a dead link must age out, whatever stamp the message carries
        self.sonar[side] = Reading(self.now(), float(m.range), bool(m.min_range <= m.range <= m.max_range))

    def on_cmd(self, m):
        self.cmd = Command(int(m.mode), bool(m.arm), float(m.takeoff_altitude_m), self.now())
        if m.reason and m.reason != getattr(self, '_reason', ''):
            self._reason = m.reason; self.get_logger().info('command: %s arm=%s (%s)' % (S.MODE_NAMES.get(m.mode, m.mode), m.arm, m.reason))

    def on_traj(self, m):
        n = len(m.positions)
        if n < 2 or len(m.velocities) != n or len(m.yaws) != n or len(m.accelerations) < n - 1:
            self.traj = S.Trajectory(self.now(), 0.0, np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0), int(m.status)); return       # malformed: refused by validate_trajectory
        P = np.array([[p.x, p.y, p.z] for p in m.positions]); V = np.array([[v.x, v.y, v.z] for v in m.velocities]); A = np.array([[a.x, a.y, a.z] for a in m.accelerations])
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.traj = S.Trajectory(stamp, float(m.dt), P, V, A, np.array(m.yaws, float), int(m.status))

    # ---- state ------------------------------------------------------------------------------------------------------------------------------
    def px4_state(self, now):
        fresh = self.st is not None and self.lp is not None and now - self.st_t < self.cfg['px4_status_stale_s'] and now - self.lp_t < self.cfg['px4_state_stale_s']
        valid = bool(self.lp and self.lp.xy_valid and self.lp.z_valid and self.lp.v_xy_valid and self.lp.v_z_valid)
        landed = bool(self.ld.landed) if self.ld is not None else True
        return Px4State(connected=fresh, armed=bool(self.st and self.st.arming_state == VehicleStatus.ARMING_STATE_ARMED), landed=landed, nav_state=int(self.st.nav_state) if self.st else 0,
                        preflight_ok=bool(self.st and self.st.pre_flight_checks_pass), local_valid=valid)

    def map_pose(self):
        try:
            t = self.tfb.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        tr = t.transform.translation
        return np.array([tr.x, tr.y, tr.z]), yaw_from_quat(t.transform.rotation), t.header.stamp.sec + t.header.stamp.nanosec * 1e-9

    def update_alignment(self, ps: Px4State, now):
        """Fit on the ground (disarmed, landed), freeze in flight. The residual in flight is the consistency check between PX4's estimate and the map pose."""
        mp = self.map_pose()
        if mp is None or not ps.local_valid or not ps.connected:
            self.residual = (NAN, NAN); return
        p_px4 = np.array([self.lp.x, self.lp.y, self.lp.z]); head = float(self.lp.heading)
        if not ps.armed and ps.landed and self.cfg['align_when_landed_only']:
            self.align = FrameAlignment.fit(mp[0], mp[1], p_px4, head)
        elif self.align is None and not self.cfg['align_when_landed_only']:
            self.align = FrameAlignment.fit(mp[0], mp[1], p_px4, head)
        if self.align is not None:
            d = self.align.pos_to_px4(mp[0]) - p_px4
            self.residual = (float(np.hypot(d[0], d[1])), float(abs(d[2])))

    # ---- output -----------------------------------------------------------------------------------------------------------------------------
    def vehicle_command(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand(); m.timestamp = int(self.now() * 1e6); m.command = command; m.param1 = float(p1); m.param2 = float(p2)
        m.target_system = 1; m.target_component = 1; m.source_system = 1; m.source_component = 1; m.from_external = True
        self.p_cmd.publish(m)

    SEND = {'offboard': lambda s: s.vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0),
            'arm': lambda s: s.vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0),
            'disarm': lambda s: s.vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0),
            'land': lambda s: s.vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)}

    def stream(self):
        now = self.now(); ps = self.px4_state(now); self.update_alignment(ps, now)
        frame_bad = bool(self.align is not None and ps.armed and (self.residual[0] > self.cfg['frame_residual_limit_m'] or self.residual[1] > self.cfg['frame_residual_limit_m']))
        self.sonar_stop = ''
        if self.sonar_on and ps.armed and self.lp is not None and self.align is not None and ps.local_valid:
            v = self.align.vec_from_px4([self.lp.vx, self.lp.vy, self.lp.vz]); yaw = self.align.yaw_from_px4(float(self.lp.heading))
            self.sonar_stop = self.guard.update(now, self.sonar[FRONT], self.sonar[REAR], float(v[0] * math.cos(yaw) + v[1] * math.sin(yaw)))
        d = self.logic.decide(now, ps, self.cmd, frame_residual_bad=frame_bad, frame_aligned=self.align is not None, sonar_stop=self.sonar_stop)
        for s in d.send:
            self.SEND[s](self); self.get_logger().info('PX4 <- %s (%s)' % (s, d.result))
        key = re.sub(r'[0-9.]+', '#', d.watchdog)                         # the text carries a changing age: log only when the KIND of watchdog changes
        if key != self.last_watchdog:
            if d.watchdog: self.get_logger().warn('watchdog: %s' % d.watchdog)       # explicit branches: one call site must keep one severity (rclpy raises otherwise)
            else: self.get_logger().info('watchdog: cleared')
            self.last_watchdog = key
        if d.result and d.result != self.last_result and not d.result.startswith(('arm: waiting', 'arm: engaging')):
            self.get_logger().info(d.result)
        self.last_result = d.result or self.last_result
        self.cur_mode = d.mode; self.watchdog = d.watchdog
        if ps.armed and not ps.landed and self.lp is not None and not self.lp.heading_good_for_control:
            self._hg = getattr(self, '_hg', now)
            if now - self._hg > 10.0 and not getattr(self, '_hg_warned', False):
                self._hg_warned = True; self.get_logger().warn('EKF2 heading_good_for_control still false 10 s into the flight')
        else:
            self._hg = now
        # setpoint (PX4 frame) --------------------------------------------------------------------------------------------------------------
        if self.align is None or not ps.connected or not ps.local_valid:
            self.heartbeat(); return                                       # no valid state: heartbeat only, PX4 decides (its own offboard/position failsafes apply)
        veh = S.Vehicle(self.align.pos_from_px4([self.lp.x, self.lp.y, self.lp.z]), self.align.vec_from_px4([self.lp.vx, self.lp.vy, self.lp.vz]), self.align.yaw_from_px4(float(self.lp.heading)))
        if d.mode != self.gen.mode or (d.mode == S.TAKEOFF and self.applied_alt != self.cmd.takeoff_altitude_m):
            self.gen.set_mode(d.mode, now, veh, self.cmd.takeoff_altitude_m); self.applied_alt = self.cmd.takeoff_altitude_m
        sp = self.gen.update(now, veh, self.traj)
        if sp is None:
            self.heartbeat(); return
        self.last = sp
        if ps.armed and ps.nav_state != NAV_OFFBOARD:
            # PX4 is flying its own mode (AUTO_LAND, failsafe, ...). /fmu/in/trajectory_setpoint writes the SAME uORB topic that PX4's flight tasks and its land detector use:
            # a hold setpoint here overwrote AUTO_LAND's descent setpoint, in_descend flickered and the landing was never confirmed (no auto-disarm). Heartbeat only.
            self.heartbeat(); self.n_sp_suppressed = getattr(self, 'n_sp_suppressed', 0) + 1; return
        a = self.align
        m = TrajectorySetpoint(); m.timestamp = int(now * 1e6)
        m.position = [float(v) for v in a.pos_to_px4(sp.pos)]; m.velocity = [float(v) for v in a.vec_to_px4(sp.vel)]; m.acceleration = [float(v) for v in a.vec_to_px4(sp.acc)]
        m.yaw = float(a.yaw_to_px4(sp.yaw)); m.yawspeed = float(a.yawrate_to_px4(sp.yawspeed))
        self.heartbeat(); self.p_sp.publish(m); self.n_sp += 1
        if sp.fault and sp.fault != getattr(self, '_fault', ''):
            self.get_logger().warn('follow fallback: %s' % sp.fault)
        self._fault = sp.fault

    def heartbeat(self):
        m = OffboardControlMode(); m.timestamp = int(self.now() * 1e6); m.position = True; m.velocity = True; m.acceleration = True; self.p_mode.publish(m)

    def publish_status(self):
        now = self.now(); ps = self.px4_state(now); m = Px4BridgeStatus(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'map'
        m.px4_connected = ps.connected; m.status_age_s = float(max(now - self.st_t, now - self.lp_t)) if self.st and self.lp else float('inf'); m.armed = ps.armed; m.landed = ps.landed
        m.offboard_active = ps.nav_state == 14; m.nav_state = ps.nav_state; m.failsafe = bool(self.st and self.st.failsafe); m.pre_flight_checks_pass = ps.preflight_ok; m.local_position_valid = ps.local_valid; m.heading_good_for_control = bool(self.lp and self.lp.heading_good_for_control)
        m.bridge_mode = S.MODE_NAMES.get(self.cur_mode, '?'); m.watchdog = getattr(self, 'watchdog', ''); m.command_age_s = float(now - self.cmd.stamp) if self.cmd.stamp > -1e8 else float('inf')
        m.trajectory_age_s = float(now - self.traj.stamp) if self.traj is not None else float('inf'); m.takeoff_done = bool(self.gen.takeoff_done and self.gen.mode == S.TAKEOFF)
        m.frame_aligned = self.align is not None; m.frame_residual_m = float(max(self.residual)) if np.all(np.isfinite(self.residual)) else float('nan')
        t = time.time(); dt = t - self.t_rate
        if dt >= 1.0: self.sp_rate = self.n_sp / dt; self.n_sp = 0; self.t_rate = t
        m.setpoint_rate_hz = float(self.sp_rate); m.clamped = bool(self.last and self.last.clamped); m.last_command_result = self.logic.result
        m.battery_remaining = float(self.bat.remaining) if self.bat is not None and math.isfinite(self.bat.remaining) else -1.0; m.battery_warning = int(self.bat.warning) if self.bat else 0
        m.altitude_m = float(self.align.pos_from_px4([self.lp.x, self.lp.y, self.lp.z])[2]) if self.align is not None and self.lp is not None else float('nan')
        self.p_status.publish(m)


def main():
    rclpy.init(); n = BridgeNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
