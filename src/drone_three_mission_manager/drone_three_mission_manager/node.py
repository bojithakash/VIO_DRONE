"""Mission manager node: gathers inputs, runs the state machine (fsm.py), publishes /mission/state and the level-triggered /mission/flight_command.

Inputs : /px4_bridge/status, /front_camera/health, /rear_camera/health, /mapping/voxel_grid (freshness only), /planner/local_trajectory, /perception/collision_risk,
         /vio/status (optional unless mission.require_vio), /mission/goal (PoseStamped).
Control: services /mission/start /mission/abort /mission/emergency /mission/reset (std_srvs/Trigger).
Output : forwards the goal to /navigation/goal when AUTONOMOUS_NAVIGATION starts and every 5 s while it is not reached.
Localization: with mission.require_vio false the node uses PX4's own estimate and says so in MissionState.localization_source ('px4_ekf2_bringup'): this is NOT GPS-denied VIO."""
import dataclasses
import os

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from drone_three_interfaces.msg import CameraHealth, CollisionRisk, FlightCommand, LocalTrajectory, MissionState, Px4BridgeStatus, VioStatus, VoxelGrid, PlanStatus
from . import fsm as F

MODE = dict(IDLE=FlightCommand.IDLE, HOLD=FlightCommand.HOLD, TAKEOFF=FlightCommand.TAKEOFF, FOLLOW=FlightCommand.FOLLOW, LAND=FlightCommand.LAND, DISARM=FlightCommand.DISARM)
TRAJ = {0: 'OK', 1: 'BRAKING', 2: 'NO_REFERENCE', 3: 'NO_MAP', 4: 'STALE_MAP', 5: 'NO_STATE', 6: 'STATE_UNSAFE', 7: 'GOAL_REACHED', 8: 'SENSOR_STOP'}


def load(config_dir):
    with open(os.path.join(config_dir, 'flight_controller.yaml')) as f:
        raw = yaml.safe_load(f)['mission']
    names = {f.name for f in dataclasses.fields(F.MissionConfig)}
    cfg = F.MissionConfig(**{k: v for k, v in raw.items() if k in names})
    return cfg, raw


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', '')); self.declare_parameter('hover_seconds', 3.0); self.declare_parameter('autostart_on_goal', False)
        cfg, raw = load(self.get_parameter('config_dir').value); self.raw = raw; self.fsm = F.Fsm(cfg, self.now()); self.cfg = cfg
        self.bridge = None; self.bridge_t = -1e9; self.cam = {'front_camera': None, 'rear_camera': None}; self.cam_t = {'front_camera': -1e9, 'rear_camera': -1e9}
        self.grid_stamp = -1e9; self.traj = None; self.traj_t = -1e9; self.risk = None; self.risk_t = -1e9; self.vio = None; self.vio_t = -1e9
        self.goal = None; self.goal_sent = -1e9; self.start_t = None; self.abort = False; self.emergency = False; self.reset = False
        lat = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Px4BridgeStatus, '/px4_bridge/status', lambda m: (setattr(self, 'bridge', m), setattr(self, 'bridge_t', self.now())), 5)
        for c in self.cam:
            self.create_subscription(CameraHealth, '/%s/health' % c, lambda m, c=c: (self.cam.__setitem__(c, m), self.cam_t.__setitem__(c, self.now())), lat)
        self.create_subscription(VoxelGrid, '/mapping/voxel_grid', lambda m: setattr(self, 'grid_stamp', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9), 2)
        self.create_subscription(LocalTrajectory, '/planner/local_trajectory', lambda m: (setattr(self, 'traj', m), setattr(self, 'traj_t', self.now())), 5)
        self.create_subscription(CollisionRisk, '/perception/collision_risk', lambda m: (setattr(self, 'risk', m), setattr(self, 'risk_t', self.now())), 5)
        self.create_subscription(VioStatus, raw.get('vio_status_topic', '/vio/status'), lambda m: (setattr(self, 'vio', m), setattr(self, 'vio_t', self.now())), 5)
        self.create_subscription(PoseStamped, '/mission/goal', self.on_goal, 5)
        self.plan = None; self.plan_t = -1e9
        self.create_subscription(PlanStatus, '/navigation/plan_status', lambda m: (setattr(self, 'plan', m), setattr(self, 'plan_t', self.now())), 5)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_rviz_goal, 5)           # RViz "2D Goal Pose" tool
        for name, attr in (('start', None), ('abort', 'abort'), ('emergency', 'emergency'), ('reset', 'reset')):
            self.create_service(Trigger, '/mission/' + name, lambda req, resp, n=name, a=attr: self.on_trigger(n, a, resp))
        self.p_state = self.create_publisher(MissionState, '/mission/state', 5); self.p_cmd = self.create_publisher(FlightCommand, '/mission/flight_command', 5)
        self.p_goal = self.create_publisher(PoseStamped, '/navigation/goal', 5)
        self.create_timer(1.0 / raw['rate_hz'], self.tick)
        self.get_logger().info('mission manager: require_vio=%s (localization source: %s), takeoff %.1f m, start request required: %s' % (cfg.require_vio, 'vio' if cfg.require_vio else 'PX4 EKF2 (bring-up, NOT GPS-denied VIO)', cfg.takeoff_altitude_m, cfg.hold_arm_until_start))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_goal(self, m):
        self.goal = m; self.goal_sent = -1e9; self.new_goal = True; self.goal_t = self.now(); self.get_logger().info('goal set (%.2f, %.2f, %.2f)' % (m.pose.position.x, m.pose.position.y, m.pose.position.z))

    def on_rviz_goal(self, m):
        """RViz 2D Goal Pose carries x, y and yaw only (z = 0): the flight height is forced to goal_altitude_m. Only map-frame goals are accepted. With autostart_on_goal the goal also
        requests the mission start (pre-arm checks, arming and takeoff still gate everything in the FSM)."""
        if m.header.frame_id not in ('map', ''):
            self.get_logger().warn('goal ignored: frame %r, expected map' % m.header.frame_id); return
        g = PoseStamped(); g.header.frame_id = 'map'; g.pose = m.pose; g.pose.position.z = float(self.raw.get('goal_altitude_m', 1.0))
        self.on_goal(g)
        if self.raw.get('autostart_on_goal', False) or self.get_parameter('autostart_on_goal').value:
            self.want_start = True; self.start_t = self.now()
            if self.fsm.state == F.DISARM: self.reset = True                      # previous flight finished: a new goal begins a new mission

    def on_trigger(self, name, attr, resp):
        if name == 'start':
            self.start_t = self.now(); resp.success = True; resp.message = 'start requested; valid for %.0f s' % self.cfg.start_request_ttl_s
        else:
            setattr(self, attr, True); resp.success = True; resp.message = name + ' requested'
        if name == 'start': self.get_logger().info('operator: start')
        else: self.get_logger().warn('operator: %s' % name)
        return resp

    def cam_state(self, c, now):
        m = self.cam[c]
        return 'MISSING' if m is None or now - self.cam_t[c] > self.raw['camera_health_stale_s'] else m.state_name

    def inputs(self, now):
        c = self.cfg; b = self.bridge; fresh_b = b is not None and now - self.bridge_t < 1.0
        if c.require_vio:
            v = self.vio; loc = bool(v is not None and now - self.vio_t < self.raw['vio_status_stale_s'] and v.pose_usable)
        else:
            loc = bool(fresh_b and b.local_position_valid and b.frame_aligned)
        i = F.Inputs(now=now, bridge_ok=bool(fresh_b and b.px4_connected), armed=bool(fresh_b and b.armed), landed=bool(b.landed) if fresh_b else True, offboard=bool(fresh_b and b.offboard_active),
                     failsafe=bool(fresh_b and b.failsafe), px4_preflight_ok=bool(fresh_b and b.pre_flight_checks_pass), loc_ok=loc,
                     front_cam=self.cam_state('front_camera', now), rear_cam=self.cam_state('rear_camera', now), map_fresh=(now - self.grid_stamp) < self.raw['map_max_age_s'],
                     takeoff_done=bool(fresh_b and b.takeoff_done), battery_remaining=float(b.battery_remaining) if fresh_b else -1.0)
        if self.traj is not None and now - self.traj_t < 1.0:
            i.traj_status = int(self.traj.status); i.speed_cap_reasons = self.traj.speed_cap_reasons
        if self.risk is not None and now - self.risk_t < 1.0: i.collision_level = int(self.risk.level)
        if self.start_t is not None and now - self.start_t < c.start_request_ttl_s: i.start_requested = True
        i.abort, i.emergency, i.reset, i.new_goal = self.abort, self.emergency, self.reset, self.new_goal
        self.abort = self.emergency = self.reset = self.new_goal = False
        if self.fsm.state in (F.NAV, F.AVOID, F.COLLISION, F.GLASS):
            if self.goal is not None:      # the local planner reaches the END OF THE PATH; that is the goal only when the global plan is OK (a PARTIAL plan ends at an approach point)
                i.goal_reached = (i.traj_status == 7 and self.plan is not None and now - self.plan_t < 3.0 and self.plan.result == PlanStatus.OK
                                  and self.goal_sent > self.goal_t - 1e-6 and now - self.goal_sent > 1.5)      # only after THIS goal was forwarded to the planner and it had a moment: the previous goal's 'reached' must not count
            else: i.goal_reached = now - self.nav_t0 >= self.get_parameter('hover_seconds').value
        return i

    nav_t0 = 0.0; want_start = False; new_goal = False; goal_t = -1e9

    def tick(self):
        now = self.now(); i = self.inputs(now); prev = self.fsm.state; tr = self.fsm.step(i)
        if tr:
            msg = '%s -> %s  [%s]' % (tr.src, tr.dst, tr.event)
            if tr.dst in (F.VIO_FAIL, F.CAM_FAIL, F.OFFBOARD_LOSS, F.EMERGENCY, F.COLLISION): self.get_logger().warn(msg)
            else: self.get_logger().info(msg)
            if tr.dst == F.NAV and prev == F.TAKEOFF: self.nav_t0 = now
            if tr.dst == F.PREFLIGHT: self.start_t = now if self.want_start else None
            if tr.dst == F.ARM: self.want_start = False
        # [2026-11-11] also in the hazard states: a goal set while GLASS_DETECTED / COLLISION_RISK / OBSTACLE_AVOIDANCE was never forwarded, and the OLD goal's 'reached' was then reported for it
        if self.fsm.state in (F.NAV, F.AVOID, F.COLLISION, F.GLASS) and self.goal is not None and now - self.goal_sent > 5.0 and not i.goal_reached:
            self.goal.header.stamp = self.get_clock().now().to_msg(); self.p_goal.publish(self.goal); self.goal_sent = now
        mode, arm, alt = self.fsm.command(i)
        fc = FlightCommand(); fc.header.stamp = self.get_clock().now().to_msg(); fc.mode = MODE[mode]; fc.arm = arm; fc.takeoff_altitude_m = float(alt); fc.reason = self.fsm.state; self.p_cmd.publish(fc)
        s = MissionState(); s.header.stamp = fc.header.stamp; s.state = self.fsm.state; s.previous_state = self.fsm.prev; s.last_event = self.fsm.last_event; s.reason = self.fsm.last_reason
        s.time_in_state_s = float(now - self.fsm.entered); s.transitions = self.fsm.n; s.airborne = bool(i.armed and not i.landed)
        s.localization_source = 'vio' if self.cfg.require_vio else 'px4_ekf2_bringup'; s.localization_ok = i.loc_ok; s.front_camera = i.front_cam; s.rear_camera = i.rear_cam; s.map_fresh = i.map_fresh
        s.planner_status = TRAJ.get(i.traj_status, 'none'); s.speed_cap_reasons = i.speed_cap_reasons; s.command_mode = fc.mode
        s.blocking = self.fsm.blocking(i) if self.fsm.state in (F.PREFLIGHT, F.ARM, F.MAP_INIT, F.VIO_INIT, F.SENSOR_INIT) else ''
        self.p_state.publish(s)


def main():
    rclpy.init(); n = MissionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
