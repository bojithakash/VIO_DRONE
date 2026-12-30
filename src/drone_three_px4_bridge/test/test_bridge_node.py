"""bridge_node over real ROS topics with a FAKE PX4 (publishes vehicle_status / local_position / land_detected, records what the bridge sends)."""
import math, os, time
import numpy as np, pytest, rclpy
from geometry_msgs.msg import Point, TransformStamped, Vector3
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from tf2_ros import TransformBroadcaster

from conftest import CONFIG
from drone_three_interfaces.msg import FlightCommand, LocalTrajectory, Px4BridgeStatus
from drone_three_px4_bridge.bridge_node import BridgeNode


class FakePx4:
    def __init__(self):
        rclpy.init(); os.environ['DRONE_THREE_CONFIG_DIR'] = CONFIG
        self.n = BridgeNode(); self.h = Node('fake_px4'); self.ex = SingleThreadedExecutor(); self.ex.add_node(self.n); self.ex.add_node(self.h)
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.ps = self.h.create_publisher(VehicleStatus, '/fmu/out/vehicle_status_v1', q); self.pl = self.h.create_publisher(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', q)
        self.pd = self.h.create_publisher(VehicleLandDetected, '/fmu/out/vehicle_land_detected', q)
        self.pc = self.h.create_publisher(FlightCommand, '/mission/flight_command', 5); self.pt = self.h.create_publisher(LocalTrajectory, '/planner/local_trajectory', 5)
        self.cmds, self.sps, self.modes, self.status = [], [], [], []
        self.h.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', self.cmds.append, 10); self.h.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', self.sps.append, 10)
        self.h.create_subscription(OffboardControlMode, '/fmu/in/offboard_control_mode', self.modes.append, 10); self.h.create_subscription(Px4BridgeStatus, '/px4_bridge/status', self.status.append, 10)
        self.tf = TransformBroadcaster(self.h); self.tfpos = (-8.0, -1.0, 0.17)
        self.status_every = 1; self.armed = False; self.nav = 2; self.landed = True; self.pos = [0.0, 0.0, 0.0]; self.vel = [0.0, 0.0, 0.0]; self.valid = True; self.preflight = True; self.publish = True

    def set_tf(self, x, y, z):
        self.tfpos = (x, y, z)

    def px4(self):
        t = TransformStamped(); t.header.frame_id, t.child_frame_id = 'map', 'base_link'; t.header.stamp = self.h.get_clock().now().to_msg()
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = self.tfpos; t.transform.rotation.w = 1.0; self.tf.sendTransform(t)
        if not self.publish: return
        self.k = getattr(self, 'k', 0) + 1
        if self.status_every > 1 and self.k % self.status_every: return self._rest()
        s = VehicleStatus(); s.arming_state = 2 if self.armed else 1; s.nav_state = self.nav; s.pre_flight_checks_pass = self.preflight; self.ps.publish(s)
        self._rest()

    def _rest(self):
        l = VehicleLocalPosition(); l.xy_valid = l.z_valid = l.v_xy_valid = l.v_z_valid = l.heading_good_for_control = self.valid
        l.x, l.y, l.z = self.pos; l.vx, l.vy, l.vz = self.vel; l.heading = math.pi / 2; self.pl.publish(l)
        d = VehicleLandDetected(); d.landed = self.landed; self.pd.publish(d)

    def command(self, mode, arm=False, alt=1.5, reason='t'):
        m = FlightCommand(); m.mode = mode; m.arm = arm; m.takeoff_altitude_m = alt; m.reason = reason; self.pc.publish(m)

    def run(self, secs, cmd=None):
        t0 = time.time()
        while time.time() - t0 < secs:
            self.px4()
            if cmd: self.command(*cmd)
            t1 = time.time()
            while time.time() - t1 < 0.05: self.ex.spin_once(timeout_sec=0.01)

    def close(self):
        self.n.destroy_node(); self.h.destroy_node(); rclpy.shutdown()


@pytest.fixture
def px():
    r = FakePx4(); yield r; r.close()


def cmd_names(px): return [(c.command, c.param1, c.param2) for c in px.cmds]


def test_heartbeat_runs_from_the_start_and_alignment_is_fitted_on_the_ground(px):
    px.run(2.0)
    assert len(px.modes) > 20 and px.modes[-1].position and px.modes[-1].velocity and px.modes[-1].acceleration
    assert px.status[-1].px4_connected and px.status[-1].frame_aligned and px.status[-1].frame_residual_m < 0.01 and px.status[-1].bridge_mode == 'IDLE'


def test_arm_sequence_engages_offboard_first_then_arms_and_never_before_one_second_of_heartbeat(px):
    px.run(0.5, cmd=(FlightCommand.IDLE, True)); assert not px.cmds
    px.run(1.5, cmd=(FlightCommand.IDLE, True)); assert (176, 1.0, 6.0) in cmd_names(px) and not any(c[0] == 400 for c in cmd_names(px)), 'offboard first'
    px.nav = 14; px.run(1.5, cmd=(FlightCommand.IDLE, True)); assert (400, 1.0, 0.0) in cmd_names(px)
    assert all(c.from_external and c.target_system == 1 for c in px.cmds)


def test_arm_refused_when_px4_checks_fail_and_status_says_why(px):
    px.preflight = False; px.nav = 14; px.run(2.5, cmd=(FlightCommand.IDLE, True))
    assert not any(c.command == 400 for c in px.cmds) and 'refused' in px.status[-1].last_command_result and 'pre-flight' in px.status[-1].last_command_result


def test_takeoff_ramp_is_published_in_ned_with_climb_rate_and_fixed_xy(px):
    px.run(1.0)                                                                      # on the ground: the bridge fits the map<->PX4 alignment
    px.armed = True; px.landed = False; px.nav = 14; px.pos = [0.0, 0.0, -0.01]
    px.run(0.5, cmd=(FlightCommand.IDLE, True)); px.sps.clear(); px.run(1.0, cmd=(FlightCommand.TAKEOFF, True, 1.5))
    s = px.sps[-1]
    assert abs(s.position[0]) < 1e-6 and abs(s.position[1]) < 1e-6 and s.position[2] < -0.01, 'NED: up is negative z'
    assert s.velocity[2] < 0 and abs(s.velocity[2] + 0.6) < 1e-6 and math.isfinite(s.yaw) and abs(s.yaw - math.pi / 2) < 1e-3, 'holds heading (east = 90 deg NED)'


def test_follow_converts_enu_trajectory_to_ned(px):
    px.run(1.0)                                                                      # ground: alignment fitted from the TF pose (-8,-1,0.17, yaw 0) and PX4 (0,0,0, heading 90 deg)
    px.armed = True; px.landed = False; px.nav = 14; px.pos = [0.0, 0.0, -1.5]; px.set_tf(-8.0, -1.0, 1.67); px.run(0.5, cmd=(FlightCommand.IDLE, True))
    t = LocalTrajectory(); t.header.stamp = px.n.get_clock().now().to_msg(); t.dt = 0.08; t.status = 0
    for k in range(26):
        t.positions.append(Point(x=-8.0 + 0.05 * k, y=-1.0, z=1.67)); t.velocities.append(Vector3(x=0.5, y=0.0, z=0.0)); t.yaws.append(0.0)
        if k < 25: t.accelerations.append(Vector3())
    def go():
        t.header.stamp = px.n.get_clock().now().to_msg(); px.pt.publish(t)
    t0 = time.time()
    while time.time() - t0 < 1.0:
        go(); px.px4(); px.command(FlightCommand.FOLLOW, True); [px.ex.spin_once(timeout_sec=0.01) for _ in range(4)]
    s = px.sps[-1]
    assert s.velocity[1] > 0.4 and abs(s.velocity[0]) < 1e-3, 'ENU +x (east) is NED east = y'
    assert abs(s.position[2] + 1.5) < 0.1, 'height 1.67 above map = 1.5 m above the take-off point, down is negative'


def test_command_stream_loss_in_flight_holds_and_is_reported(px):
    px.armed = True; px.landed = False; px.nav = 14
    px.run(1.0, cmd=(FlightCommand.IDLE, True)); px.run(0.5, cmd=(FlightCommand.HOLD, True))
    px.run(2.0)                                                                       # no commands for 2 s (> command_stale_s)
    assert 'command stream lost' in px.status[-1].watchdog and px.status[-1].bridge_mode == 'HOLD' and px.modes[-1].position, 'heartbeat keeps running'
    px.run(1.0, cmd=(FlightCommand.HOLD, True)); assert px.status[-1].watchdog == ''


def test_px4_telemetry_loss_is_reported_and_heartbeat_continues(px):
    px.run(1.0); px.publish = False; px.run(1.5)
    assert len(px.modes) > 30 and not px.status[-1].px4_connected


def test_inconsistent_map_and_px4_positions_hold_the_vehicle_instead_of_following(px):
    px.run(1.0); px.armed = True; px.landed = False; px.nav = 14; px.pos = [0.0, 0.0, -1.5]                 # PX4 says 1.5 m up, the map pose (TF) still says on the ground
    px.run(1.0, cmd=(FlightCommand.FOLLOW, True))
    st = px.status[-1]
    assert 'frames disagree' in st.watchdog and st.bridge_mode == 'HOLD' and st.frame_residual_m > 1.0


def test_vehicle_status_at_2hz_does_not_make_px4_look_disconnected(px):
    """Measured on PX4 v1.17 SITL: vehicle_status every 0.504 s, local position every 0.02 s. A 0.5 s staleness limit flickered 'disconnected' (false OFFBOARD_LOSS in SITL)."""
    px.status_every = 10                                   # fake px4() runs every ~50 ms: status every ~0.5 s, local position every call
    px.run(1.0); seen = []
    t0 = time.time()
    while time.time() - t0 < 4.0:
        px.run(0.1); seen.append(px.status[-1].px4_connected)
    assert all(seen), 'px4_connected flickered: %s' % seen


def test_no_trajectory_setpoints_while_px4_flies_its_own_auto_land(px):
    """Regression (SITL): a hold setpoint on /fmu/in/trajectory_setpoint overwrote AUTO_LAND's descent setpoint in uORB, so PX4's land detector never saw a
    steady commanded descent and never confirmed the landing (no auto-disarm). Setpoints are only published while PX4 is in OFFBOARD (or disarmed, for the engage handshake)."""
    px.run(1.0, cmd=(FlightCommand.IDLE, False)); assert px.sps, 'disarmed on the ground: streams (needed before OFFBOARD can be engaged)'
    px.armed = True; px.landed = False; px.nav = 14; px.run(1.0, cmd=(FlightCommand.HOLD, True)); assert px.sps, 'OFFBOARD: streams'
    px.nav = 18; px.run(0.3, cmd=(FlightCommand.LAND, True)); px.sps.clear(); n_mode = len(px.modes)
    px.run(1.5, cmd=(FlightCommand.LAND, True))
    assert px.sps == [], 'AUTO_LAND: no trajectory setpoints'
    assert len(px.modes) > n_mode + 10, 'the offboard heartbeat continues'
