"""mission_manager node over real topics with fake inputs: BOOT -> ... -> PRE_FLIGHT_CHECK, waits for /mission/start, then ARM and the arm command stream."""
import os, time
import pytest, rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from conftest import CONFIG
from drone_three_interfaces.msg import CameraHealth, FlightCommand, MissionState, Px4BridgeStatus, VoxelGrid
from drone_three_mission_manager.node import MissionNode


@pytest.fixture
def rig():
    rclpy.init(); os.environ['DRONE_THREE_CONFIG_DIR'] = CONFIG
    n = MissionNode(); h = Node('rig'); ex = SingleThreadedExecutor(); ex.add_node(n); ex.add_node(h)
    lat = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
    r = type('R', (), {})(); r.n, r.h, r.ex = n, h, ex
    r.pb = h.create_publisher(Px4BridgeStatus, '/px4_bridge/status', 5); r.pg = h.create_publisher(VoxelGrid, '/mapping/voxel_grid', 2)
    r.pc = {c: h.create_publisher(CameraHealth, '/%s/health' % c, lat) for c in ('front_camera', 'rear_camera')}
    r.states, r.cmds = [], []; h.create_subscription(MissionState, '/mission/state', r.states.append, 10); h.create_subscription(FlightCommand, '/mission/flight_command', r.cmds.append, 10)
    r.start = h.create_client(Trigger, '/mission/start'); r.armed = False; r.offboard = False

    def pump(secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            b = Px4BridgeStatus(); b.px4_connected = True; b.armed = r.armed; b.landed = not r.armed; b.offboard_active = r.offboard; b.pre_flight_checks_pass = True
            b.local_position_valid = True; b.frame_aligned = True; b.battery_remaining = 0.9; r.pb.publish(b)
            g = VoxelGrid(); g.header.stamp = h.get_clock().now().to_msg(); r.pg.publish(g)
            for c, p in r.pc.items():
                m = CameraHealth(); m.camera_name = c; m.state = CameraHealth.OK; m.state_name = 'OK'; p.publish(m)
            t1 = time.time()
            while time.time() - t1 < 0.1: ex.spin_once(timeout_sec=0.02)
    r.pump = pump; yield r; n.destroy_node(); h.destroy_node(); rclpy.shutdown()


def test_walks_to_preflight_waits_for_start_then_arms_and_takes_off(rig):
    rig.pump(3.0)
    assert rig.states[-1].state == 'PRE_FLIGHT_CHECK' and rig.states[-1].localization_source == 'px4_ekf2_bringup' and rig.states[-1].blocking == ''
    assert rig.cmds[-1].mode == FlightCommand.IDLE and not rig.cmds[-1].arm, 'never arms without a start request'
    rig.pump(2.0); assert rig.states[-1].state == 'PRE_FLIGHT_CHECK'
    assert rig.start.wait_for_service(timeout_sec=2.0); rig.start.call_async(Trigger.Request()); rig.pump(1.0)
    assert rig.states[-1].state == 'ARM' and rig.cmds[-1].arm and rig.cmds[-1].mode == FlightCommand.IDLE
    rig.armed = rig.offboard = True; rig.pump(1.0)
    assert rig.states[-1].state == 'TAKEOFF' and rig.cmds[-1].mode == FlightCommand.TAKEOFF and abs(rig.cmds[-1].takeoff_altitude_m - 1.0) < 1e-6
    assert [s.state for s in rig.states][0] in ('BOOT', 'SENSOR_INITIALIZATION')


def test_silent_camera_driver_blocks_preflight(rig):
    rig.pump(3.0); assert rig.states[-1].state == 'PRE_FLIGHT_CHECK'
    rig.pc['front_camera'] = rig.h.create_publisher(CameraHealth, '/unused', 1)               # the front camera stops publishing health
    rig.pump(5.0)
    assert rig.states[-1].state == 'CAMERA_FAILURE' and rig.states[-1].front_camera == 'MISSING'


def test_rviz_goal_pose_is_flown_at_one_metre_and_requests_start(rig):
    from geometry_msgs.msg import PoseStamped
    from rclpy.parameter import Parameter
    got = []; rig.h.create_subscription(PoseStamped, '/navigation/goal', got.append, 5); pub = rig.h.create_publisher(PoseStamped, '/goal_pose', 5)
    rig.n.set_parameters([Parameter('autostart_on_goal', Parameter.Type.BOOL, True)])
    rig.pump(3.0); assert rig.states[-1].state == 'PRE_FLIGHT_CHECK', 'waits for a request'
    m = PoseStamped(); m.header.frame_id = 'odom'; m.pose.position.x = 5.0; m.pose.orientation.w = 1.0; pub.publish(m); rig.pump(0.5)
    assert rig.states[-1].state == 'PRE_FLIGHT_CHECK' and rig.n.goal is None, 'a goal in another frame is rejected'
    m.header.frame_id = 'map'; m.pose.position.y = 2.0; m.pose.position.z = 0.0; pub.publish(m); rig.pump(1.5)
    assert rig.n.goal is not None and abs(rig.n.goal.pose.position.z - 1.0) < 1e-9 and rig.n.goal.pose.position.x == 5.0
    assert rig.states[-1].state in ('ARM', 'TAKEOFF'), 'the goal requests the start'


def test_goal_after_a_finished_flight_starts_a_new_mission(rig):
    from geometry_msgs.msg import PoseStamped
    from rclpy.parameter import Parameter
    pub = rig.h.create_publisher(PoseStamped, '/goal_pose', 5); rig.n.set_parameters([Parameter('autostart_on_goal', Parameter.Type.BOOL, True)])
    rig.pump(3.0); m = PoseStamped(); m.header.frame_id = 'map'; m.pose.position.x = 3.0; m.pose.orientation.w = 1.0; pub.publish(m); rig.pump(1.0)
    rig.armed = rig.offboard = True; rig.pump(1.0); rig.n.fsm.state = 'DISARM'; rig.armed = rig.offboard = False; rig.pump(0.5)
    assert rig.states[-1].state == 'DISARM'
    m.pose.position.x = -3.0; pub.publish(m); rig.pump(4.0)
    assert rig.states[-1].state in ('ARM', 'TAKEOFF') and rig.n.goal.pose.position.x == -3.0, 'reset, re-checked, and started again by the goal'
