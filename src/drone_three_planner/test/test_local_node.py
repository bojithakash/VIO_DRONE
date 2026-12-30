"""local_planner node closed loop over real ROS topics: a rig plays the vehicle (first-order lag on the commanded acceleration) and publishes TF."""
import os, time
import numpy as np, pytest, rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster

from conftest import CONFIG
from drone_three_interfaces.msg import CameraHealth, DynamicObject, DynamicObjectArray, GlassDetection, GlassDetectionArray, LocalTrajectory, VoxelGrid
from drone_three_planner.local_node import LocalNode


class Rig:
    def __init__(self, p0=(2.0, 6.0, 1.5)):
        rclpy.init(); os.environ['DRONE_THREE_CONFIG_DIR'] = CONFIG
        self.n = LocalNode(); self.h = Node('rig')
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.n); self.ex.add_node(self.h)
        self.tf = TransformBroadcaster(self.h)
        self.pg = self.h.create_publisher(VoxelGrid, '/mapping/voxel_grid', 2)
        self.pp = self.h.create_publisher(Path, '/navigation/global_path', 2)
        self.pglass = self.h.create_publisher(GlassDetectionArray, '/perception/glass_detections', 2)
        self.pvio = self.h.create_publisher(Float32, '/vio/tracking_quality', 2)
        lat = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=1)
        self.ph = {c: self.h.create_publisher(CameraHealth, '/%s/health' % c, lat) for c in ('front_camera', 'rear_camera')}
        self.traj = []; self.h.create_subscription(LocalTrajectory, '/planner/local_trajectory', self.traj.append, 5)
        self.p = np.array(p0, float); self.v = np.zeros(3); self.a = np.zeros(3); self.st = np.ones((120, 120, 40), np.uint8); self.log = []
        self.last_cmd = np.zeros(3); self.t_last = time.time(); self.yaw = 0.0

    def grid(self):
        m = VoxelGrid(); m.header.stamp = self.h.get_clock().now().to_msg(); m.header.frame_id = 'map'; m.resolution = 0.1; m.origin_m = [0.0, 0.0, 0.0]
        m.nx, m.ny, m.nz = self.st.shape; m.data = self.st.reshape(-1).tobytes(); self.pg.publish(m)

    def path(self, wps):
        m = Path(); m.header.frame_id = 'map'; m.header.stamp = self.h.get_clock().now().to_msg()
        for w in wps:
            ps = PoseStamped(); ps.header.frame_id = 'map'; ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = w; ps.pose.orientation.w = 1.0; m.poses.append(ps)
        self.pp.publish(m)

    def cams(self, front='OK', rear='OK'):
        for c, s in (('front_camera', front), ('rear_camera', rear)):
            h = CameraHealth(); h.camera_name = c; h.state_name = s; self.ph[c].publish(h)

    def step(self, dt=None):
        now = time.time(); dt = min(now - self.t_last, 0.1) if dt is None else dt; self.t_last = now          # integrate with the REAL elapsed time (the node differences TF stamps)
        if dt <= 0: return
        if self.traj and self.traj[-1].status in (0, 1, 6, 7, 8) and len(self.traj[-1].accelerations):
            self.last_cmd = np.array([self.traj[-1].accelerations[0].x, self.traj[-1].accelerations[0].y, self.traj[-1].accelerations[0].z])
        elif self.traj and len(self.traj[-1].accelerations) == 0:
            self.last_cmd = np.zeros(3)
        if self.traj and self.traj[-1].status == 7 and len(self.traj[-1].positions):                          # position hold: the autopilot's position loop pulls onto the setpoint
            q = self.traj[-1].positions[0]; self.last_cmd = 4.0 * (np.array([q.x, q.y, q.z]) - self.p) - 3.0 * self.v
        self.a += (self.last_cmd - self.a) * min(dt / 0.12, 1.0); self.v += self.a * dt; self.p += self.v * dt
        t = TransformStamped(); t.header.stamp = self.h.get_clock().now().to_msg(); t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        if self.traj and self.traj[-1].status in (0, 1, 6, 7, 8) and len(self.traj[-1].yaws) > 3:           # the vehicle follows the planned heading (rate limited), like the autopilot does
            e = (self.traj[-1].yaws[3] - self.yaw + np.pi) % (2 * np.pi) - np.pi; self.yaw += float(np.clip(e, -2.5 * dt, 2.5 * dt))
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(x) for x in self.p)
        t.transform.rotation.z, t.transform.rotation.w = float(np.sin(self.yaw / 2)), float(np.cos(self.yaw / 2))
        self.tf.sendTransform(t); self.log.append((self.p.copy(), self.v.copy()))

    def run(self, secs, regrid=True):
        t0 = time.time(); g = 0.0
        while time.time() - t0 < secs:
            self.step()
            t1 = time.time()
            while time.time() - t1 < 0.02: self.ex.spin_once(timeout_sec=0.002)          # drain: TF (50 Hz) + timers + grids
            if regrid and time.time() - g > 0.5: self.grid(); self.cams('OK', 'OK') if not hasattr(self, '_cams') else self.cams(*self._cams); g = time.time()

    def close(self):
        self.n.destroy_node(); self.h.destroy_node(); rclpy.shutdown()


@pytest.fixture
def rig():
    r = Rig(); yield r; r.close()


def test_status_codes_without_inputs_then_flight_and_stop_before_wall(rig):
    rig.run(1.0, regrid=False)
    assert rig.traj and rig.traj[-1].status in (LocalTrajectory.NO_MAP, LocalTrajectory.NO_STATE)
    rig.grid(); rig.cams(); rig.run(1.0, regrid=False)
    assert rig.traj[-1].status == LocalTrajectory.NO_REFERENCE, 'no global path: brake'
    rig.st[80:83, :, :] = 2                                           # wall at x = 8.0
    rig.path([(2.0, 6.0, 1.5), (11.0, 6.0, 1.5)])                    # reference through the wall
    rig.run(16.0)                                                    # measured: the creep-in to the standoff takes ~12 s (cap 0.5 m/s near the wall); 9 s was too short
    x = np.array([l[0][0] for l in rig.log]); sp = np.linalg.norm(np.array([l[1] for l in rig.log]), axis=1)
    assert x.max() < 8.0 - 0.387, 'never reaches the wall'
    assert sp.max() > 1.2 and sp.max() <= 3.0 + 0.1, 'moves, within the governor cap (3.0 m/s, config v_max)'
    tail = np.array([l[0] for l in rig.log[-100:]]); assert np.ptp(tail[:, 0]) < 0.3 and sp[-100:].mean() < 0.5 and tail[-1, 0] > 5.5 and tail[:, 0].max() < 8.0 - 0.387 - 0.5, 'holds in front of the wall without wandering (TF-latency loop)'
    ok = [m for m in rig.traj if m.status == LocalTrajectory.OK]
    assert ok and len(ok[-1].positions) == 26 and len(ok[-1].accelerations) == 25 and len(ok[-1].yaws) == 26 and ok[-1].compute_ms > 0


def test_governor_reacts_to_glass_cameras_and_vio_and_stale_map(rig):
    rig.grid(); rig.cams(); rig.path([(2.0, 6.0, 1.5), (11.0, 6.0, 1.5)]); rig.run(4.0)
    assert rig.traj[-1].speed_cap > 1.0
    g = GlassDetectionArray(); g.header.stamp = rig.h.get_clock().now().to_msg(); d = GlassDetection(); d.center.x, d.center.y, d.center.z = float(rig.p[0] + 2.0), 6.0, 1.5; d.prohibited = True; g.detections = [d]
    rig.pglass.publish(g); rig.run(0.6)
    assert 'glass_suspected' in rig.traj[-1].speed_cap_reasons and rig.traj[-1].speed_cap <= 0.8 + 1e-6
    rig._cams = ('LOST', 'OK'); rig.run(1.5)
    assert rig.traj[-1].speed_cap == 0.0 and 'front_camera_lost' in rig.traj[-1].speed_cap_reasons
    assert rig.traj[-1].status in (LocalTrajectory.SENSOR_STOP, LocalTrajectory.GOAL_REACHED)
    sp = np.linalg.norm(np.array([l[1] for l in rig.log[-25:]]), axis=1); assert sp[-1] < 0.5, 'brakes to a stop when the primary camera is lost'
    rig._cams = ('OK', 'OK'); m = Float32(); m.data = 0.1
    for _ in range(30): rig.pvio.publish(m); rig.run(0.1)
    assert 'vio_lost' in rig.traj[-1].speed_cap_reasons
    for _ in range(40): rig.run(0.1, regrid=False)
    assert rig.traj[-1].status == LocalTrajectory.STALE_MAP, 'map not refreshed: brake and report'


def test_holds_position_on_the_goal_leaves_only_for_a_moving_object_and_returns(rig):
    """[USER 2026-11-13] at the goal: stop and hold position ON the goal pose; move away only when a moving object comes close; then go back to the goal."""
    goal = np.array([5.0, 6.0, 1.0]); pd = rig.h.create_publisher(DynamicObjectArray, '/perception/dynamic_objects', 5)
    rig.grid(); rig.cams(); rig.path([(2.0, 6.0, 1.0), tuple(goal)]); rig.run(14.0)
    m = rig.traj[-1]
    assert m.status == LocalTrajectory.GOAL_REACHED and 'hold_goal' in m.speed_cap_reasons, (m.status, m.reason)
    assert all(abs(q.x - goal[0]) < 1e-6 and abs(q.y - goal[1]) < 1e-6 for q in m.positions) and all(abs(q.x) + abs(q.y) + abs(q.z) < 1e-9 for q in m.velocities), 'the setpoint IS the goal, zero velocity'
    n0 = len(rig.log)
    for k in range(8):                                                # the global planner keeps re-planning from the hover point; a static (not moving) track stands next to the goal
        rig.path([tuple(rig.p + np.array([0.05 * (k % 3), -0.04, 0.0])), tuple(goal + np.array([0.1 * (k % 2), 0.0, 0.0]))])
        o = DynamicObject(); o.id = 7; o.state = 1; o.is_moving = False; o.center.x, o.center.y, o.center.z = 5.9, 6.0, 1.0; o.velocity.x = 0.5; o.radius = 0.4
        o.position_std = [0.05] * 3; o.velocity_std = [0.1] * 3; a = DynamicObjectArray(); a.objects = [o]; pd.publish(a); rig.run(0.5)
    P = np.array([l[0] for l in rig.log[n0:]])
    assert np.linalg.norm(P[:, :2] - goal[:2], axis=1).max() < 0.15, 'stays on the goal: re-plans and static tracks never move it (max %.2f m)' % np.linalg.norm(P[:, :2] - goal[:2], axis=1).max()
    assert rig.traj[-1].status == LocalTrajectory.GOAL_REACHED
    n1 = len(rig.log); t0 = time.time()
    while time.time() - t0 < 5.0:                                     # a person walks straight at the hovering vehicle (from +x at 1 m/s), through the goal and away
        x = 8.5 - 1.0 * (time.time() - t0)
        o = DynamicObject(); o.id = 9; o.state = 1; o.is_moving = True; o.center.x, o.center.y, o.center.z = x, 6.0, 1.0; o.velocity.x = -1.0; o.radius = 0.3
        o.position_std = [0.05] * 3; o.velocity_std = [0.1] * 3; a = DynamicObjectArray(); a.objects = [o]; pd.publish(a); rig.run(0.1)
        assert np.linalg.norm(rig.p[:2] - np.array([x, 6.0])) > 0.36 + 0.3, 'no contact with the walker'
    P = np.array([l[0] for l in rig.log[n1:]])
    assert np.linalg.norm(P[:, :2] - goal[:2], axis=1).max() > 0.5, 'it stepped away from the walker'
    assert any('evade' in t.speed_cap_reasons for t in rig.traj)
    rig.run(12.0)                                                     # walker gone (track stale): back to the goal, holding again
    tail = np.array([l[0] for l in rig.log[-50:]])
    assert np.linalg.norm(tail[:, :2] - goal[:2], axis=1).max() < 0.15, 'returned to the goal (%.2f m off)' % np.linalg.norm(tail[:, :2] - goal[:2], axis=1).max()
    assert rig.traj[-1].status == LocalTrajectory.GOAL_REACHED and 'hold_goal' in rig.traj[-1].speed_cap_reasons
