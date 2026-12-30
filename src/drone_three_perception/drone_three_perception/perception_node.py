"""Level 7 perception node: obstacle clusters from both cameras' scans, dynamic-object tracking, collision risk.

Inputs : /mapping/front_scan, /mapping/rear_scan (map-frame points + dynamic_evidence flag per integrated scan), TF map->base_link.
Outputs: /perception/obstacles, /perception/dynamic_objects, /perception/collision_risk, /perception/dynamic_markers (RViz),
         /perception/dynamic_predictions (PointCloud2 x,y,z,t,radius: predicted object centres for the planner).
Moving-object evidence = cluster of the scan with enough points that landed in confidently-free space (see LocalVoxelMap.free_violations)."""
import math
import os
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from drone_three_interfaces.msg import CollisionRisk, DynamicObject, DynamicObjectArray, Obstacle, ObstacleArray
from . import risk as RK
from .tracker import CONFIRMED, MultiObjectTracker, TrackerConfig, build_clusters, measurements_from_clusters


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        load = lambda n: yaml.safe_load(open(os.path.join(d, n)))
        p = load('perception.yaml')['perception']
        top = load('drone_three.yaml')
        if not top['feature_switches'].get('use_dynamic_obstacle_avoidance', True):
            self.get_logger().fatal('use_dynamic_obstacle_avoidance is false: perception_node refuses to idle silently; remove it from the launch instead')
            raise SystemExit(2)
        self.p = p
        g = load('mapping.yaml')['mapping']['ground']                  # same floor/band as the map (single source)
        self.ground_z = float(g['floor_z_m']) + float(g['band_m'])
        self.map_frame = p['map_frame']
        a = top['airframe']
        self.r_drone = a['motor_radius_from_center_m'] + a['propeller_diameter_m'] / 2.0       # footprint radius from config (0.387 m), never retyped
        self.tracker = MultiObjectTracker(TrackerConfig(**p['tracker']))
        self.rcfg = RK.RiskConfig(**p['risk'])
        self.ego = RK.EgoVelocity(**p['ego_velocity'])
        self.tf_buf = Buffer(); self.tf_listener = TransformListener(self.tf_buf, self)
        self.latest = {}          # camera -> (stamp_s, [clusters dicts])
        self.stats = dict(scans=0, tf_skips=0, ms=[], lat_ms=[])
        self.last_stamp = 0.0
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=5)
        for cam, topic in p['scan_topics'].items():
            self.create_subscription(PointCloud2, topic, lambda m, c=cam: self._scan(c, m), qos)
        self.pub_obs = self.create_publisher(ObstacleArray, '/perception/obstacles', 5)
        self.pub_dyn = self.create_publisher(DynamicObjectArray, '/perception/dynamic_objects', 5)
        self.pub_risk = self.create_publisher(CollisionRisk, '/perception/collision_risk', 5)
        self.pub_mark = self.create_publisher(MarkerArray, '/perception/dynamic_markers', 2)
        self.pub_pred = self.create_publisher(PointCloud2, '/perception/dynamic_predictions', 2)
        self.create_timer(1.0 / p['publish']['hz'], self._publish)
        self.get_logger().info('perception: footprint radius %.3f m, scans %s' % (self.r_drone, p['scan_topics']))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _plausible(self, t):
        """[2026-11-19 tunnel_50m] Phantom tracks: a long uniform wall at grazing depth produced a 'moving object' centred 0.5-1.7 m BELOW the floor with 1 m position
        uncertainty; the local planner dodged it and the speed governor reported collision risk, so the drone crawled. A person cannot be underground or in the ceiling,
        and a real track is localised to a few decimetres. Limits in config/perception.yaml `plausibility`."""
        q = self.p.get('plausibility')
        if not q:
            return True
        z = float(t.pos[2])
        return q['min_center_z_m'] <= z <= q['max_center_z_m'] and float(max(t.pos_std())) <= q['max_pos_std_m']

    def _scan(self, cam, msg):
        t0 = time.perf_counter()
        stamp = Time.from_msg(msg.header.stamp); ts = stamp.nanoseconds * 1e-9
        if ts < self.last_stamp - 1.0:
            return
        try:
            tb = self.tf_buf.lookup_transform(self.map_frame, 'base_link', stamp, rclpy.duration.Duration(seconds=0.05))
        except TransformException:
            self.stats['tf_skips'] += 1
            return
        base = np.array([tb.transform.translation.x, tb.transform.translation.y, tb.transform.translation.z])
        self.ego.add(ts, base)
        arr = point_cloud2.read_points_numpy(msg, ['x', 'y', 'z', 'dynamic_evidence']) if msg.width * msg.height else np.zeros((0, 4), np.float32)
        clusters = build_clusters(arr, base, self.p['cluster'], self.ground_z)
        self.latest[cam] = (ts, clusters)
        meas = measurements_from_clusters(clusters, self.p['dynamic_candidate'])          # evidence clusters prove motion; any small cluster may start/update a track
        self.tracker.update(ts, meas)
        self.last_stamp = max(self.last_stamp, ts)
        self.stats['scans'] += 1
        self.stats['ms'].append((time.perf_counter() - t0) * 1e3); self.stats['ms'] = self.stats['ms'][-300:]
        self.stats['lat_ms'].append((self.now() - ts) * 1e3); self.stats['lat_ms'] = self.stats['lat_ms'][-300:]

    def _publish(self):
        tnow = self.last_stamp
        if self.stats['scans'] == 0:
            return
        hdr_stamp = Time(nanoseconds=int(tnow * 1e9)).to_msg()
        tracks = [t for t in self.tracker.tracks if t.ev_hits >= 1 and self._plausible(t)]          # tracks that never showed motion evidence (static clutter) are internal only
        conf = [t for t in tracks if t.state == CONFIRMED and tnow - t.t_evidence <= self.tracker.cfg.evidence_timeout_s]
        dyn = DynamicObjectArray(); dyn.header.stamp, dyn.header.frame_id = hdr_stamp, self.map_frame
        for t in tracks:
            o = DynamicObject()
            o.id, o.state = t.id, int(t.state)
            o.center = Point(x=float(t.pos[0]), y=float(t.pos[1]), z=float(t.pos[2]))
            o.velocity.x, o.velocity.y, o.velocity.z = (float(v) for v in t.vel)
            o.position_std, o.velocity_std = [float(v) for v in t.pos_std()], [float(v) for v in t.vel_std()]
            o.speed, o.radius, o.hits = t.speed, float(t.radius), int(t.hits)
            o.age_s, o.time_since_seen_s = float(tnow - t.t_first), float(max(tnow - t.t_last, 0.0))
            o.confidence, o.is_moving = self.tracker.confidence(t, tnow), bool(self.tracker.is_moving(t))
            dyn.objects.append(o)
        self.pub_dyn.publish(dyn)

        obs = ObstacleArray(); obs.header = dyn.header
        moving = [t for t in conf if self.tracker.is_moving(t)]
        for cam, (ts, cl) in self.latest.items():
            if tnow - ts > self.p['publish']['obstacle_fresh_s']:
                continue
            for k in cl:
                o = Obstacle()
                o.center = Point(x=float(k['center'][0]), y=float(k['center'][1]), z=float(k['center'][2]))
                o.size.x, o.size.y, o.size.z = (float(v) for v in k['size'])
                o.range_m, o.camera, o.num_points = float(k['range']), cam, int(k['n'])
                for t in moving:
                    if np.linalg.norm(t.pos - k['center']) <= t.radius + 0.3 and float(k['size'].max()) <= self.p['dynamic_candidate']['max_extent_m']:
                        o.is_dynamic, o.track_id = True, int(t.id)
                        o.velocity.x, o.velocity.y, o.velocity.z = (float(v) for v in t.vel)
                        break
                obs.obstacles.append(o)
        self.pub_obs.publish(obs)

        ev, ev_ok = self.ego.estimate()
        base = self.ego.buf[-1][1] if self.ego.buf else np.zeros(3)
        objs = [dict(id=t.id, pos=t.pos, vel=t.vel, pos_std=t.pos_std(), vel_std=t.vel_std(), radius=t.radius) for t in conf]
        r = RK.assess(base, ev, ev_ok, objs, self.r_drone, self.rcfg)
        m = CollisionRisk(); m.header = dyn.header
        m.level, m.probability = int(r['level']), float(r['probability'])
        m.time_to_collision_s = float(r['ttc']); m.min_separation_m = float(r['min_sep'] if math.isfinite(r['min_sep']) else 1e3)
        m.time_of_min_separation_s, m.object_id = float(r['t_min']), int(r['id'])
        if r['obj_at'] is not None:
            m.object_at_closest = Point(x=float(r['obj_at'][0]), y=float(r['obj_at'][1]), z=float(r['obj_at'][2]))
            m.drone_at_closest = Point(x=float(r['ego_at'][0]), y=float(r['ego_at'][1]), z=float(r['ego_at'][2]))
        m.ego_velocity_valid, m.objects_considered, m.reason = bool(ev_ok), int(r['n']), r['reason']
        self.pub_risk.publish(m)

        mk = MarkerArray()
        d = Marker(); d.action = Marker.DELETEALL; mk.markers.append(d)
        pred = []
        for t in conf:
            s = Marker(); s.header = dyn.header; s.ns, s.id, s.type = 'dyn_obj', t.id, Marker.SPHERE
            s.pose.position = Point(x=float(t.pos[0]), y=float(t.pos[1]), z=float(t.pos[2])); s.pose.orientation.w = 1.0
            s.scale.x = s.scale.y = s.scale.z = 2 * float(t.radius)
            s.color.r, s.color.g, s.color.b, s.color.a = (1.0, 0.2, 0.1, 0.6) if self.tracker.is_moving(t) else (0.9, 0.9, 0.1, 0.5)
            mk.markers.append(s)
            ln = Marker(); ln.header = dyn.header; ln.ns, ln.id, ln.type = 'dyn_pred', t.id, Marker.LINE_STRIP
            ln.scale.x = 0.04; ln.color.r, ln.color.g, ln.color.b, ln.color.a = 1.0, 0.5, 0.0, 0.9
            ln.pose.orientation.w = 1.0
            for tt in np.arange(0.0, self.rcfg.horizon_s + 1e-9, 0.5):
                q = t.pos + t.vel * tt
                ln.points.append(Point(x=float(q[0]), y=float(q[1]), z=float(q[2])))
                pred.append([q[0], q[1], q[2], tt, t.radius])
            mk.markers.append(ln)
        self.pub_mark.publish(mk)
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 't', 'radius'))]
        self.pub_pred.publish(point_cloud2.create_cloud(dyn.header, fields, np.array(pred, np.float32).reshape(-1, 5)))


def main():
    rclpy.init()
    try:
        n = PerceptionNode()
    except SystemExit:
        rclpy.shutdown(); raise
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.try_shutdown()
