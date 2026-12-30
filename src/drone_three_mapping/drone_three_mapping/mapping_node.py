"""Level 5 mapping node: front + rear depth -> ONE bounded voxel map in the map frame.

Inputs  (per camera, names from config/<camera>.yaml): depth image, depth camera_info, CameraHealth. TF: map -> <depth_optical_frame> at the frame stamp.
Outputs: /mapping/front_points /mapping/rear_points /mapping/combined_points (map frame), /mapping/occupancy_3d (occupied voxel centres,
         intensity = log-odds), /mapping/map_status.
Safety rules implemented here: a frame is integrated only with the pose valid at ITS stamp (otherwise skipped and counted, never guessed);
frames from a camera whose health is not accepted are skipped; missing depth never clears or marks anything (stays UNKNOWN)."""
import os
import time

import numpy as np
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from drone_three_interfaces.msg import CameraHealth, DynamicObjectArray, MapStatus, VoxelGrid
from nav_msgs.msg import MapMetaData, OccupancyGrid
from . import cloud_ops as C
from . import grid2d
from .pipeline import CameraPipeline, depth_msg_to_array
from .global_map import GlobalVoxelStore
from .voxel_map import LocalVoxelMap, VoxelMapConfig


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class CamState:
    def __init__(self, name, cfg, pipeline):
        self.name, self.cfg, self.pipe = name, cfg, pipeline
        self.K = None
        self.health = ''
        self.last_stamp = -1e9
        self.scan = None            # (points_map, stamp_s) of the latest filtered scan
        self.n = dict(ok=0, health=0, tf=0, old=0)
        self.valid_fraction = float('nan')
        self.points_used = 0
        self.last_age = float('nan')
        self.last_ok_wall = None


class MappingNode(Node):
    def __init__(self):
        super().__init__('mapping_node')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        load = lambda n: yaml.safe_load(open(os.path.join(d, n)))
        m = load('mapping.yaml')['mapping']
        sw = load('drone_three.yaml')['feature_switches']
        af = load('drone_three.yaml')['airframe']
        bc = m['voxel_map'].get('body_clear', {})
        self.body_clear = (bool(bc.get('enabled', False)), af['motor_radius_from_center_m'] + af['propeller_diameter_m'] / 2.0, float(bc.get('half_height_m', 0.2)))
        if not sw.get('use_3d_mapping', True):
            self.get_logger().fatal('use_3d_mapping is false in drone_three.yaml: mapping_node refuses to run silently-disabled; remove it from the launch instead')
            raise SystemExit(2)
        self.m = m
        self.map_frame = m['map_frame']
        v = m['voxel_map']
        self.map = LocalVoxelMap(VoxelMapConfig(resolution=v['resolution_m'], size_m=tuple(v['window_size_m']), l_hit=v['l_hit'], l_miss=v['l_miss'],
                                                l_min=v['l_min'], l_max=v['l_max'], occupied_threshold=v['occupied_threshold'],
                                                free_threshold=v['free_threshold'], decay_time_constant_s=v['decay_time_constant_s'],
                                                ray_margin_m=v['ray_margin_m']))
        self.hyst = int(v['recenter_hysteresis_voxels'])
        pc = dict(m['per_camera'])
        pc.update(floor_z_m=m['ground']['floor_z_m'], band_m=m['ground']['band_m'])
        self.pc = pc
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.cams = {}
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        for cam, switch in (('front_camera', 'use_front_camera'), ('rear_camera', 'use_rear_camera')):
            c = load(cam + '.yaml')[cam]
            if not (sw.get(switch, True) and c.get('enabled', True) and c.get('mapping_enabled', True)):
                self.get_logger().warn('%s does NOT contribute to the map (switch/enabled/mapping_enabled is false) - the map covers only the other camera' % cam)
                continue
            st = CamState(cam, c, CameraPipeline(cam, pc, c.get('depth_scale_m_per_unit', 0.001)))
            self.cams[cam] = st
            self.create_subscription(Image, c['topics']['depth'], lambda msg, s=st: self._depth(s, msg), qos_profile_sensor_data)
            self.create_subscription(CameraInfo, c['topics']['depth_info'], lambda msg, s=st: self._info(s, msg), qos_profile_sensor_data)
            self.create_subscription(CameraHealth, c['topics']['health'], lambda msg, s=st: setattr(s, 'health', msg.state_name), latched)
        if not self.cams:
            self.get_logger().fatal('no camera enabled for mapping')
            raise SystemExit(2)
        self.pub = {'front_camera': self.create_publisher(PointCloud2, '/mapping/front_points', 2),
                    'rear_camera': self.create_publisher(PointCloud2, '/mapping/rear_points', 2)}
        # per-scan topics for perception: map-frame points + dynamic-evidence flag (1 = landed in confidently-free space), one message per integrated scan
        self.pub_scan = {'front_camera': self.create_publisher(PointCloud2, '/mapping/front_scan', 5),
                         'rear_camera': self.create_publisher(PointCloud2, '/mapping/rear_scan', 5)}
        self.glass_pts = np.zeros((0, 3))
        self.create_subscription(PointCloud2, '/perception/glass_prohibited', self._glass, latched)
        self.sonar_pts = np.zeros((0, 3))                      # [USER 2026-11-27] MB1242 sonar glass suspects: a second source of the SAME prohibited layer
        self.create_subscription(PointCloud2, '/perception/sonar_glass_prohibited', self._sonar_glass, latched)
        self.pub_comb = self.create_publisher(PointCloud2, '/mapping/combined_points', 2)
        self.pub_occ = self.create_publisher(PointCloud2, '/mapping/occupancy_3d', 2)
        self.pub_status = self.create_publisher(MapStatus, '/mapping/map_status', latched)
        p = m['publish']
        self.create_timer(1.0 / p['clouds_hz'], self._pub_clouds)
        self.create_timer(1.0 / p['occupancy_hz'], self._pub_occ)
        self.pub_grid = self.create_publisher(VoxelGrid, '/mapping/voxel_grid', 2)
        self.create_timer(1.0 / p.get('grid_hz', 2.0), self._pub_grid)
        self.create_timer(1.0 / p['status_hz'], self._pub_status)
        # [2026-11-10] the glass prohibited layer stays a SEPARATE safety layer: /map and /mapping/occupancy_3d are depth-only (clear, stable);
        # /mapping/voxel_grid (planners) still contains it, and /perception/glass_prohibited shows it on its own.
        self.glass_in_maps = bool(p.get('include_glass_in_maps', False))
        gcfg = m.get('global_map', {})
        self.gstore = None
        if gcfg.get('enabled', False):
            self.gstore = GlobalVoxelStore(tuple(gcfg['bounds_m']), v['resolution_m'], gcfg.get('dynamic_exclusion_m', 0.4))
            self.gcfg = gcfg; self.dyn = []; self.last_save = self.now()
            self.create_subscription(DynamicObjectArray, '/perception/dynamic_objects',
                                     lambda msg: setattr(self, 'dyn', [(o.center.x, o.center.y, o.center.z, o.radius) for o in msg.objects if o.state == 1 and o.is_moving]), 5)
            self.pub_gmap = self.create_publisher(PointCloud2, '/mapping/global_map_3d', latched)
            self.create_timer(1.0 / gcfg.get('merge_hz', 1.0), self._merge_global)
            self.create_timer(1.0 / gcfg.get('publish_hz', 0.5), self._pub_global)
            self.seed_window = bool(gcfg.get('seed_window', True))
            lp = os.path.join(os.path.abspath(os.path.expanduser(gcfg.get('save_dir', 'run/maps'))), 'global_map_3d_latest.npz')
            if gcfg.get('load_on_start', False) and not os.environ.get('DRONE_THREE_NO_MAP_MEMORY') and os.path.exists(lp):
                n = self.gstore.load(lp)
                self.get_logger().info('remembered map %s: %s' % (lp, ('%d known cells restored' % n) if n >= 0 else 'IGNORED (bounds/resolution differ)'))
            self.get_logger().info('global 3D map: bounds %s, %.0f MB, depth-only, moving tracks excluded' % (gcfg['bounds_m'], self.gstore.s.nbytes / 1e6))
        self.create_timer(1.0, self._decay)
        self.use_2d = bool(sw.get('use_2d_mapping', True))
        if self.use_2d:
            self.g2 = m['grid_2d']
            tl = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
            self.pub_map = self.create_publisher(OccupancyGrid, '/map', tl)
            self.pub_meta = self.create_publisher(MapMetaData, '/map_metadata', tl)
            self.create_timer(1.0 / self.g2['publish_hz'], self._pub_map)
        else:
            self.get_logger().warn('use_2d_mapping is false: /map and /map_metadata are NOT published (planners must not rely on them)')
        self.t_decay = self.now()
        self.ms = []
        self.get_logger().info('mapping: cameras %s, window %s m @ %.2f m, %d bytes' % (list(self.cams), v['window_size_m'], v['resolution_m'], self.map.memory_bytes))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _info(self, s, msg):
        s.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])     # fx fy cx cy of THIS camera's depth image

    def _depth(self, s, msg):
        stamp = Time.from_msg(msg.header.stamp)
        ts = stamp.nanoseconds * 1e-9
        if ts - s.last_stamp < 1.0 / self.pc['max_rate_hz'] - 1e-6:
            return
        if s.K is None:
            return
        if s.health not in self.pc['accept_health']:
            s.n['health'] += 1
            return
        age = self.now() - ts
        if age > self.pc['max_pose_age_s']:
            s.n['old'] += 1
            return
        frame = msg.header.frame_id or s.cfg['frames']['depth_optical']
        try:
            tf = self.tf_buf.lookup_transform(self.map_frame, frame, stamp, Duration(seconds=self.pc['tf_timeout_s']))
            tb = self.tf_buf.lookup_transform(self.map_frame, 'base_link', stamp, Duration(seconds=self.pc['tf_timeout_s']))
        except TransformException as e:
            s.n['tf'] += 1
            self.get_logger().warn('%s: no pose for frame stamp, frame skipped (%s)' % (s.name, str(e)[:120]), throttle_duration_sec=5.0)
            # TEMP-DEBUG (2026-12-04): which lookup fails, and what the buffer holds
            try:
                dbg = []
                for tgt in (frame, 'base_link'):
                    try:
                        lt = self.tf_buf.lookup_transform(self.map_frame, tgt, Time()).header.stamp
                        lt = lt.sec + lt.nanosec * 1e-9
                    except Exception as e2:
                        lt = 'ERR ' + str(e2)[:60]
                    try:
                        self.tf_buf.lookup_transform(self.map_frame, tgt, stamp)
                        ok = 'ok'
                    except Exception as e3:
                        ok = 'FAIL'
                    dbg.append('map->%s: at_stamp=%s latest=%s' % (tgt, ok, lt))
                self.get_logger().warn('TFDBG %s msg.frame_id=%r stamp=%.3f node_now=%.3f | %s | buffer frames: %s' % (
                    s.name, msg.header.frame_id, ts, self.now(), ' | '.join(dbg), ','.join(sorted(self.tf_buf.all_frames_as_string().split('\n')[0:1]))[:100]), throttle_duration_sec=5.0)
            except Exception as e4:
                self.get_logger().warn('TFDBG failed: %s' % e4, throttle_duration_sec=5.0)
            return
        t0 = time.perf_counter()
        try:
            arr, scale = depth_msg_to_array(msg.height, msg.width, msg.encoding, bytes(msg.data))
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        if scale is None:
            scale = float(s.cfg.get('depth_scale_m_per_unit', 0.001))
        R = quat_to_R(tf.transform.rotation)
        t = np.array([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z])
        r = s.pipe.process(arr, s.K, R, t, scale)
        base = tb.transform.translation
        if self.map.recenter((base.x, base.y, base.z), hysteresis_voxels=self.hyst) and len(self._prohibited_union()):
            self.map.set_prohibited(self._prohibited_union())     # window scrolled: re-apply the glass layer
        ev = self.map.free_violations(r['points_map'], self.m['voxel_map'].get('evidence_l_free', -0.8)) if len(r['points_map']) else np.zeros(0, bool)
        ev &= r['hit_mask'] if len(ev) else ev                      # ground points are never evidence
        self._pub_scan(s, r['points_map'], ev, msg.header.stamp)
        if len(r['points_map']):
            self.map.integrate(r['origin'], r['points_map'], r['hit_mask'])
        if self.body_clear[0]:
            self.map.clear_body((base.x, base.y, base.z), self.body_clear[1], self.body_clear[2])   # the vehicle's own volume is free (camera blind near field)
        s.scan = (r['points_map'], ts, msg.header.stamp)
        s.last_stamp, s.valid_fraction, s.points_used = ts, r['valid_fraction'], len(r['points_map'])
        s.n['ok'] += 1
        s.last_ok_wall = self.now()
        s.last_age = age
        self.ms.append((time.perf_counter() - t0) * 1e3)
        self.ms = self.ms[-200:]

    def _prohibited_union(self):
        return np.vstack([self.glass_pts, self.sonar_pts]) if len(self.sonar_pts) else self.glass_pts

    def _sonar_glass(self, msg):
        self.sonar_pts = np.asarray(point_cloud2.read_points_numpy(msg, ['x', 'y', 'z']), float).reshape(-1, 3) if msg.width * msg.height else np.zeros((0, 3))
        n = self.map.set_prohibited(self._prohibited_union())
        self.get_logger().info('sonar glass suspects: %d points -> %d voxels in window' % (len(self.sonar_pts), n), throttle_duration_sec=5.0)

    def _glass(self, msg):
        pts = np.asarray(point_cloud2.read_points_numpy(msg, ['x', 'y', 'z']), float).reshape(-1, 3) if msg.width * msg.height else np.zeros((0, 3))
        self.glass_pts = pts
        n = self.map.set_prohibited(self._prohibited_union())
        self.get_logger().info('glass prohibited layer: %d points -> %d voxels in window' % (len(pts), n), throttle_duration_sec=5.0)

    def _pub_map(self):
        g = self.g2
        try:
            tb = self.tf_buf.lookup_transform(self.map_frame, 'base_link', Time())
        except TransformException:
            return                                                   # no pose: do not publish a band at a guessed height
        zb = tb.transform.translation.z
        lo, hi = (zb - g['band_below_m'], zb + g['band_above_m']) if g['band_mode'] == 'relative' else (g['absolute_z_lo_m'], g['absolute_z_hi_m'])
        grid, org, res = grid2d.project(self.map, lo, hi, int(g['resolution_factor']), include_prohibited=self.glass_in_maps)
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), self.map_frame
        mi = msg.info
        mi.map_load_time, mi.resolution, mi.width, mi.height = msg.header.stamp, float(res), grid.shape[1], grid.shape[0]
        mi.origin.position.x, mi.origin.position.y, mi.origin.orientation.w = float(org[0]), float(org[1]), 1.0
        msg.data = grid.reshape(-1).tolist()
        self.pub_map.publish(msg)
        self.pub_meta.publish(mi)

    def _pub_scan(self, s, pts, ev, stamp):
        h = __import__('std_msgs.msg', fromlist=['Header']).Header()
        h.frame_id, h.stamp = self.map_frame, stamp
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'dynamic_evidence'))]
        data = np.hstack([pts, ev[:, None].astype(np.float64)]).astype(np.float32) if len(pts) else np.zeros((0, 4), np.float32)
        self.pub_scan[s.name].publish(point_cloud2.create_cloud(h, fields, data))

    def _decay(self):
        t = self.now()
        self.map.decay(t - self.t_decay)
        self.t_decay = t
        if self.gstore is not None and getattr(self, 'seed_window', False):      # remembered space does not fade: a known route stays known (fast flight)
            self.map.seed_unknown(self.gstore.window_view(self.map.bounds_min(), self.map.shape))

    def _cloud(self, pts, stamp):
        h = __import__('std_msgs.msg', fromlist=['Header']).Header()
        h.frame_id, h.stamp = self.map_frame, stamp
        return point_cloud2.create_cloud_xyz32(h, np.asarray(pts, np.float32).reshape(-1, 3))

    def _pub_clouds(self):
        fresh, now = [], self.now()
        cap = self.m['publish']['max_cloud_points']
        for name, s in self.cams.items():
            if s.scan is None:
                continue
            pts, ts, stamp = s.scan
            self.pub[name].publish(self._cloud(pts[:cap], stamp))
            if now - ts < 1.0:                                     # stale scans are not merged into the combined cloud
                fresh.append((pts, stamp))
        if fresh:
            both = C.voxel_downsample(np.vstack([p for p, _ in fresh]), self.pc['voxel_filter_m'])   # duplicates in the overlap merged
            self.pub_comb.publish(self._cloud(both[:cap], max((st for _, st in fresh), key=lambda x: (x.sec, x.nanosec))))

    def _pub_grid(self):
        mp = self.map
        msg = VoxelGrid()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), self.map_frame
        msg.resolution = float(mp.res)
        msg.origin_m = [float(x) for x in mp.bounds_min()]
        msg.nx, msg.ny, msg.nz = (int(v) for v in mp.shape)
        msg.data = mp.state_grid().reshape(-1).tobytes()              # C order: x slowest, z fastest
        self.pub_grid.publish(msg)

    def _pub_occ(self):
        pts, l = self.map.occupied_centers(include_prohibited=self.glass_in_maps)
        h = __import__('std_msgs.msg', fromlist=['Header']).Header()
        h.frame_id, h.stamp = self.map_frame, self.get_clock().now().to_msg()
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        data = np.hstack([pts, l[:, None]]).astype(np.float32) if len(pts) else np.zeros((0, 4), np.float32)
        self.pub_occ.publish(point_cloud2.create_cloud(h, fields, data))

    def _merge_global(self):
        self.gstore.merge(self.map.state_grid(include_prohibited=False), self.map.bounds_min(), self.map.res, self.dyn)
        per = float(self.gcfg.get('save_period_s', 0))
        if per > 0 and self.now() - self.last_save > per:
            self.last_save = self.now(); self.save_global()

    def save_global(self):
        d = os.path.abspath(os.path.expanduser(self.gcfg.get('save_dir', 'run/maps'))); os.makedirs(d, exist_ok=True)
        path = os.path.join(d, 'global_map_3d_latest.ply')
        n = self.gstore.save_ply(path, self.gcfg.get('display_z_min_m'), self.gcfg.get('display_z_max_m'))
        np.savez_compressed(os.path.join(d, 'global_map_3d_latest.npz'), states=self.gstore.s, origin=self.gstore.origin, resolution=self.gstore.res)
        self.get_logger().info('global 3D map saved: %s (%d occupied voxels)' % (path, n), throttle_duration_sec=120.0)

    def _pub_global(self):
        pts = self.gstore.display_points(self.gcfg.get('display_z_min_m'), self.gcfg.get('display_z_max_m'),
                                         int(self.gcfg.get('display_points_per_voxel', 8)), int(self.gcfg.get('display_min_neighbors', 2)))
        h = __import__('std_msgs.msg', fromlist=['Header']).Header()
        h.frame_id, h.stamp = self.map_frame, self.get_clock().now().to_msg()
        self.pub_gmap.publish(point_cloud2.create_cloud_xyz32(h, pts.astype(np.float32)))

    def _pub_status(self):
        msg = MapStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.frame_id = self.map_frame
        mp = self.map
        msg.resolution_m = float(mp.res)
        msg.window_min_m = [float(x) for x in mp.bounds_min()]
        msg.window_max_m = [float(x) for x in mp.bounds_max()]
        msg.memory_bytes = mp.memory_bytes
        o, f, u = mp.counts()
        msg.occupied_voxels, msg.free_voxels, msg.unknown_voxels, msg.scrolls = o, f, u, mp.scrolls
        now = self.now()
        bad = []
        for name, s in self.cams.items():
            msg.camera_names.append(name)
            msg.camera_health.append(s.health)
            msg.frames_integrated.append(s.n['ok'])
            msg.frames_skipped_health.append(s.n['health'])
            msg.frames_skipped_tf.append(s.n['tf'])
            msg.frames_skipped_old.append(s.n['old'])
            msg.last_valid_depth_fraction.append(float(s.valid_fraction))
            msg.last_points_used.append(float(s.points_used))
            msg.last_age_s.append(float(now - s.last_stamp) if s.last_stamp > 0 else float('nan'))
            if s.last_ok_wall is None or now - s.last_ok_wall > 1.0:
                bad.append('%s not contributing (health=%s, tf-skips=%d)' % (name, s.health or 'none', s.n['tf']))
        msg.integrate_ms_mean = float(np.mean(self.ms)) if self.ms else 0.0
        msg.integrate_ms_max = float(np.max(self.ms)) if self.ms else 0.0
        msg.state = MapStatus.OK if not bad else (MapStatus.ERROR if len(bad) == len(self.cams) else MapStatus.DEGRADED)
        msg.reason = '; '.join(bad)
        self.pub_status.publish(msg)


def _tempdebug_time_callbacks(cls):   # TEMP-DEBUG (2026-12-04): wall time of every callback; log those > 0.15 s
    import functools
    for nm in ('_pub_clouds', '_pub_occ', '_pub_grid', '_pub_status', '_merge_global', '_pub_global', '_decay', '_pub_map', '_depth', '_glass', '_info'):
        if not hasattr(cls, nm):
            continue
        f = getattr(cls, nm)
        def mk(f, nm):
            @functools.wraps(f)
            def w(self, *a, **k):
                t0 = time.perf_counter()
                try:
                    return f(self, *a, **k)
                finally:
                    dt = time.perf_counter() - t0
                    if dt > 0.15:
                        self.get_logger().warn('TIMEDBG %s took %.2f s wall' % (nm, dt), throttle_duration_sec=1.0)
            return w
        setattr(cls, nm, mk(f, nm))


def main():
    _tempdebug_time_callbacks(MappingNode)
    rclpy.init()
    try:
        n = MappingNode()
    except SystemExit as e:
        rclpy.shutdown()
        raise
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
