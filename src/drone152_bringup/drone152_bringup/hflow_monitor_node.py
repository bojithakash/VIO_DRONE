"""Passive monitor of the bottom-facing optical-flow module that is wired to the PIXHAWK (PX4 EKF2 fuses it). Reads what PX4 publishes over XRCE
(/fmu/out/vehicle_optical_flow, /fmu/out/distance_sensor) and republishes a small JSON status on /hflow/status. It never writes anything to the vehicle and nothing else
depends on it. If the topics are absent the status says so (PX4's dds_topics may not export them)."""
import json
import math
import time

import rclpy
from px4_msgs.msg import DistanceSensor, VehicleOpticalFlow
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class HFlowMonitor(Node):
    def __init__(self):
        super().__init__('hflow_monitor')
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.flow = None; self.dist = None; self.n_flow = 0; self.t0 = time.monotonic(); self.t_flow = None; self.t_dist = None; self.warned = False
        self.create_subscription(VehicleOpticalFlow, '/fmu/out/vehicle_optical_flow', self._flow, q)
        self.create_subscription(DistanceSensor, '/fmu/out/distance_sensor', self._dist, q)
        self.pub = self.create_publisher(String, '/hflow/status', 5)
        self._rate_t, self._rate_n, self.rate = time.monotonic(), 0, 0.0
        self.create_timer(0.5, self._tick)

    def _flow(self, m):
        self.flow, self.t_flow = m, time.monotonic(); self._rate_n += 1

    def _dist(self, m):
        self.dist, self.t_dist = m, time.monotonic()

    def _tick(self):
        now = time.monotonic(); dt = now - self._rate_t
        if dt >= 1.0:
            self.rate, self._rate_n, self._rate_t = self._rate_n / dt, 0, now
        age = lambda t: None if t is None else round(now - t, 2)
        f, d = self.flow, self.dist
        dm = float(f.distance_m) if f is not None and math.isfinite(f.distance_m) else (float(d.current_distance) if d is not None else None)
        st = {'flow_seen': f is not None, 'flow_age_s': age(self.t_flow), 'flow_rate_hz': round(self.rate, 1), 'flow_quality': int(f.quality) if f is not None else None,
              'distance_m': None if dm is None else round(dm, 3), 'range_age_s': age(self.t_dist)}
        st['ok'] = bool(f is not None and (now - self.t_flow) < 1.0 and f.quality > 0)
        self.pub.publish(String(data=json.dumps(st)))
        if not self.warned and now - self.t0 > 20.0 and f is None:
            self.warned = True
            self.get_logger().warn('no /fmu/out/vehicle_optical_flow after 20 s: flow module not detected by PX4, or the XRCE topic is not exported (see docs/HFLOW.md)')


def main():
    rclpy.init(); n = HFlowMonitor()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
