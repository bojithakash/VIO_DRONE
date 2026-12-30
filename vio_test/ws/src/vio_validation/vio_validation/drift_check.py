"""TEST 4 (static drift) / trajectory summary. Records /vio/odometry for N seconds and reports drift, jitter, status.
ros2 run vio_validation drift_check --duration 60"""
import argparse
import json
import math
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.node import Node


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=60)
    a = ap.parse_args()
    rclpy.init()
    n = Node('drift_check')
    P, Q, T, status = [], [], [], {}
    def cb(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        P.append((p.x, p.y, p.z)); Q.append((q.x, q.y, q.z, q.w)); T.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    n.create_subscription(Odometry, '/vio/odometry', cb, 100)
    n.create_subscription(String, '/vio/status', lambda m: status.update(json.loads(m.data)), 10)
    end = n.get_clock().now().nanoseconds * 1e-9 + a.duration
    while n.get_clock().now().nanoseconds * 1e-9 < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if len(P) < 10:
        print('no odometry received - VIO not initialised? status:', status); return
    P = np.array(P); Q = np.array(Q); T = np.array(T)
    path = np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))
    print(f'samples={len(P)} rate={len(P)/(T[-1]-T[0]):.1f} Hz duration={T[-1]-T[0]:.1f}s')
    print(f'start->end displacement = {np.linalg.norm(P[-1]-P[0])*100:.2f} cm, path length = {path*100:.2f} cm, '
          f'bbox = {(P.max(0)-P.min(0))*100} cm')
    def yaw(q): return math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))
    print(f'yaw change = {math.degrees(yaw(Q[-1])-yaw(Q[0])):.2f} deg')
    print('final status:', status)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
