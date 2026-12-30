"""TESTS 5-7: record a hand-held motion session and summarise tracking robustness + CPU.
Start it, move the camera (slow axes -> rotations -> progressively faster), put it back at the START spot.
ros2 run vio_validation motion_test --duration 120 --csv motion.csv"""
import argparse
import json
import math
import os
import time
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from vio_validation import cpu_monitor as cm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=120)
    ap.add_argument('--csv', default='')
    a = ap.parse_args()
    rclpy.init()
    n = Node('motion_test')
    last = {'odom': None, 'status': {}}
    n.create_subscription(Odometry, '/vio/odometry', lambda m: last.__setitem__('odom', m), 50)
    n.create_subscription(String, '/vio/status', lambda m: last.__setitem__('status', json.loads(m.data)), 10)
    rows, p0 = [], None
    prev_ticks = {p: cm.cpu_ticks(p) for p in cm.pids()}
    cpu_samples = []
    t_cpu = time.time()
    t0 = time.time()
    next_t = t0
    print('RECORDING - move the camera now. Finish by placing it back on the start spot.', flush=True)
    while time.time() - t0 < a.duration:
        rclpy.spin_once(n, timeout_sec=0.01)
        if time.time() < next_t:
            continue
        next_t += 0.1
        o, s = last['odom'], last['status']
        if o is not None:
            p = o.pose.pose.position
            v = o.twist.twist.linear
            w = o.twist.twist.angular
            pos = (p.x, p.y, p.z)
            if p0 is None:
                p0 = pos
            rows.append((time.time() - t0, s.get('state', '?'), s.get('features', 0), *pos,
                         math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2), math.sqrt(w.x ** 2 + w.y ** 2 + w.z ** 2), s.get('epoch', 0)))
        if time.time() - t_cpu >= 2.0:
            cur = {p: cm.cpu_ticks(p) for p in cm.pids()}
            tot = sum((c - prev_ticks[p]) for p, c in cur.items() if c is not None and prev_ticks.get(p) is not None)
            cpu_samples.append(tot / cm.TICK / (time.time() - t_cpu) * 100)
            prev_ticks, t_cpu = cur, time.time()
        if len(rows) and len(rows) % 50 == 0 and rows[-1][0] > (len(rows) - 1) * 0.1 - 0.05:
            r = rows[-1]
            print(f'{r[0]:5.1f}s {r[1]:9s} feat={r[2]:3d} pos=({r[3]:+.2f},{r[4]:+.2f},{r[5]:+.2f}) |v|={r[6]:.2f} m/s |w|={r[7]:.2f} rad/s', flush=True)
    if not rows:
        print('no odometry received'); return
    st = [r[1] for r in rows]
    N = len(st)
    frac = {k: 100.0 * st.count(k) / N for k in ('OK', 'DEGRADED', 'LOST', 'INITIALIZING')}
    lost_events = sum(1 for i in range(1, N) if st[i] == 'LOST' and st[i - 1] != 'LOST')
    tracked = [r for r in rows if r[1] in ('OK', 'DEGRADED')]
    end = rows[-1]
    print('\n===== MOTION TEST SUMMARY =====')
    print(f'duration {rows[-1][0]:.0f}s, samples {N}')
    print('time in state: ' + ', '.join(f'{k} {v:.1f}%' for k, v in frac.items()))
    print(f'LOST events: {lost_events}, OpenVINS restarts (epoch): {end[8]}')
    if tracked:
        print(f'max speed while tracked: {max(r[6] for r in tracked):.2f} m/s, max angular rate while tracked: '
              f'{max(r[7] for r in tracked):.2f} rad/s ({math.degrees(max(r[7] for r in tracked)):.0f} deg/s)')
        P = np.array([r[3:6] for r in tracked])
        print(f'path length {np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)):.2f} m, extent {np.round(P.max(0) - P.min(0), 2)} m')
    print(f'return-to-start error (if camera put back on start spot): {np.linalg.norm(np.array(end[3:6]) - np.array(p0)) * 100:.1f} cm')
    if cpu_samples:
        print(f'VIO stack CPU: mean {np.mean(cpu_samples):.0f}% of one core ({np.mean(cpu_samples)/cm.NCPU:.1f}% of {cm.NCPU} cores), '
              f'peak {max(cpu_samples):.0f}% ({max(cpu_samples)/cm.NCPU:.1f}%)')
    if a.csv:
        with open(a.csv, 'w') as f:
            f.write('t,state,features,x,y,z,speed,angrate,epoch\n')
            for r in rows:
                f.write(','.join(str(x) for x in r) + '\n')
        print('wrote', os.path.abspath(a.csv))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
