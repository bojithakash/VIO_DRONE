"""TEST 1+2: rates, drops, timestamp jumps, stereo sync, image/IMU sync. Run while the camera driver runs.
ros2 run vio_validation stream_check --duration 20
"""
import argparse
import bisect
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu


def st(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Check(Node):
    def __init__(self, ns):
        super().__init__('stream_check')
        self.s = {k: [] for k in ('infra1', 'infra2', 'imu')}
        self.rx = {k: [] for k in self.s}
        for k in ('infra1', 'infra2'):
            self.create_subscription(Image, f'{ns}/{k}/image_rect_raw', lambda m, k=k: self.add(k, m), qos_profile_sensor_data)
        self.create_subscription(Imu, f'{ns}/imu', lambda m: self.add('imu', m), qos_profile_sensor_data)

    def add(self, k, m):
        self.s[k].append(st(m))
        self.rx[k].append(self.get_clock().now().nanoseconds * 1e-9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ns', default='/camera/camera')
    ap.add_argument('--duration', type=float, default=20.0)
    a = ap.parse_args()
    rclpy.init()
    n = Check(a.ns)
    end = n.get_clock().now().nanoseconds * 1e-9 + a.duration
    while n.get_clock().now().nanoseconds * 1e-9 < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    ok = True
    for k, t in n.s.items():
        t = np.array(t)
        if len(t) < 3:
            print(f'FAIL {k}: {len(t)} messages'); ok = False; continue
        dt = np.diff(t)
        med = np.median(dt)
        drops = int(np.sum(dt > 1.5 * med))
        back = int(np.sum(dt <= 0))
        lat = np.array(n.rx[k]) - t
        print(f'{k:7s} n={len(t):6d} rate={1/np.mean(dt):7.2f} Hz  dt med/max={med*1e3:6.2f}/{dt.max()*1e3:7.2f} ms  '
              f'gaps(>1.5x)={drops} non-monotonic={back}  driver->rx latency med={np.median(lat)*1e3:.1f} ms')
        ok &= back == 0
    t1, t2 = np.array(n.s['infra1']), np.array(n.s['infra2'])
    if len(t1) > 3 and len(t2) > 3:
        idx = np.searchsorted(t2, t1).clip(1, len(t2) - 1)
        d = np.minimum(abs(t2[idx] - t1), abs(t2[idx - 1] - t1))
        print(f'stereo L-R stamp offset: median={np.median(d)*1e3:.3f} ms  max={d.max()*1e3:.3f} ms  (want ~0)')
    ti = np.array(n.s['imu'])
    if len(t1) > 3 and len(ti) > 10:
        ok_cov = np.mean([(ti[0] < x < ti[-1]) and (bisect.bisect(ti, x) < len(ti)) for x in t1])
        gaps = np.diff(ti)
        print(f'IMU max gap = {gaps.max()*1e3:.1f} ms; images bracketed by IMU samples: {ok_cov*100:.0f}%')
        near = [min(abs(ti[min(bisect.bisect(ti, x), len(ti) - 1)] - x), 1) for x in t1]
        print(f'nearest IMU sample to image stamp: median={np.median(near)*1e3:.2f} ms')
    print('RESULT:', 'PASS (no non-monotonic stamps)' if ok else 'FAIL')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
