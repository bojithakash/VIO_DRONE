"""Allan deviation of the D435i IMU -> noise density / random walk for kalibr_imu_chain.yaml.
Record >= 2 h with the camera perfectly still and thermally settled, then:
  ros2 run vio_validation imu_allan --duration 7200   (records live from /camera/camera/imu)
  ros2 run vio_validation imu_allan --npz saved.npz   (re-analyse)
Noise density = sigma at tau=1 s (line slope -1/2); random walk = sigma at tau=3 s (slope +1/2)."""
import argparse
import numpy as np


def allan(x, fs, taus):
    out = []
    cs = np.cumsum(np.insert(x, 0, 0.0))
    for tau in taus:
        m = int(tau * fs)
        if m < 1 or 2 * m >= len(x):
            out.append(np.nan); continue
        avg = (cs[m:] - cs[:-m]) / m
        d = avg[m:] - avg[:-m]
        out.append(np.sqrt(0.5 * np.mean(d ** 2)))
    return np.array(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=0)
    ap.add_argument('--topic', default='/camera/camera/imu')
    ap.add_argument('--npz')
    ap.add_argument('--save', default='imu_static.npz')
    a = ap.parse_args()
    if a.npz:
        d = np.load(a.npz); data, t = d['data'], d['t']
    else:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        rclpy.init(); n = rclpy.create_node('imu_allan')
        rows = []
        n.create_subscription(Imu, a.topic, lambda m: rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)), qos_profile_sensor_data)
        import time; t0 = time.time()
        while time.time() - t0 < a.duration:
            rclpy.spin_once(n, timeout_sec=0.5)
        r = np.array(rows); t, data = r[:, 0], r[:, 1:]
        np.savez(a.save, t=t, data=data)
    fs = (len(t) - 1) / (t[-1] - t[0])
    taus = np.logspace(-2, np.log10((t[-1] - t[0]) / 10), 40)
    res = {}
    for name, cols in (('gyro', slice(0, 3)), ('accel', slice(3, 6))):
        nd, rw = [], []
        for c in range(cols.start, cols.stop):
            ad = allan(data[:, c], fs, taus)
            nd.append(np.interp(1.0, taus, ad)); rw.append(np.interp(3.0, taus, ad) * np.sqrt(3.0 / 3.0))
        res[name] = (np.mean(nd), np.mean(rw))
    print(f'fs={fs:.1f} Hz, N={len(t)}')
    print(f'gyroscope_noise_density: {res["gyro"][0]:.3e}\ngyroscope_random_walk: {res["gyro"][1]:.3e}')
    print(f'accelerometer_noise_density: {res["accel"][0]:.3e}\naccelerometer_random_walk: {res["accel"][1]:.3e}')
    print('Inflate white noise x2 and random walk x10 for flight (vibration), as OpenVINS does for rs_d455.')


if __name__ == '__main__':
    main()
