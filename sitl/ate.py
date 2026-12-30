#!/usr/bin/env python3
"""SITL only: absolute trajectory error (ATE) of the VIO and of PX4's EKF2 against Gazebo ground truth, from the PX4 log. Read-only, works while flying.
usage: python3 sitl/ate.py [file.ulg]        (default: the newest log)
aligned    = best-fit shift + heading (4 DoF, the standard for VIO: gravity makes roll/pitch observable), the usual ATE
start-only = shift + heading matched only at take-off: the drift you really get in flight"""
import glob, os, sys
import numpy as np, yaml
from pyulog import ULog
R0 = os.path.dirname(os.path.abspath(__file__))
f = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(R0 + '/run/px4/rootfs*/log/*/*.ulg'), key=os.path.getmtime)
u = ULog(f); D = {d.name: d.data for d in u.data_list if d.multi_id == 0}
col = lambda d, ks: np.array([D[d][k] for k in ks], float).T
sec = lambda d, k='timestamp': D[d][k] / 1e6
Q = ['q[%d]' % i for i in range(4)]
def rot(q):
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y), 2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x), 2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)], 1).reshape(-1, 3, 3)
yawof = lambda R: np.arctan2(R[:, 1, 0], R[:, 0, 0]); wrap = lambda a: (a + np.pi) % (2*np.pi) - np.pi
G = 'vehicle_local_position_groundtruth'; tg, g = sec(G), col(G, 'xyz'); ta, yg = sec('vehicle_attitude_groundtruth'), np.unwrap(yawof(rot(col('vehicle_attitude_groundtruth', Q))))
m = yaml.safe_load(open(R0 + '/../px4_link/mount.yaml')); a = np.array(m['d435i_imu_xyz'], float) - np.array(m.get('pixhawk_xyz', [0, 0, 0]), float); arm = a * [1, -1, -1]      # FLU -> FRD
V = 'vehicle_visual_odometry'; Rv = rot(col(V, Q)); vio = col(V, ['position[%d]' % i for i in range(3)]) - Rv @ arm        # the bridge sends the camera-IMU position; compare the drone centre
E = 'vehicle_local_position'; src = {'VIO (OpenVINS)': (sec(V, 'timestamp_sample'), vio, yawof(Rv)), 'PX4 EKF2 (fused)': (sec(E, 'timestamp_sample'), col(E, 'xyz'), D[E]['heading'].astype(float))}
off = [x.timestamp / 1e6 for x in u.logged_messages if 'Takeoff detected' in x.message]
if not off: sys.exit('no take-off in ' + f)
end = [x.timestamp / 1e6 for x in u.logged_messages if 'Landing detected' in x.message and x.timestamp / 1e6 > off[0]]; t0, t1 = off[0], min(end[0] if end else 1e9, tg[-1])
k = (tg >= t0) & (tg <= t1); dist = np.linalg.norm(np.diff(g[k][::10], axis=0), axis=1); L = dist[dist > .01].sum()
print('%s\nflight %.0f s, distance flown %.1f m, true height %.2f..%.2f m' % (f, t1-t0, L, -g[k][:, 2].max(), -g[k][:, 2].min()))
Rz = lambda y: np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
def st(e): n = np.linalg.norm(e, axis=1); return 'RMSE %.3f  mean %.3f  median %.3f  max %.3f  std %.3f' % (np.sqrt((n**2).mean()), n.mean(), np.median(n), n.max(), n.std())
for name, (t, p, y) in src.items():
    k = (t >= max(t0, tg[0], ta[0])) & (t <= min(t1, tg[-1], ta[-1])) & np.isfinite(p).all(1); t, p, y = t[k], p[k], y[k]
    lag = lambda d: np.array([np.interp(t - d, tg, g[:, i]) for i in range(3)]).T
    def fit(p, q):
        a, b = p - p.mean(0), q - q.mean(0); th = np.arctan2((a[:, 0]*b[:, 1] - a[:, 1]*b[:, 0]).sum(), (a[:, 0]*b[:, 0] + a[:, 1]*b[:, 1]).sum()); return p @ Rz(th).T + q.mean(0) - p.mean(0) @ Rz(th).T, th
    q = lag(0); al, th = fit(p, q); e = al - q; dy = wrap(y - np.interp(t, ta, yg)); s = t < t0 + .5; th0 = -np.arctan2(np.sin(dy[s]).mean(), np.cos(dy[s]).mean())
    ini = (p - p[s].mean(0)) @ Rz(th0).T + q[s].mean(0); w = wrap(dy - np.arctan2(np.sin(dy).mean(), np.cos(dy).mean()))
    print('\n%s, %d poses [m]\n  ATE aligned     %s\n    per axis RMSE N %.3f  E %.3f  height %.3f' % ((name, len(t), st(e)) + tuple(np.sqrt((e**2).mean(0)))))
    print('  start-only      %s\n  end-point drift %.3f m%s\n  heading RMSE %.2f deg, max %.2f deg' % (st(ini - q), np.linalg.norm((ini - q)[-50:].mean(0)), ' = %.2f %% of distance' % (100*np.linalg.norm((ini - q)[-50:].mean(0))/L) if L > 1 else '', np.degrees(np.sqrt((w**2).mean())), np.degrees(abs(w).max())))
    ds = np.arange(-.3, .301, .01); c = [np.sqrt(((fit(p, lag(d))[0] - lag(d))**2).sum(1).mean()) for d in ds]; print('  (check: best time offset %+.0f ms, RMSE there %.3f)' % (1e3*ds[int(np.argmin(c))], min(c)))
    j = np.searchsorted(t, t + 1.0); o = j < len(t); r = np.linalg.norm((al[j[o]] - al[o]) - (q[j[o]] - q[o]), axis=1); print('  RPE over 1 s: RMSE %.3f m' % np.sqrt((r**2).mean()))
