#!/usr/bin/env python3
"""Writes the SIMULATION calibration folder for the vio_test VIO: a COPY of vio_test's own d435i config (estimator_config.yaml, kalibr files, base_to_camera.yaml) with ONLY
  * the principal point of both IR cameras set to the Gazebo camera's (320, 180) instead of the real unit's factory (323.69, 181.43), and
  * the IMU update_rate set to the sim's 250 Hz, and
  * zupt_only_at_beginning: true (ZUPT only on the ground at start). With ZUPT active in flight, a slow hover drift (< zupt_max_velocity 0.1 m/s, < 0.4 px disparity)
    was taken as 'standing still' and the pose froze while the drone drifted (seen in SITL with the near-perfect Gazebo IMU; PX4 then flew on a frozen pose).
    The real drone runs vio_test's own setting (false) - review it for flight.
Everything else (extrinsics, intrinsics f, resolution, noise, estimator tuning) stays exactly vio_test's. vio_test itself is never touched.   usage: make_sim_calibration.py <vio_ws> <out_dir>"""
import os, re, shutil, sys
ws, out = sys.argv[1], sys.argv[2]
src = os.path.join(ws, 'src/vio_bringup/config/d435i')
if not os.path.isdir(src): src = os.path.join(ws, 'install/vio_bringup/share/vio_bringup/config/d435i')
shutil.rmtree(out, ignore_errors=True); shutil.copytree(src, out)
f = os.path.join(out, 'kalibr_imucam_chain.yaml'); s = open(f).read()
s, n = re.subn(r'intrinsics: \[([0-9.]+), ([0-9.]+), [0-9.]+, [0-9.]+\]', r'intrinsics: [\1, \2, 320.0, 180.0]', s); assert n == 2, n
open(f, 'w').write(s)
f = os.path.join(out, 'kalibr_imu_chain.yaml'); s = open(f).read(); s, n = re.subn(r'update_rate: [0-9.]+', 'update_rate: 250.0', s); assert n == 1; open(f, 'w').write(s)
f = os.path.join(out, 'estimator_config.yaml'); e = open(f).read(); e, n = re.subn(r'zupt_only_at_beginning: (true|false)', 'zupt_only_at_beginning: true', e); assert n == 1, n; open(f, 'w').write(e)
print('sim calibration written to', out); print([l for l in e.splitlines() if 'kalibr' in l or 'use_stereo' in l or 'init_' in l][:8])
