#!/usr/bin/env python3
"""Patches the SITL copy of the Gazebo drone model (sitl/simulation/models/drone_three_560/model.sdf) so its front sensors behave like the real D435i that the UNCHANGED vio_test VIO expects:
  * all front camera sensors LEVEL (the original is tilted 10 deg down; vio_test publishes base_link->camera_link with NO tilt, so a tilted sim camera would tilt the map)
  * infra images 640x360 (what vio_test's estimator config is tuned for) with the vio_test D435i intrinsics (fx = fy = 320.789  ->  hfov from fx)
  * IMU at the 'base_link' point; infra1 / depth at IMU + vio_test's base_to_camera_xyz; infra2 0.0445615 m to the right (vio_test's calibrated baseline)
  * IMU 250 Hz (the physics step is 4 ms)
Idempotent: always starts from the pristine copy sitl/simulation/models/drone_three_560/model.orig.sdf. Also sets the PX4 EKF2 EV offset (EKF2_EV_POS_*) in the airframe."""
import math, os, re, shutil
HERE = os.path.dirname(os.path.abspath(__file__)); MD = os.path.join(HERE, 'simulation/models/drone_three_560')
orig = os.path.join(MD, 'model.orig.sdf')
if not os.path.exists(orig): shutil.copy(os.path.join(MD, 'model.sdf'), orig)
s = open(orig).read()
IMU = (0.125, 0.0, 0.02)                                   # base_link (= D435i IMU) in the body (FLU, from the centre of mass), as in the original model
B2C = (0.011740, 0.005520, -0.005100)                      # vio_test base_to_camera.yaml (FLU)
BASE = 0.0445615136996                                     # vio_test kalibr stereo baseline
W, H, FX = 640, 360, 320.788970947
HFOV = 2 * math.atan((W / 2) / FX)
cam = (IMU[0] + B2C[0], IMU[1] + B2C[1], IMU[2] + B2C[2])
poses = {'front_camera_infra1': cam, 'front_camera_infra2': (cam[0], cam[1] - BASE, cam[2]), 'front_camera_depth': cam, 'front_camera_color': cam,
         'front_camera_aligned_depth': cam, 'front_camera_imu': IMU}
for name, p in poses.items():
    pat = re.compile(r'(<sensor name="%s" type="[a-z_]+">\s*<pose>)[^<]*(</pose>)' % name)
    assert pat.search(s), name
    s = pat.sub(lambda m: m.group(1) + '%.6f %.6f %.6f 0 0 0' % p + m.group(2), s, 1)
for name in ('front_camera_infra1', 'front_camera_infra2', 'front_camera_depth', 'front_camera_color', 'front_camera_aligned_depth'):       # resolution + fov (infra and depth the same as the vio calibration)
    i = s.index('<sensor name="%s"' % name); j = s.index('</sensor>', i); blk = s[i:j]
    blk = re.sub(r'<horizontal_fov>[^<]*</horizontal_fov>', '<horizontal_fov>%.6f</horizontal_fov>' % HFOV, blk)
    blk = re.sub(r'<width>\d+</width><height>\d+</height>', '<width>%d</width><height>%d</height>' % (W, H), blk)
    s = s[:i] + blk + s[j:]
i = s.index('<sensor name="front_camera_imu"'); j = s.index('</sensor>', i)
s = s[:i] + s[i:j].replace('<update_rate>200</update_rate>', '<update_rate>250</update_rate>') + s[j:]
# PX4's gz_bridge subscribes to /model/<name>/odometry_with_covariance and feeds it to EKF2 as vehicle_visual_odometry (GROUND TRUTH as a vision source). That would be mixed into the VIO data and does
# not exist on the real drone. Move that one topic away so PX4 gets only what the VIO bridge sends; the plain ground-truth odometry (/model/<name>/odometry) stays for evaluation.
s, n = re.subn(r'(<odom_publish_frequency>100</odom_publish_frequency>)', r'\1<odom_covariance_topic>ground_truth_only/odometry_with_covariance</odom_covariance_topic>', s); assert n == 1, n
# CPU: Gazebo renders every camera in the model. Only front infra1 / infra2 / depth (+ IMU) are used (rear camera OFF, colour / aligned-depth / lidar unused), so the other
# render sensors are removed from this SIMULATION copy. On a loaded laptop they halved the real-time factor and the planner saw a stale pose.
s, n = re.subn(r'\s*<sensor name="(front_camera_color|front_camera_aligned_depth|rear_camera_[a-z0-9_]+|lidar)" type="[a-z_]+">.*?</sensor>', '', s, flags=re.S); assert n == 8, n
open(os.path.join(MD, 'model.sdf'), 'w').write(s)
af = os.path.join(HERE, 'simulation/px4/airframes/22461_gz_drone_three_560'); t = open(af).read()
t = re.sub(r'\n# VIO camera.*', '', t, flags=re.S)
t += '''
# VIO camera (the D435i IMU = base_link of the vio_test VIO) relative to the centre of mass, FRD [m]: EKF2 needs it to fuse the VIO pose. SIMULATION values from the model;
# on the real drone MEASURE this (tape measure, IMU of the D435i to the flight controller's IMU / centre of mass).
param set-default EKF2_EV_POS_X %.4f
param set-default EKF2_EV_POS_Y %.4f
param set-default EKF2_EV_POS_Z %.4f
# SITL ONLY: PX4 runs on Gazebo sim time (lockstep) while the uXRCE time sync measures the offset to the host WALL clock; with a real-time factor < 1 that offset drifts,
# so incoming vision timestamps were wrong and EKF2 rejected them in flight. The ROS side runs on the same sim clock, so no conversion is needed. Real drone: keep the default (1).
param set-default UXRCE_DDS_SYNCT 0
''' % (IMU[0], -IMU[1], -IMU[2])
open(af, 'w').write(t)
print('model patched: hfov %.4f rad (fx %.3f), %dx%d, camera at IMU+%s, IMU at %s; EKF2_EV_POS = (%.3f, %.3f, %.3f)' % (HFOV, FX, W, H, B2C, IMU, IMU[0], -IMU[1], -IMU[2]))
