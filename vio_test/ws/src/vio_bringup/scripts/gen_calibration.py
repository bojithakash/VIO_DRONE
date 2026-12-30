#!/usr/bin/env python3
"""Generate OpenVINS (kalibr-format) calibration files from the LIVE D435i via the RealSense ROS driver.

Reads: infra1/infra2 camera_info (factory intrinsics, rectified => zero distortion),
       extrinsics/depth_to_infra2, depth_to_gyro (factory stereo baseline and IMU extrinsics).
Writes: kalibr_imucam_chain.yaml, kalibr_imu_chain.yaml (+ base_to_camera.yaml) into --out.

IMU noise values are NOT read from the device (Intel does not publish them): they are datasheet-derived,
inflated starting values. Replace them with your own Allan-variance result (vio_validation imu_allan).
Rotation IMU<->camera from the factory is identity; OpenVINS refines extrinsics and time offset online
(calib_cam_extrinsics / calib_cam_timeoffset). For best accuracy run Kalibr on your unit.

rs2 extrinsic convention: p_to = R * p_from + t, so depth_to_gyro gives p_gyro = R p_depth + t.
"""
import argparse
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from realsense2_camera_msgs.msg import Extrinsics


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--ns', default='/camera/camera')
    ap.add_argument('--imu-topic', default='/camera/camera/imu')
    ap.add_argument('--timeout', type=float, default=20.0)
    ap.add_argument('--gyro-nd', type=float, default=3.0e-4)
    ap.add_argument('--gyro-rw', type=float, default=3.0e-5)
    ap.add_argument('--acc-nd', type=float, default=3.0e-3)
    ap.add_argument('--acc-rw', type=float, default=1.0e-3)
    ap.add_argument('--imu-rate', type=float, default=400.0)
    a = ap.parse_args()

    rclpy.init()
    n = Node('gen_calibration')
    got = {}
    for k, topic, typ in [('ci1', 'infra1/camera_info', CameraInfo), ('ci2', 'infra2/camera_info', CameraInfo),
                          ('e12', 'extrinsics/depth_to_infra2', Extrinsics), ('eg', 'extrinsics/depth_to_gyro', Extrinsics)]:
        qos = qos_profile_sensor_data if typ is CameraInfo else 10
        from rclpy.qos import QoSProfile, DurabilityPolicy
        if typ is Extrinsics:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(typ, f'{a.ns}/{topic}', (lambda m, k=k: got.setdefault(k, m)), qos)
    import time
    t0 = time.time()
    while len(got) < 4 and time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.2)
    if len(got) < 4:
        print(f'ERROR: missing {set(["ci1","ci2","e12","eg"]) - set(got)} - is the camera driver running?', file=sys.stderr)
        sys.exit(1)

    def Tof(e):
        T = np.eye(4)
        T[:3, :3] = np.array(e.rotation).reshape(3, 3)   # librealsense stores column-major; identity/rotation checked below
        T[:3, 3] = e.translation
        return T

    # librealsense rotation is column-major 3x3
    def Tof_cm(e):
        T = np.eye(4)
        T[:3, :3] = np.array(e.rotation).reshape(3, 3).T
        T[:3, 3] = e.translation
        return T

    T_g_d = Tof_cm(got['eg'])     # depth(infra1) -> gyro
    T_2_1 = Tof_cm(got['e12'])    # infra1 -> infra2
    T_c1_i = np.linalg.inv(T_g_d)           # imu -> cam1
    T_c2_i = T_2_1 @ T_c1_i                 # imu -> cam2
    ci1, ci2 = got['ci1'], got['ci2']
    os.makedirs(a.out, exist_ok=True)

    def cam_block(idx, ci, T, overlap):
        k = ci.k
        rows = '\n'.join('    - [' + ', '.join(f'{x:.12g}' for x in T[r]) + ']' for r in range(4))
        return f"""cam{idx}:
  T_cam_imu:
{rows}
  cam_overlaps: [{overlap}]
  camera_model: pinhole
  distortion_coeffs: [{', '.join(f'{x:.12g}' for x in list(ci.d)[:4])}]
  distortion_model: radtan
  intrinsics: [{k[0]:.12g}, {k[4]:.12g}, {k[2]:.12g}, {k[5]:.12g}]
  resolution: [{ci.width}, {ci.height}]
  rostopic: {a.ns}/infra{idx + 1}/image_rect_raw
  timeshift_cam_imu: 0.0
"""
    with open(os.path.join(a.out, 'kalibr_imucam_chain.yaml'), 'w') as f:
        f.write('%YAML:1.0\n\n' + cam_block(0, ci1, T_c1_i, 1) + '\n' + cam_block(1, ci2, T_c2_i, 0))
    I3 = '    - [ 1.0, 0.0, 0.0 ]\n    - [ 0.0, 1.0, 0.0 ]\n    - [ 0.0, 0.0, 1.0 ]'
    Z3 = '    - [ 0.0, 0.0, 0.0 ]\n    - [ 0.0, 0.0, 0.0 ]\n    - [ 0.0, 0.0, 0.0 ]'
    with open(os.path.join(a.out, 'kalibr_imu_chain.yaml'), 'w') as f:
        f.write(f"""%YAML:1.0

imu0:
  T_i_b:
    - [1.0, 0.0, 0.0, 0.0]
    - [0.0, 1.0, 0.0, 0.0]
    - [0.0, 0.0, 1.0, 0.0]
    - [0.0, 0.0, 0.0, 1.0]
  # STARTING VALUES (datasheet-derived BMI085, inflated for vibration) - replace with your Allan variance result
  accelerometer_noise_density: {a.acc_nd}
  accelerometer_random_walk: {a.acc_rw}
  gyroscope_noise_density: {a.gyro_nd}
  gyroscope_random_walk: {a.gyro_rw}
  rostopic: {a.imu_topic}
  time_offset: 0.0
  update_rate: {a.imu_rate}
  model: "kalibr"
  Tw:
{I3}
  R_IMUtoGYRO:
{I3}
  Ta:
{I3}
  R_IMUtoACC:
{I3}
  Tg:
{Z3}
""")
    # base_link = IMU origin, FLU axes. camera_link(FLU, at infra1 origin) in base_link:
    M = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])   # FLU axes in optical axes
    p_cam_in_imu_opt = T_g_d[:3, 3]
    p_flu = M.T @ p_cam_in_imu_opt
    with open(os.path.join(a.out, 'base_to_camera.yaml'), 'w') as f:
        f.write(f'base_to_camera_xyz: [{p_flu[0]:.6f}, {p_flu[1]:.6f}, {p_flu[2]:.6f}]\n')
    print(f'baseline = {np.linalg.norm(T_2_1[:3, 3])*1000:.2f} mm, fx = {ci1.k[0]:.3f}, {ci1.width}x{ci1.height}')
    print('R depth->gyro =\n', T_g_d[:3, :3], '\n t =', T_g_d[:3, 3])
    print('wrote', a.out)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
