#!/usr/bin/env python3
"""SITL only: the sim equivalent of 'pick the drone up and move it a little' that vio_test's OpenVINS initialisation needs (its README: it starts when the drone is lifted / moved after a still period).
A 'hand' holds the drone level (feedback on Gazebo's ground truth, sim time), lifts it 0.35 m, moves it a little forward / sideways and puts it back where it was. The earlier version was a fixed sequence of
pushes timed on the wall clock: with a real-time factor < 1 it sometimes threw the drone on its back.
usage: vio_kick.py <world> [model=drone_three] [weight_N]"""
import math, sys, threading, time
from gz.transport13 import Node
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.odometry_pb2 import Odometry

world = sys.argv[1]; model = sys.argv[2] if len(sys.argv) > 2 else 'drone_three'; W = float(sys.argv[3]) if len(sys.argv) > 3 else 14.715
M = W / 9.81; LINK = model + '::base_link'; node = Node(); lock = threading.Lock(); od = [None]
pub = node.advertise('/world/%s/wrench/persistent' % world, EntityWrench); clr = node.advertise('/world/%s/wrench/clear' % world, Entity)


def on_odom(m):
    with lock: od[0] = (m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m)


node.subscribe(Odometry, '/model/%s/odometry' % model, on_odom)
applied = [0.0] * 6


def wrench(w):                                                        # persistent wrenches ADD UP: send only the change
    m = EntityWrench(); m.entity.name = LINK; m.entity.type = Entity.LINK; d = [a - b for a, b in zip(w, applied)]; applied[:] = w
    m.wrench.force.x, m.wrench.force.y, m.wrench.force.z, m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z = d
    pub.publish(m)


def state():
    with lock: return od[0]


PATH = [(0.0, 0, 0, 0), (1.0, 0, 0, .35), (1.8, .20, 0, .35), (2.6, .20, .12, .40), (3.4, 0, 0, .35), (4.4, 0, 0, 0.02), (4.8, 0, 0, 0.0)]     # t [sim s], offset forward / left / up [m]


def target(t):
    for a, b in zip(PATH, PATH[1:]):
        if t <= b[0]:
            u = (t - a[0]) / (b[0] - a[0]); u = u * u * (3 - 2 * u); return [p + u * (q - p) for p, q in zip(a[1:], b[1:])]
    return list(PATH[-1][1:])


t0 = time.time()
while state() is None or time.time() - t0 < 1.0:
    if time.time() - t0 > 20: sys.exit('[kick] no odometry from Gazebo')
    time.sleep(0.02)
T0, m0 = state(); p0 = m0.pose.position; q0 = m0.pose.orientation; yaw = math.atan2(2 * (q0.w * q0.z + q0.x * q0.y), 1 - 2 * (q0.y ** 2 + q0.z ** 2)); x0, y0, z0 = p0.x, p0.y, p0.z
last = None; wall = time.time()
while time.time() - wall < 40:
    t, m = state()
    if last is not None and t - last[0] < 0.018: time.sleep(0.001); continue
    p, q = m.pose.position, m.pose.orientation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)); pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))); yw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    dy = math.atan2(math.sin(yw - yaw), math.cos(yw - yaw)); cur = (t, p.x, p.y, p.z, roll, pitch, dy)
    if last is None: last = cur; continue
    dt = t - last[0]; v = [(a - b) / dt for a, b in zip(cur[1:], last[1:])]; last = cur; s = t - T0
    if s > PATH[-1][0]: break
    fx, fy, fz = target(s); gx, gy, gz = x0 + fx * math.cos(yaw) - fy * math.sin(yaw), y0 + fx * math.sin(yaw) + fy * math.cos(yaw), z0 + fz
    lim = lambda a, b: max(-b, min(b, a))
    F = [M * lim(16 * (g - c) - 8 * u, 4) for g, c, u in ((gx, p.x, v[0]), (gy, p.y, v[1]), (gz, p.z, v[2]))]; F[2] += W * min(1.0, s / 0.3)
    bx, by = -(0.35 * roll + 0.06 * v[3]), -(0.6 * pitch + 0.10 * v[4])                                 # level the body (roll, pitch about the yawed axes)
    wrench(F + [lim(bx * math.cos(yw) - by * math.sin(yw), .5), lim(bx * math.sin(yw) + by * math.cos(yw), .5), lim(-(0.5 * dy + 0.1 * v[5]), .3)])
e = Entity(); e.name = LINK; e.type = Entity.LINK
for _ in range(3): clr.publish(e); time.sleep(0.05)
time.sleep(1.0); _, m = state(); q = m.pose.orientation; up = 1 - 2 * (q.x ** 2 + q.y ** 2)
print('[kick] %s: moved %.2f m from the start, height change %+.2f m' % ('done, upright' if up > 0.98 else 'DRONE IS NOT UPRIGHT', math.hypot(m.pose.position.x - x0, m.pose.position.y - y0), m.pose.position.z - z0), flush=True)
sys.exit(0 if up > 0.98 else 1)
