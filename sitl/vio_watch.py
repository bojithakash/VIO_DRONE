#!/usr/bin/env python3
"""SITL helper: prints /vio/status once a second for N seconds. usage: vio_watch.py [seconds]"""
import json, sys, time, rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); n = Node('vio_watch'); last = [None]
n.create_subscription(String, '/vio/status', lambda m: last.__setitem__(0, json.loads(m.data)), 10)
t0 = time.time(); nxt = 0
while time.time() - t0 < float(sys.argv[1] if len(sys.argv) > 1 else 10):
    rclpy.spin_once(n, timeout_sec=0.2)
    if time.time() - t0 >= nxt and last[0]:
        d = last[0]; nxt += 1.0
        print('%5.1fs %-12s valid=%-5s feat=%-4s odom=%sHz | %s' % (time.time() - t0, d.get('state'), d.get('valid'), d.get('features'), d.get('odom_rate_hz'), d.get('reason')), flush=True)
