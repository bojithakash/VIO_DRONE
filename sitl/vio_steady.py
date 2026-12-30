#!/usr/bin/env python3
"""SITL start-up gate: returns once VIO has been tracking for STEADY s without a LOST (argv: STEADY TIMEOUT). Exit 1 on timeout."""
import json, sys, time
import rclpy
from std_msgs.msg import String
steady, limit = float(sys.argv[1]), float(sys.argv[2])
rclpy.init(); n = rclpy.create_node('vio_steady'); s = {'since': None, 'state': 'no /vio/status'}
def cb(m):
    s['state'] = json.loads(m.data)['state']
    if s['state'] in ('LOST', 'INITIALIZING'): s['since'] = None
    elif s['since'] is None and s['state'] == 'OK': s['since'] = time.time()
n.create_subscription(String, '/vio/status', cb, 10); t0 = time.time()
while time.time() - t0 < limit:
    rclpy.spin_once(n, timeout_sec=0.1)
    if s['since'] and s['state'] == 'OK' and time.time() - s['since'] > steady: print('[vio] steady after %.0f s' % (time.time() - t0)); sys.exit(0)
print('[vio] NOT steady after %.0f s (state %s): check sitl/run/p_vio.out before flying' % (limit, s['state'])); sys.exit(1)
