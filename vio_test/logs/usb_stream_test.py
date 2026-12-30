"""Per-stream rate / jitter / drops / data rate for every RealSense topic seen. usage: usb_stream_test.py SECONDS"""
import rclpy, sys, time, statistics, json
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, PointCloud2
# bytes per pixel actually carried over USB (colour travels as YUYV 2 B/px; librealsense converts to RGB8 on the host)
USB_BPP = {'16UC1': 2, 'mono16': 2, 'mono8': 1, 'rgb8': 2, 'bgr8': 2}
TOPICS = []
for cam, ns in (('D435i', '/camera/camera'), ('D435', '/camera2/camera2')):
    for s in ('infra1/image_rect_raw', 'infra2/image_rect_raw', 'depth/image_rect_raw', 'color/image_raw'):
        TOPICS.append((cam, f'{ns}/{s}', Image))
    TOPICS.append((cam, f'{ns}/imu', Imu)); TOPICS.append((cam, f'{ns}/depth/color/points', PointCloud2))
class T(Node):
    def __init__(s):
        super().__init__('usb_stream_test'); s.d = {}
        for cam, t, ty in TOPICS:
            s.d[t] = dict(cam=cam, n=0, ros_bytes=0, usb_bytes=0, stamps=[], arr=[], info='')
            s.create_subscription(ty, t, lambda m, t=t: s.cb(t, m), qos_profile_sensor_data)
    def cb(s, t, m):
        e = s.d[t]; e['n'] += 1; e['stamps'].append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); e['arr'].append(time.monotonic())
        if isinstance(m, Image):
            e['ros_bytes'] += len(m.data); e['usb_bytes'] += m.width * m.height * USB_BPP.get(m.encoding, 2); e['info'] = f'{m.width}x{m.height} {m.encoding}'
        elif isinstance(m, Imu):
            e['ros_bytes'] += 300; e['usb_bytes'] += 32; e['info'] = 'gyro+accel (united)'
        else:
            e['ros_bytes'] += len(m.data); e['info'] = f'{m.width * m.height} pts (host-computed, no USB)'
rclpy.init(); n = T(); dur = float(sys.argv[1]); t0 = time.monotonic()
while time.monotonic() - t0 < dur: rclpy.spin_once(n, timeout_sec=0.05)
out = []
for t, e in n.d.items():
    if e['n'] < 3: continue
    st = e['stamps']; dt = [b - a for a, b in zip(st, st[1:])]; med = statistics.median(dt)
    span = st[-1] - st[0]; hz = (len(st) - 1) / span if span > 0 else 0
    gaps = sum(1 for x in dt if x > 1.5 * med); missing = sum(round(x / med) - 1 for x in dt if x > 1.5 * med)
    lat = None
    out.append(dict(cam=e['cam'], topic=t, fmt=e['info'], hz=round(hz, 2), dt_med_ms=round(med * 1e3, 2),
                    dt_max_ms=round(max(dt) * 1e3, 2), jitter_ms=round(statistics.pstdev(dt) * 1e3, 3),
                    gaps=gaps, missing_frames=missing, delivered_pct=round(100 * len(st) / (len(st) + missing), 2),
                    usb_MBps=round(e['usb_bytes'] / span / 1e6, 2) if span else 0, ros_MBps=round(e['ros_bytes'] / span / 1e6, 2) if span else 0))
print(json.dumps(out))
