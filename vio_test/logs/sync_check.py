import rclpy, sys, statistics
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
class S(Node):
    def __init__(s):
        super().__init__('sync_check'); s.a=[]; s.b=[]
        s.create_subscription(Image,'/camera/camera/infra1/image_rect_raw',lambda m:s.a.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9),qos_profile_sensor_data)
        s.create_subscription(Image,'/camera2/camera2/depth/image_rect_raw',lambda m:s.b.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9),qos_profile_sensor_data)
rclpy.init(); n=S(); import time; t=time.time()
while time.time()-t<float(sys.argv[1]): rclpy.spin_once(n,timeout_sec=0.1)
d=[min((x-y for y in n.a), key=abs)*1e3 for x in n.b[5:]] if n.a else []
if d: print(f"frames cam1={len(n.a)} cam2={len(n.b)}  cam2-cam1 offset ms: median {statistics.median(d):.2f}  min {min(d):.2f}  max {max(d):.2f}  first10s/last: {statistics.median(d[:20]):.2f} / {statistics.median(d[-20:]):.2f}")
else: print("no data", len(n.a), len(n.b))
