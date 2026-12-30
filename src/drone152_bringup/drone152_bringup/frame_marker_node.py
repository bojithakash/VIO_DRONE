"""TEMPORARY drone body for RViz (until the SDF is supplied): X-quad drawn from config/drone_three.yaml `airframe` (single source with the planner footprint),
attached to base_link (FLU, origin = centre). Publishes /drone_frame (MarkerArray, latched). Replace this node with a robot_state_publisher + URDF from the SDF later."""
import math, os
import rclpy, yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point


def build(a, frame='base_link', draw_body=True):
    d_p, h_p = a['propeller_diameter_m'], a['propeller_height_above_arm_m']
    r_m = a['tip_to_tip_m'] / 2.0 - d_p / 2.0                                      # motor distance from the centre
    ms = []

    def mk(i, typ, ns):
        m = Marker(); m.header.frame_id = frame; m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
        m.pose.orientation.w = 1.0; m.frame_locked = True
        return m

    def col(m, r, g, b, al): m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, al
    b = mk(0, Marker.CUBE, 'body'); b.scale.x, b.scale.y, b.scale.z = 0.14, 0.14, 0.04; col(b, 0.15, 0.15, 0.17, 1.0); ms.append(b)
    for k, (sx, sy, nm) in enumerate(((1, -1, 'front_right'), (-1, 1, 'rear_left'), (1, 1, 'front_left'), (-1, -1, 'rear_right'))):
        x, y = sx * r_m / math.sqrt(2), sy * r_m / math.sqrt(2)
        arm = mk(k, Marker.LINE_LIST, 'arms'); arm.scale.x = 0.014; col(arm, 0.3, 0.3, 0.33, 1.0)
        arm.points = [Point(x=0.0, y=0.0, z=0.0), Point(x=x, y=y, z=0.0)]; ms.append(arm)
        mo = mk(k, Marker.CYLINDER, 'motors'); mo.pose.position.x, mo.pose.position.y, mo.pose.position.z = x, y, 0.02
        mo.scale.x = mo.scale.y = 0.035; mo.scale.z = 0.04; col(mo, 0.8, 0.2, 0.2, 1.0) if sx > 0 else col(mo, 0.2, 0.2, 0.2, 1.0); ms.append(mo)
        pr = mk(k, Marker.CYLINDER, 'props'); pr.pose.position.x, pr.pose.position.y, pr.pose.position.z = x, y, h_p
        pr.scale.x = pr.scale.y = d_p; pr.scale.z = 0.004; col(pr, 0.4, 0.7, 1.0, 0.45); ms.append(pr)
    ring = mk(0, Marker.LINE_STRIP, 'footprint'); ring.scale.x = 0.006; col(ring, 1.0, 0.8, 0.0, 0.9)                        # planner footprint (tip-to-tip circle)
    R = a['tip_to_tip_m'] / 2.0
    ring.points = [Point(x=R * math.cos(t * math.pi / 32), y=R * math.sin(t * math.pi / 32), z=h_p) for t in range(65)]; ms.append(ring)
    ar = mk(0, Marker.ARROW, 'forward'); ar.scale.x, ar.scale.y, ar.scale.z = 0.30, 0.025, 0.04; col(ar, 0.1, 0.9, 0.2, 1.0); ms.append(ar)   # nose = +x (front camera side)
    return ms


class FrameMarker(Node):
    def __init__(self):
        super().__init__('drone_frame_marker')
        self.declare_parameter('config_dir', os.environ.get('DRONE_THREE_CONFIG_DIR', ''))
        d = self.get_parameter('config_dir').value
        a = yaml.safe_load(open(os.path.join(d, 'drone_three.yaml')))['airframe']
        self.pub = self.create_publisher(MarkerArray, '/drone_frame', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.msg = MarkerArray(markers=build(a))
        self.create_timer(1.0, lambda: self.pub.publish(self.msg))
        self.get_logger().info('temporary drone frame: tip-to-tip %.0f mm' % (1000 * a['tip_to_tip_m']))


def main():
    rclpy.init(); n = FrameMarker()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass


def make_urdf(a):
    """TEMPORARY URDF of the same X-quad (all links fixed to base_link), for robot_state_publisher + RViz RobotModel. Replace with the URDF made from the SDF."""
    d_p, h_p = a['propeller_diameter_m'], a['propeller_height_above_arm_m']
    r_m = a['tip_to_tip_m'] / 2.0 - d_p / 2.0
    L = ['<?xml version="1.0"?>', '<robot name="drone_temp">',
         '<material name="body"><color rgba="0.15 0.15 0.17 1"/></material><material name="arm"><color rgba="0.35 0.35 0.38 1"/></material>',
         '<material name="front"><color rgba="0.85 0.15 0.15 1"/></material><material name="rear"><color rgba="0.2 0.2 0.2 1"/></material><material name="prop"><color rgba="0.4 0.7 1.0 0.5"/></material>',
         '<link name="base_link"><visual><geometry><box size="0.14 0.14 0.04"/></geometry><material name="body"/></visual></link>']
    for nm, sx, sy in (('front_right', 1, -1), ('rear_left', -1, 1), ('front_left', 1, 1), ('rear_right', -1, -1)):
        x, y = sx * r_m / math.sqrt(2), sy * r_m / math.sqrt(2); yaw = math.atan2(y, x)
        L.append('<link name="arm_%s"><visual><origin xyz="%.4f 0 0"/><geometry><box size="%.4f 0.014 0.012"/></geometry><material name="arm"/></visual></link>' % (nm, r_m / 2, r_m))
        L.append('<joint name="j_arm_%s" type="fixed"><parent link="base_link"/><child link="arm_%s"/><origin xyz="0 0 0" rpy="0 0 %.5f"/></joint>' % (nm, nm, yaw))
        L.append('<link name="motor_%s"><visual><geometry><cylinder radius="0.0175" length="0.04"/></geometry><material name="%s"/></visual></link>' % (nm, 'front' if sx > 0 else 'rear'))
        L.append('<joint name="j_motor_%s" type="fixed"><parent link="base_link"/><child link="motor_%s"/><origin xyz="%.4f %.4f 0.02"/></joint>' % (nm, nm, x, y))
        L.append('<link name="prop_%s"><visual><geometry><cylinder radius="%.4f" length="0.004"/></geometry><material name="prop"/></visual></link>' % (nm, d_p / 2))
        L.append('<joint name="j_prop_%s" type="fixed"><parent link="base_link"/><child link="prop_%s"/><origin xyz="%.4f %.4f %.4f"/></joint>' % (nm, nm, x, y, h_p))
    L.append('<link name="nose"><visual><origin xyz="0.09 0 0"/><geometry><box size="0.06 0.03 0.03"/></geometry><material name="front"/></visual></link>')
    L.append('<joint name="j_nose" type="fixed"><parent link="base_link"/><child link="nose"/><origin xyz="0 0 0"/></joint></robot>')
    return '\n'.join(L)


def sdf_to_urdf(sdf_path, dz=0.0):
    """URDF of the user's drone SDF (box / cylinder visuals only, as in that file) for robot_state_publisher + RViz RobotModel. Every link hangs off base_link by a FIXED joint at the
    link's SDF pose (rotor joints are made fixed: the model is only displayed). Cameras / sensors in an SDF are ignored - none are drawn or used."""
    import xml.etree.ElementTree as ET
    model = ET.parse(sdf_path).getroot().find('model')

    def pose(t):
        v = [float(x) for x in t.split()] if t and t.strip() else [0.0] * 6
        return 'xyz="%.6f %.6f %.6f" rpy="%.7f %.7f %.7f"' % tuple((v + [0.0] * 6)[:6])

    L = ['<?xml version="1.0"?>', '<robot name="%s">' % model.get('name', 'drone'), '<link name="base_link"/>']          # base_link = the VIO body frame (D435i IMU); the SDF hangs off it
    n = 0
    ren = lambda nm: 'sdf_' + nm
    for link in model.findall('link'):
        name = ren(link.get('name')); L.append('<link name="%s">' % name)
        for vis in link.findall('visual'):
            g = vis.find('geometry'); shape = None
            if g.find('box') is not None:
                shape = '<box size="%s"/>' % g.find('box/size').text.strip()
            elif g.find('cylinder') is not None:
                shape = '<cylinder radius="%s" length="%s"/>' % (g.findtext('cylinder/radius').strip(), g.findtext('cylinder/length').strip())
            if shape is None:
                continue
            col = (vis.findtext('material/diffuse') or '0.6 0.6 0.6 1').strip(); n += 1
            L.append('<visual><origin %s/><geometry>%s</geometry><material name="m%d"><color rgba="%s"/></material></visual>' % (pose(vis.findtext('pose')), shape, n, col))
        L.append('</link>')
    L.append('<joint name="fixed_sdf_root" type="fixed"><parent link="base_link"/><child link="sdf_base_link"/><origin xyz="0 0 %.4f" rpy="0 0 0"/></joint>' % dz)
    for link in model.findall('link'):
        if link.get('name') != 'base_link':
            L.append('<joint name="fixed_%s" type="fixed"><parent link="sdf_base_link"/><child link="%s"/><origin %s/></joint>' % (link.get('name'), ren(link.get('name')), pose(link.findtext('pose'))))
    L.append('</robot>')
    return '\n'.join(L)
