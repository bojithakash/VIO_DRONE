"""drone_three autonomy on top of the VIO: front-camera health, VIO adapter, 3D/2D mapping, moving-object perception, global (2D A*) + local (MPPI) planner,
VOA, optional explorer; and EITHER the PX4 bridge + mission manager (px4:=true) OR a goal relay for hand-carry tests (px4:=false).
All nodes read config_dir (run-time copy made by run_drone.sh; defaults to DRONE_THREE_CONFIG_DIR). Glass and sonar nodes do not exist in drone_1.5.2."""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

from drone152_bringup.frame_marker_node import make_urdf, sdf_to_urdf


def _nodes(ctx):
    cfg = LC('config_dir').perform(ctx) or os.environ.get('DRONE_THREE_CONFIG_DIR', '')
    if not os.path.isfile(os.path.join(cfg, 'navigation.yaml')):
        raise RuntimeError('config_dir %r has no navigation.yaml (run via run_drone.sh or pass config_dir:=)' % cfg)
    p = [{'config_dir': cfg}]
    sw = yaml.safe_load(open(os.path.join(cfg, 'drone_three.yaml')))['feature_switches']
    nav = yaml.safe_load(open(os.path.join(cfg, 'navigation.yaml')))['navigation']
    mode = nav.get('global_planner_mode', '2d')
    exe = {'2d': 'planner2d_node', '3d': 'global_planner_node', 'rrt3d': 'planner_rrt_node'}[mode]
    n = lambda pkg, ex, name, params=p, **kw: Node(package=pkg, executable=ex, name=name, output='screen', parameters=params, **kw)
    out = [n('drone152_bringup', 'front_health_node', 'front_camera_health'),
           n('drone152_bringup', 'vio_adapter_node', 'vio_adapter', params=[{}]),
           n('drone_three_mapping', 'mapping_node', 'mapping_node'),
           n('drone_three_planner', exe, 'global_planner'),
           n('drone_three_planner', 'local_planner_node', 'local_planner'),
           ]
    # Drone body for RViz: YOUR SDF (config/drone_model.sdf) if present, else the temporary X-quad. FLOOR_Z = -0.105 (map z=0 is the base_link start height);
    # the SDF is dropped by dz so its lowest point (the landing legs, ~-0.072 in the SDF frame) rests on that floor. The SDF's own sensors/cameras are never used.
    sdf = os.path.join(cfg, 'drone_model.sdf')
    if os.path.exists(sdf):
        urdf = sdf_to_urdf(sdf, dz=float(os.environ.get('DRONE_MODEL_DZ', '-0.033')))
    else:
        out.append(n('drone152_bringup', 'frame_marker_node', 'drone_frame_marker'))
        urdf = make_urdf(yaml.safe_load(open(os.path.join(cfg, 'drone_three.yaml')))['airframe'])
    out.append(Node(package='robot_state_publisher', executable='robot_state_publisher', name='drone_frame_rsp', output='log', parameters=[{'robot_description': urdf}]))
    if sw.get('use_dynamic_obstacle_avoidance', True):
        out.append(n('drone_three_perception', 'perception_node', 'perception_node'))
    if mode == 'rrt3d':
        out.append(Node(package='drone_three_planner', executable='planner2d_node', name='map2d_global', output='screen', parameters=[dict(p[0], map_only=True)]))
    if nav.get('voa', {}).get('enabled', False):
        out.append(n('drone_three_planner', 'voa_node', 'voa'))
    if LC('explore').perform(ctx) == 'true':
        if mode != '2d':
            raise RuntimeError('explore:=true needs global_planner_mode: 2d')
        out.append(n('drone_three_planner', 'explorer2d_node', 'explorer2d'))
    if LC('px4').perform(ctx) == 'true':
        out.append(n('drone_three_px4_bridge', 'px4_bridge_node', 'px4_bridge'))
        out.append(n('drone152_bringup', 'ekf_origin_node', 'ekf_origin', params=[{}]))        # vision-only EKF2 needs a global origin (once; then quiet)
        out.append(n('drone152_bringup', 'hflow_monitor_node', 'hflow_monitor', params=[{}]))      # passive: bottom optical-flow module is wired to the Pixhawk
        out.append(n('drone_three_mission_manager', 'mission_manager_node', 'mission_manager',
                     params=[{'config_dir': cfg, 'autostart_on_goal': LC('autostart_on_goal').perform(ctx) == 'true'}]))
    else:
        out.append(n('drone152_bringup', 'goal_relay_node', 'goal_relay'))
    out.append(n('drone152_bringup', 'map_viz_node', 'map_viz', params=[{}]))        # RViz only: /map plane lowered from the body frame to the floor
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=''),
        DeclareLaunchArgument('px4', default_value='false', description='true: px4_bridge + mission_manager (needs the XRCE link to the Pixhawk); false: hand-carry mode with a goal relay'),
        DeclareLaunchArgument('autostart_on_goal', default_value='false', description='true: an RViz goal also requests arm+takeoff. KEEP false on hardware'),
        DeclareLaunchArgument('explore', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
