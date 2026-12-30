"""Navigation. Needs /mapping/voxel_grid + /map (mapping_node), TF map->base_link and goals.
navigation.yaml global_planner_mode: '2d' -> planner2d_node (persistent 2D map /map_global, fixed flight height, RViz 2D Goal Pose) | '3d' -> Level 9 3D planner
| 'rrt3d' -> planner_rrt_node (3D RRT-Connect over the whole explored area: flies over/under obstacles). navigation.voa.enabled -> voa_node.
explore:=true also starts explorer2d_node (2D frontier exploration; operator goals from RViz win). The local planner (3D map + moving tracks + glass avoidance) always runs."""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(ctx):
    share = get_package_share_directory('drone_three_planner'); cfg = os.path.join(share, 'config')
    nav = yaml.safe_load(open(os.path.join(cfg, 'navigation.yaml')))['navigation']
    mode = nav.get('global_planner_mode', '3d')
    if mode not in ('2d', '3d', 'rrt3d'):
        raise RuntimeError('navigation.global_planner_mode must be 2d, 3d or rrt3d, got %r' % mode)
    t = LaunchConfiguration('use_sim_time').perform(ctx) == 'true'
    p = [{'config_dir': cfg, 'use_sim_time': t}]
    exe = {'2d': 'planner2d_node', '3d': 'global_planner_node', 'rrt3d': 'planner_rrt_node'}[mode]
    out = [Node(package='drone_three_planner', executable=exe, name='global_planner', output='screen', parameters=p),
           Node(package='drone_three_planner', executable='local_planner_node', name='local_planner', output='screen', parameters=p)]
    if mode == 'rrt3d':                                                    # keep the 2D overview map /map_global for RViz (goal clicking); it plans nothing in this mode
        out.append(Node(package='drone_three_planner', executable='planner2d_node', name='map2d_global', output='screen', parameters=[dict(p[0], map_only=True)]))
    if nav.get('voa', {}).get('enabled', False):                           # obstacle distances in 72 direction slices (speed limit + PX4 collision prevention input)
        out.append(Node(package='drone_three_planner', executable='voa_node', name='voa', output='screen', parameters=p))
    if LaunchConfiguration('explore').perform(ctx) == 'true':
        if mode != '2d':
            raise RuntimeError('explore:=true needs global_planner_mode: 2d')
        out.append(Node(package='drone_three_planner', executable='explorer2d_node', name='explorer2d', output='screen', parameters=p))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('explore', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
