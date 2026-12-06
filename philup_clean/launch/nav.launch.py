from launch import LaunchDescription
from launch_ros.actions import Node
import os

MAP_DIR = os.path.expanduser('~/ros2_ws/src/philup_clean/map')
# map_keepout (planner output, ramp painted as a wall), but only if made from the
# current map, so a fresh SLAM map never gets an old ramp
_keep, _map = (os.path.join(MAP_DIR, n + '.pgm') for n in ('map_keepout', 'map'))
_fresh = os.path.exists(_keep) and os.path.exists(_map) and os.path.getmtime(_keep) >= os.path.getmtime(_map)
MAP_YAML = os.path.join(MAP_DIR, ('map_keepout' if _fresh else 'map') + '.yaml')
print(f'[nav.launch] using map: {MAP_YAML}')
AMCL_PARAMS = os.path.expanduser('~/ros2_ws/src/philup_clean/config/amcl_params.yaml')
NAV2_PARAMS = os.path.expanduser('~/ros2_ws/src/philup_clean/config/nav2_params.yaml')

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[{'yaml_filename': MAP_YAML, 'use_sim_time': False}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            parameters=[AMCL_PARAMS],
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_nav',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'map_server',
                    'amcl',
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'waypoint_follower',
                ],
            }],
        ),
    ])
