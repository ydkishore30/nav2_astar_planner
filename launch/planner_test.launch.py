import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('nav2_astar_planner')
    map_yaml = os.path.join(pkg, 'maps', 'test_map.yaml')
    params = os.path.join(pkg, 'config', 'planner.yaml')

    return LaunchDescription([
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[{'yaml_filename': map_yaml}]),

        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),

        Node(package='tf2_ros', executable='static_transform_publisher', name='robot_pose',
             arguments=['--x', '-1.5', '--y', '0.0',
                        '--frame-id', 'map', '--child-frame-id', 'base_link']),

        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_planner', output='screen',
             parameters=[{'autostart': True,
                          'node_names': ['map_server', 'planner_server']}]),
    ])