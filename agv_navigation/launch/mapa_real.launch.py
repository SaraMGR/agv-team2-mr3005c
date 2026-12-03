"""
Publica el mapa REAL del LiDAR (maps/lab_real.yaml) en /map para navegacion_astar (en lugar de mapa_anillo).

Uso:
  ros2 launch agv_navigation mapa_real.launch.py
NO correr al mismo tiempo mapa_anillo ni localizacion_real (también publican /map).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    mapa = os.path.join(get_package_share_directory('agv_navigation'), 'maps', 'lab_real.yaml')
    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': mapa, 'frame_id': 'map'}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_mapa',
            output='screen',
            parameters=[{'autostart': True, 'node_names': ['map_server'], 'bond_timeout': 0.0}],
        ),
    ])
