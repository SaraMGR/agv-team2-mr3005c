"""
MAPEO del cuarto con odometría del LiDAR (rf2o) + slam_toolbox.

La odometría (TF odom -> base_link) la da rf2o comparando escaneos: no depende de la IMU
(que va lenta) ni de la convención de ángulos de los encoders.

Requiere: micro-ROS agent (para mover el robot con teleop) y agv_bringup.launch.py (LiDAR + URDF).
NO correr al mismo tiempo: odom_tf_node, mapeo.launch.py, localizacion.launch.py, mapa_anillo,
odom_laser.launch.py ni navegacion_astar.

Uso:
  ros2 launch agv_navigation mapeo_laser.launch.py
Guardar:
  ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/agv_navigation/maps/lab
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_agv = get_package_share_directory('agv_navigation')
    pkg_slam = get_package_share_directory('slam_toolbox')
    slam_yaml = os.path.join(pkg_agv, 'config', 'slam_mapeo.yaml')

    return LaunchDescription([
        # Odometría del LiDAR: publica el TF odom -> base_link
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom_rf2o',
                'publish_tf': True,
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 20.0,
            }],
        ),
        # SLAM: dibuja el mapa en /map
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_slam, 'launch', 'online_async_launch.py')
            ),
            launch_arguments={
                'slam_params_file': slam_yaml,
                'use_sim_time': 'false',
            }.items(),
        ),
    ])
