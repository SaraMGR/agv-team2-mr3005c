"""
Odometría con el LiDAR (rf2o_laser_odometry) para navegacion_astar.

Publica /odom_rf2o (nav_msgs/Odometry). NO publica TF (publish_tf=False) para no chocar con
odom_tf_node ni con ningún otro nodo.

Requiere que ya esté corriendo agv_bringup.launch.py (LiDAR /scan y TF base_link -> laser).

Uso:
  ros2 launch agv_navigation odom_laser.launch.py
Y en navegacion_astar:
  ros2 run agv_navigation navegacion_astar --ros-args -p usar_odom_laser:=true
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom_rf2o',
                'publish_tf': False,
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom_laser',
                'init_pose_from_topic': '',
                'freq': 20.0,
            }],
        ),
    ])
