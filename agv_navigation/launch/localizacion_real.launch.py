"""
LOCALIZACIÓN en el mapa real (maps/lab_real.yaml) con el LiDAR.

Levanta:
  - odom_tf_node    : odometría con encoders + IMU -> TF odom -> base_link   (por defecto)
    (o rf2o con  odom:=laser )
  - map_server      : publica el mapa real en /map
  - amcl            : compara /scan con /map -> TF map -> odom y /amcl_pose
  - lifecycle_manager: activa map_server y amcl solos

Requiere: micro-ROS agent y el bringup (LiDAR + URDF).
NO correr al mismo tiempo: mapeo_laser, odom_laser, odom_tf_node, mapa_anillo (también publica /map).

El AGV debe arrancar en el (0,0) mirando a 0° (donde empezó el mapeo).

IMPORTANTE: si al arrancar sale en rojo  "base_link" ... does not exist  de rf2o, rf2o no alcanzó
a leer dónde está montado el LiDAR y medirá el avance AL REVÉS. Cierra (Ctrl+C) y vuelve a lanzar.

Uso:
  ros2 launch agv_navigation localizacion_real.launch.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('agv_navigation')
    mapa = os.path.join(pkg, 'maps', 'lab_real.yaml')
    amcl_yaml = os.path.join(pkg, 'config', 'amcl_real.yaml')

    odom = LaunchConfiguration('odom')
    es_laser = IfCondition(PythonExpression(["'", odom, "' == 'laser'"]))
    es_enc = IfCondition(PythonExpression(["'", odom, "' == 'encoders'"]))

    return LaunchDescription([
        DeclareLaunchArgument('odom', default_value='encoders',
                              description="encoders = odom_tf_node (encoders + IMU), laser = rf2o"),
        # Odometría con encoders + IMU (por defecto): no depende de leer el montaje del LiDAR al arrancar
        Node(
            package='agv_navigation',
            executable='odom_tf_node',
            name='odom_tf_node',
            output='screen',
            # Probado en el AGV: girar a la izquierda daba ángulo negativo con +1 -> se invierte
            parameters=[{'signo_gyro': -1.0}],
            condition=es_enc,
        ),
        Node(
            condition=es_laser,
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            arguments=['--ros-args', '--log-level', 'rf2o_laser_odometry:=error'],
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
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': mapa, 'frame_id': 'map'}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[amcl_yaml],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localizacion',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': ['map_server', 'amcl'],
                'bond_timeout': 0.0,
            }],
        ),
    ])
