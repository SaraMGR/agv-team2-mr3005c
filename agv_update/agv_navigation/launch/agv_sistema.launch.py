"""
Todo el AGV menos la navegación (3-dic).

  ros2 launch agv_navigation agv_sistema.launch.py
  ros2 launch agv_navigation agv_sistema.launch.py aws:=false        # sin enlace a AWS
  ros2 launch agv_navigation agv_sistema.launch.py telemetria:=false # sin MQTT para el dashboard

Arranca:
  - apriltag_alineacion  (necesita la cámara publicando /image_raw)
  - mapa_anillo          (/map para A*)
  - lector_rfid          (MFRC522, estación 2)
  - telemetria_mqtt      (pose + eventos -> HiveMQ -> dashboard)
  - enlace_aws           (estado -> AWS IoT y copia en HiveMQ)
  - camara_web           (video de la alineación en http://<IP>:8081/stream.mjpg)

La navegación va en otra terminal porque tiene el menú de estaciones:
  ros2 run agv_navigation navegacion_astar --ros-args --params-file ~/rutas_agv.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodo(ejecutable, condicion=None):
    return Node(package='agv_navigation', executable=ejecutable, name=None, output='screen',
                emulate_tty=True, condition=IfCondition(LaunchConfiguration(condicion)) if condicion else None)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('aws', default_value='true', description='Correr enlace_aws'),
        DeclareLaunchArgument('telemetria', default_value='true', description='Correr telemetria_mqtt'),
        DeclareLaunchArgument('rfid', default_value='true', description='Correr lector_rfid'),
        DeclareLaunchArgument('camara_web', default_value='true', description='Video de la alineación para el dashboard'),
        nodo('apriltag_alineacion'),
        nodo('mapa_anillo'),
        nodo('lector_rfid', 'rfid'),
        nodo('telemetria_mqtt', 'telemetria'),
        nodo('enlace_aws', 'aws'),
        nodo('camara_web', 'camara_web'),
    ])
