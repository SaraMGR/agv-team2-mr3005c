import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'agv_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Incluir archivos launch, urdf y config
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='Paquete de sensores, visualización y navegación del AGV',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perimetro_lidar = agv_navigation.perimetro_lidar:main',
            'apriltag_alineacion = agv_navigation.apriltag_alineacion:main',
            'mapa_anillo = agv_navigation.mapa_anillo:main',
            'salida_inicial = agv_navigation.salida_inicial:main',
            'navegacion_astar = agv_navigation.navegacion_astar:main',
            'calibrar_distancia = agv_navigation.calibrar_distancia:main',
            'lector_rfid = agv_navigation.lector_rfid:main',
            'calibrar_giro = agv_navigation.calibrar_giro:main',
            'odom_tf_node = agv_navigation.odom_tf_node:main',
            'teleop_agv = agv_navigation.teleop_agv:main',
            'teleop_recto = agv_navigation.teleop_recto:main',
            'teleop_puntos = agv_navigation.teleop_puntos:main',
            'puntos_foxglove = agv_navigation.puntos_foxglove:main',
            'telemetria_mqtt = agv_navigation.telemetria_mqtt:main',
            'enlace_aws = agv_navigation.enlace_aws:main',
        ],
    },
)
