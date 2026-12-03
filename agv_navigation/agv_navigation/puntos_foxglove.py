#!/usr/bin/env python3
"""
Guardar PUNTOS DE INTERÉS dando clic en el mapa de Foxglove (sin mover el AGV).

Requiere que el mapa esté publicado en /map (localizacion_real.launch.py, o solo el map_server).
En Foxglove, panel 3D con Fixed frame = map:
  - Herramienta "Publish pose" (flecha): clic donde va el punto y ARRASTRA hacia donde debe mirar
    el AGV -> publica /goal_pose -> aquí te pide el nombre y lo guarda con x, y y ángulo.
  - Herramienta "Publish point": clic en un punto -> publica /clicked_point -> se guarda con ángulo 0
    (para esquinas y cruces, donde el ángulo no importa).
Los puntos van al mismo archivo que teleop_puntos:
  ~/ros2_ws/src/agv_navigation/config/puntos.yaml   (si repites un nombre, se reemplaza)

Uso:
  ros2 run agv_navigation puntos_foxglove
"""
import math
import os
import queue
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PointStamped

from agv_navigation.teleop_puntos import ARCHIVO_DEF, leer_puntos, escribir_puntos


class PuntosFoxglove(Node):
    def __init__(self):
        super().__init__('puntos_foxglove')
        self.declare_parameter('archivo_puntos', ARCHIVO_DEF)
        self.ruta = os.path.expanduser(str(self.get_parameter('archivo_puntos').value))
        self.cola = queue.Queue()
        self.create_subscription(PoseStamped, '/goal_pose', self.pose_cb, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.punto_cb, 10)

    def pose_cb(self, msg):
        q = msg.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.cola.put((msg.pose.position.x, msg.pose.position.y, yaw, True))

    def punto_cb(self, msg):
        self.cola.put((msg.point.x, msg.point.y, 0.0, False))


def main(args=None):
    rclpy.init(args=args)
    nodo = PuntosFoxglove()
    hilo = threading.Thread(target=rclpy.spin, args=(nodo,), daemon=True)
    hilo.start()
    print(__doc__)
    print(f'Esperando clics en Foxglove... (Ctrl+C para salir)\n')
    try:
        while rclpy.ok():
            try:
                x, y, yaw, con_ang = nodo.cola.get(timeout=0.5)
            except queue.Empty:
                continue
            ang = f'ángulo={yaw:.1f}°' if con_ang else '(sin ángulo)'
            print(f'\nClic en x={x:.3f}  y={y:.3f}  {ang}')
            nombre = input('Nombre del punto (Enter vacío = descartar): ').strip().replace(' ', '_')
            if not nombre:
                print('Descartado.')
                continue
            puntos = leer_puntos(nodo.ruta)
            puntos[nombre] = (x, y, yaw)
            escribir_puntos(nodo.ruta, puntos)
            print(f'Guardado "{nombre}" = ({x:.3f}, {y:.3f}, {yaw:.1f}°)')
            print('Puntos:', ', '.join(puntos.keys()))
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
