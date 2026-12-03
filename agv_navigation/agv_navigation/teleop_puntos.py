#!/usr/bin/env python3
"""
Teleop para GUARDAR PUNTOS DE INTERÉS en el mapa real (necesita localizacion_real.launch.py corriendo).

Mueves el AGV igual que con teleop_recto y, cuando está en el punto que quieres:
  g : GUARDAR este punto (te pide un nombre; guarda x, y y ángulo del mapa)
  p : mostrar dónde estoy ahora (x, y, ángulo)
  l : listar los puntos guardados
  w/s : avanzar / retroceder recto     a/d : girar izquierda / derecha
  espacio o x : DETENER                 + / - : más / menos velocidad
  q : salir (detiene el robot)

La pose sale de AMCL (TF map -> base_link): x, y en metros y ángulo en grados
(0° = el +X del mapa, positivo = girando a la izquierda).
Los puntos se guardan en: ~/ros2_ws/src/agv_navigation/config/puntos.yaml
(si repites un nombre, se reemplaza).
"""
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from agv_navigation.teleop_recto import TeleopRecto


ARCHIVO_DEF = os.path.expanduser('~/ros2_ws/src/agv_navigation/config/puntos.yaml')


def leer_puntos(ruta):
    """Lee el YAML sencillo que escribe este programa: nombre: {x: .., y: .., yaw: ..}"""
    puntos = {}
    if not os.path.exists(ruta):
        return puntos
    with open(ruta) as f:
        for linea in f:
            linea = linea.strip()
            if not linea or linea.startswith('#') or ':' not in linea or '{' not in linea:
                continue
            nombre, resto = linea.split(':', 1)
            vals = {}
            for parte in resto.strip().strip('{}').split(','):
                if ':' in parte:
                    k, v = parte.split(':')
                    vals[k.strip()] = float(v)
            if {'x', 'y', 'yaw'} <= vals.keys():
                puntos[nombre.strip()] = (vals['x'], vals['y'], vals['yaw'])
    return puntos


def escribir_puntos(ruta, puntos):
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, 'w') as f:
        f.write('# Puntos de interés en el mapa real (lab_real). x, y en metros; yaw en grados.\n')
        f.write('# Lo escribe teleop_puntos. Puedes editarlo a mano.\n')
        for n, (x, y, yaw) in puntos.items():
            f.write(f'{n}: {{x: {x:.3f}, y: {y:.3f}, yaw: {yaw:.1f}}}\n')


class TeleopPuntos(TeleopRecto):
    def __init__(self):
        super().__init__()
        self.declare_parameter('archivo_puntos', ARCHIVO_DEF)
        self.ruta = os.path.expanduser(str(self.get_parameter('archivo_puntos').value))
        self.puntos = leer_puntos(self.ruta)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def pose_mapa(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception as e:   # noqa: BLE001
            print(f'\r[!] Aún no hay pose en el mapa (¿corre localizacion_real?): {e}\r', flush=True)
            return None
        tr, q = t.transform.translation, t.transform.rotation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        return tr.x, tr.y, yaw


def leer_teclado(nodo):
    fd = sys.stdin.fileno()
    viejo = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok() and not nodo.salir:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            c = sys.stdin.read(1)
            cl = c.lower()
            if cl == 'w':
                nodo.cambiar_modo('ADELANTE')
            elif cl == 's':
                nodo.cambiar_modo('ATRAS')
            elif cl == 'a':
                nodo.cambiar_modo('IZQ')
            elif cl == 'd':
                nodo.cambiar_modo('DER')
            elif c in (' ', 'x', 'X'):
                nodo.cambiar_modo('PARADO')
            elif c == '+':
                nodo.pwm_avance = min(nodo.pwm_avance + 5, 150)
                print(f'\rVelocidad de avance: {nodo.pwm_avance}        \r', end='', flush=True)
            elif c == '-':
                nodo.pwm_avance = max(nodo.pwm_avance - 5, 56)
                print(f'\rVelocidad de avance: {nodo.pwm_avance}        \r', end='', flush=True)
            elif cl == 'p':
                p = nodo.pose_mapa()
                if p:
                    print(f'\r\nEstoy en x={p[0]:.3f} m  y={p[1]:.3f} m  ángulo={p[2]:.1f}°\r', flush=True)
            elif cl == 'l':
                print('\r\nPuntos guardados:\r')
                for n, (x, y, yaw) in nodo.puntos.items():
                    print(f'\r  {n}: x={x:.3f}  y={y:.3f}  ángulo={yaw:.1f}°\r')
                if not nodo.puntos:
                    print('\r  (ninguno todavía)\r')
            elif cl == 'g':
                nodo.cambiar_modo('PARADO')
                time.sleep(0.6)            # que termine de frenar y AMCL se actualice
                p = nodo.pose_mapa()
                if not p:
                    continue
                # Modo normal de terminal para escribir el nombre
                termios.tcsetattr(fd, termios.TCSADRAIN, viejo)
                try:
                    print(f'\r\nPose actual: x={p[0]:.3f}  y={p[1]:.3f}  ángulo={p[2]:.1f}°')
                    nombre = input('Nombre del punto (Enter vacío = cancelar): ').strip().replace(' ', '_')
                finally:
                    tty.setcbreak(fd)
                if nombre:
                    p = nodo.pose_mapa() or p
                    nodo.puntos[nombre] = p
                    escribir_puntos(nodo.ruta, nodo.puntos)
                    print(f'\rGuardado "{nombre}" = ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.1f}°) en {nodo.ruta}\r', flush=True)
                else:
                    print('\rCancelado.\r', flush=True)
            elif cl == 'q':
                nodo.salir = True
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, viejo)


def main(args=None):
    rclpy.init(args=args)
    nodo = TeleopPuntos()
    print(__doc__)
    print('Calibrando IMU 1 s (no muevas el AGV)...')
    hilo = threading.Thread(target=leer_teclado, args=(nodo,), daemon=True)
    hilo.start()
    try:
        while rclpy.ok() and not nodo.salir:
            rclpy.spin_once(nodo, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            nodo.pwm(0, 0, forzar=True)
            time.sleep(0.02)
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print('\nTeleop terminado, motores detenidos.')


if __name__ == '__main__':
    main()
