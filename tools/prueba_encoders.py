#!/usr/bin/env python3
"""
PRUEBA DE ENCODERS E IMU (2 pruebas, todo con el motor). Se corre directo, sin compilar:
    source ~/ros2_ws/install/setup.bash
    python3 ~/prueba_encoders.py

Necesita el micro-ROS agent corriendo. NO correr navegacion_astar ni teleop al mismo tiempo.

  B) Avanzar con MOTOR 3 s    -> ticks por metro con el motor (tú mides cuánto avanzó)
  C) Girar en su lugar 3 s    -> compara el ángulo de la IMU con el que calculan los encoders
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu

TICKS_POR_METRO = 2340.0     # el valor que usa navegacion_astar
SEPARACION = 0.2293          # separación de ruedas calibrada (m)
PWM_AVANCE = 85
PWM_GIRO = 96


class Prueba(Node):
    def __init__(self):
        super().__init__('prueba_encoders')
        self.L = None
        self.R = None
        self.n_ticks = 0
        self.yaw = 0.0          # grados, positivo = izquierda (convención de navegacion_astar)
        self.bias = 0.0
        self.t_prev = None
        self.gz_prev = 0.0
        self.n_imu = 0
        self.pub = self.create_publisher(Int32MultiArray, '/motors_pwm', 10)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.ticks_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 50)

    def ticks_cb(self, m):
        if len(m.data) >= 2:
            self.L, self.R = m.data[0], m.data[1]
            self.n_ticks += 1

    def imu_cb(self, m):
        now = time.monotonic()
        gz = -math.degrees(m.angular_velocity.z) - self.bias
        if self.t_prev is not None:
            dt = min(now - self.t_prev, 0.5)
            self.yaw += 0.5 * (gz + self.gz_prev) * dt
        self.t_prev = now
        self.gz_prev = gz
        self.n_imu += 1

    def pwm(self, l, r):
        msg = Int32MultiArray()
        msg.data = [int(l), int(r)]
        self.pub.publish(msg)

    def parar(self):
        for _ in range(5):
            self.pwm(0, 0)
            time.sleep(0.02)


def esperar_datos(n):
    print('Esperando datos de /wheel_ticks y /imu/data...')
    t0 = time.time()
    while (n.L is None or n.n_imu < 5) and time.time() - t0 < 10:
        time.sleep(0.1)
    if n.L is None:
        print('ERROR: no llega /wheel_ticks. ¿Corre el micro-ROS agent?')
        return False
    if n.n_imu < 5:
        print('ERROR: no llega /imu/data.')
        return False
    # Frecuencias
    t, a, b = time.time(), n.n_ticks, n.n_imu
    time.sleep(2.0)
    dt = time.time() - t
    print(f'  /wheel_ticks: {(n.n_ticks - a) / dt:.1f} Hz    /imu/data: {(n.n_imu - b) / dt:.1f} Hz')
    return True


def calibrar_bias(n):
    print('Calibrando IMU 2 s (no muevas el AGV)...')
    muestras = []
    fin = time.time() + 2.0
    ultimo = n.n_imu
    while time.time() < fin:
        if n.n_imu != ultimo:
            ultimo = n.n_imu
            muestras.append(n.gz_prev + n.bias)
        time.sleep(0.005)
    if muestras:
        n.bias = sum(muestras) / len(muestras)
    print(f'  bias = {n.bias:.2f} °/s ({len(muestras)} muestras)')


def pedir_metros(texto):
    while True:
        s = input(texto).strip().replace(',', '.')
        try:
            return float(s)
        except ValueError:
            print('Escribe solo el número en metros, por ejemplo 0.98')


def resultado_ticks(dL, dR, metros):
    print(f'\n  Rueda 1 (izq): {dL:+d} ticks   Rueda 2 (der): {dR:+d} ticks   en {metros:.3f} m')
    if metros > 0.05:
        tl, tr = abs(dL) / metros, abs(dR) / metros
        print(f'  -> ticks por metro: rueda 1 = {tl:.0f}   rueda 2 = {tr:.0f}   (el código usa {TICKS_POR_METRO:.0f})')
        for nombre, v in (('rueda 1', tl), ('rueda 2', tr)):
            if v < 0.75 * TICKS_POR_METRO:
                print(f'  !! La {nombre} cuenta MENOS de lo esperado ({v / TICKS_POR_METRO * 100:.0f}%): pierde pulsos.')
            elif v > 1.25 * TICKS_POR_METRO:
                print(f'  !! La {nombre} cuenta MÁS de lo esperado ({v / TICKS_POR_METRO * 100:.0f}%).')
        if dL < 0 or dR < 0:
            print('  (Algún encoder cuenta negativo: los encoders sí traen signo.)')
    return


def main():
    rclpy.init()
    n = Prueba()
    hilo = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    hilo.start()
    try:
        if not esperar_datos(n):
            return
        print(__doc__)

        # ---------------- B ----------------
        input('\n[B] Pon el AGV en una marca y deja 1.5 m libres al frente. Enter y el AGV avanza 3 s con el motor...')
        calibrar_bias(n)
        L0, R0 = n.L, n.R
        t_fin = time.time() + 3.0
        while time.time() < t_fin:
            n.pwm(PWM_AVANCE, PWM_AVANCE)
            time.sleep(0.05)
        n.parar()
        time.sleep(0.8)   # que termine de rodar
        dL, dR = n.L - L0, n.R - R0
        m = pedir_metros('    Mide con cinta cuánto avanzó (metros): ')
        resultado_ticks(dL, dR, m)

        # ---------------- C ----------------
        input('\n[C] Deja espacio para girar. Enter y el AGV gira en su lugar 3 s...')
        calibrar_bias(n)
        n.yaw = 0.0
        L0, R0 = n.L, n.R
        t_fin = time.time() + 3.0
        while time.time() < t_fin:
            n.pwm(PWM_GIRO, -PWM_GIRO)
            time.sleep(0.05)
        n.parar()
        time.sleep(1.0)
        dL, dR = n.L - L0, n.R - R0
        arco = (abs(dL) + abs(dR)) / TICKS_POR_METRO
        ang_enc = math.degrees(arco / SEPARACION)
        print(f'\n  Ticks: rueda 1 {dL:+d}   rueda 2 {dR:+d}')
        print(f'  Ángulo según IMU:      {n.yaw:+.1f}°')
        print(f'  Ángulo según encoders: {ang_enc:.1f}° (sin signo)')
        real = pedir_metros('    ¿Cuántos grados giró de verdad? (aprox., ej. 270): ')
        print(f'  -> IMU midió {abs(n.yaw) / max(real, 1) * 100:.0f}% del giro real; '
              f'encoders {ang_enc / max(real, 1) * 100:.0f}%.')
        print('\nListo. Mándame captura de todo.')
    except KeyboardInterrupt:
        pass
    finally:
        n.parar()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
