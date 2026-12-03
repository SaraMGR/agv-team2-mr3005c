#!/usr/bin/env python3
"""
Teleop con teclado que avanza RECTO (corrige el rumbo con la IMU, como navegacion_astar).

Teclas (cada tecla deja el robot en ese modo hasta que presiones otra):
  w : avanzar recto            s : retroceder recto
  a : girar a la izquierda     d : girar a la derecha   (en su lugar, despacio)
  espacio o x : DETENER
  + / - : más / menos velocidad de avance
  q : salir (detiene el robot)

Al arrancar, deja el AGV quieto 1 s (calibra la IMU).
"""
import math
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu


class TeleopRecto(Node):
    def __init__(self):
        super().__init__('teleop_recto')
        self.declare_parameter('pwm_avance', 85)
        self.declare_parameter('pwm_giro', 66)
        self.declare_parameter('pwm_min', 56)
        self.declare_parameter('kp_yaw', 2.5)
        self.declare_parameter('ki_yaw', 0.0)
        self.declare_parameter('kd_yaw', 0.3)
        self.declare_parameter('i_max', 40.0)
        self.declare_parameter('deadband_gyro', 0.03)
        self.declare_parameter('rampa_pwm_s', 150.0)

        self.modo = 'PARADO'       # PARADO, ADELANTE, ATRAS, IZQ, DER
        self.pwm_avance = int(self.get_parameter('pwm_avance').value)
        self.yaw = 0.0             # misma convención que navegacion_astar
        self.gz = 0.0
        self.bias = 0.0
        self.muestras = []
        self.t0_bias = None
        self.imu_ok = False
        self.t_prev = None
        self.yaw_obj = 0.0
        self.integral = 0.0
        self.t_inicio_modo = time.monotonic()
        self.salir = False

        self.pub = self.create_publisher(Int32MultiArray, '/motors_pwm', 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_timer(0.02, self.control)
        self.ultimo_pwm = None
        self.t_pwm = 0.0

    # ---------------- IMU ----------------
    def imu_cb(self, msg):
        now = time.monotonic()
        gz = -msg.angular_velocity.z * 180.0 / math.pi
        if not self.imu_ok:
            if self.t0_bias is None:
                self.t0_bias = now
            self.muestras.append(gz)
            if now - self.t0_bias >= 1.0 and len(self.muestras) >= 5:
                self.bias = sum(self.muestras) / len(self.muestras)
                self.imu_ok = True
                self.t_prev = now
                print('\r\nIMU lista. Usa w/s/a/d, espacio para detener, q para salir.\r', flush=True)
            return
        dt = min(max(now - self.t_prev, 0.0), 1.5)
        self.t_prev = now
        g = gz - self.bias
        if abs(g) <= float(self.get_parameter('deadband_gyro').value):
            g = 0.0
        self.yaw += 0.5 * (g + self.gz) * dt
        self.gz = g

    # ---------------- Motores ----------------
    def pwm(self, l, r, forzar=False):
        par = (int(l), int(r))
        t = time.monotonic()
        if not forzar and par == self.ultimo_pwm and t - self.t_pwm < 0.1:
            return
        m = Int32MultiArray()
        m.data = [par[0], par[1]]
        self.pub.publish(m)
        self.ultimo_pwm, self.t_pwm = par, t

    def cambiar_modo(self, modo):
        if modo == self.modo:
            return
        self.modo = modo
        self.t_inicio_modo = time.monotonic()
        self.yaw_obj = self.yaw            # mantiene el rumbo que tenía al empezar la recta
        self.integral = 0.0 if modo in ('IZQ', 'DER', 'PARADO') else self.integral
        print(f'\r-> {modo} (avance PWM {self.pwm_avance})          \r', end='', flush=True)

    def control(self):
        if not self.imu_ok or self.modo == 'PARADO':
            self.pwm(0, 0)
            return
        if self.modo in ('IZQ', 'DER'):
            g = int(self.get_parameter('pwm_giro').value)
            # Probado en el AGV: (+L, -R) gira físicamente a la IZQUIERDA
            if self.modo == 'IZQ':
                self.pwm(g, -g)
            else:
                self.pwm(-g, g)
            return

        # Avance / retroceso recto con PID de rumbo
        dt = 0.02
        err = (self.yaw - self.yaw_obj + 180.0) % 360.0 - 180.0
        ki = float(self.get_parameter('ki_yaw').value)
        imax = float(self.get_parameter('i_max').value)
        self.integral = max(min(self.integral + err * dt, imax), -imax)
        trim = (float(self.get_parameter('kp_yaw').value) * err + ki * self.integral
                + float(self.get_parameter('kd_yaw').value) * self.gz)
        trim = int(max(min(trim, 30), -30))

        pmin = int(self.get_parameter('pwm_min').value)
        rampa = float(self.get_parameter('rampa_pwm_s').value)
        base = int(min(self.pwm_avance, pmin + rampa * (time.monotonic() - self.t_inicio_modo)))
        if self.modo == 'ADELANTE':
            self.pwm(base - trim, base + trim)
        else:   # ATRAS: misma diferencia entre ruedas = misma corrección de giro
            self.pwm(-base - trim, -base + trim)


def leer_teclado(nodo):
    fd = sys.stdin.fileno()
    viejo = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok() and not nodo.salir:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            c = sys.stdin.read(1).lower()
            if c == 'w':
                nodo.cambiar_modo('ADELANTE')
            elif c == 's':
                nodo.cambiar_modo('ATRAS')
            elif c == 'a':
                nodo.cambiar_modo('IZQ')
            elif c == 'd':
                nodo.cambiar_modo('DER')
            elif c in (' ', 'x'):
                nodo.cambiar_modo('PARADO')
            elif c == '+':
                nodo.pwm_avance = min(nodo.pwm_avance + 5, 150)
                print(f'\rVelocidad de avance: {nodo.pwm_avance}        \r', end='', flush=True)
            elif c == '-':
                nodo.pwm_avance = max(nodo.pwm_avance - 5, 56)
                print(f'\rVelocidad de avance: {nodo.pwm_avance}        \r', end='', flush=True)
            elif c == 'q':
                nodo.salir = True
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, viejo)


def main(args=None):
    rclpy.init(args=args)
    nodo = TeleopRecto()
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
