#!/usr/bin/env python3
"""
Calibración de giros.

MODO ENCODERS (el que usa navegacion_astar por defecto): calcula separacion_ruedas_m.
  1. Pon una cinta en el piso alineada con el costado o el frente del AGV.
  2. ros2 run agv_navigation calibrar_giro
  3. Gira en su lugar hasta que los ENCODERS cuenten 360° y se detiene.
  4. Escribe cuántos grados giró REALMENTE respecto a la cinta:
       quedó alineado -> 360   |   le faltaron 10° -> 350   |   se pasó 10° -> 370
  5. Te da separacion_ruedas_m corregida (guarda en ~/calibracion_separacion.txt). Haz 3 pruebas
     (también con -p sentido:=-1) y usa el PROMEDIO.

MODO IMU (-p modo:=imu): calcula escala_gyro, como antes.
"""
import os
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu


class CalibrarGiro(Node):
    def __init__(self):
        super().__init__('calibrar_giro')
        self.declare_parameter('modo', 'encoders')        # 'encoders' o 'imu'
        self.declare_parameter('angulo_deg', 360.0)
        self.declare_parameter('separacion_ruedas_m', 0.2293)  # Valor ACTUAL calibrado (modo encoders)
        self.declare_parameter('ticks_por_metro', 2340.0)
        self.declare_parameter('escala_gyro', 1.0)            # Valor ACTUAL (modo imu)
        self.declare_parameter('deadband_gyro', 0.03)
        self.declare_parameter('pwm_giro', 86)
        self.declare_parameter('pwm_giro_fino', 58)
        self.declare_parameter('giro_lento_deg', 45.0)
        self.declare_parameter('sentido', 1)                  # 1 = un lado, -1 = el otro

        self.modo = str(self.get_parameter('modo').value).lower()
        self.yaw_imu = 0.0
        self.bias = 0.0
        self.muestras = []
        self.calibrando = True
        self.last_imu = None
        self.ticksL = None
        self.ticksR = None
        self.iniL = None
        self.iniR = None
        self.fase = 'CALIBRANDO'
        self.t_paro = 0.0
        self.ang_paro = 0.0
        self.terminado = False

        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.ticks_cb, 10)
        self.pwm_pub = self.create_publisher(Int32MultiArray, '/motors_pwm', 10)
        self.create_timer(0.01, self.loop)
        self.get_logger().info(f'Modo {self.modo.upper()}. Mantén el AGV quieto 1 s...')

    def pwm(self, l, r):
        m = Int32MultiArray()
        m.data = [int(l), int(r)]
        self.pwm_pub.publish(m)

    def ticks_cb(self, msg):
        if len(msg.data) >= 2:
            self.ticksL, self.ticksR = msg.data[0], msg.data[1]

    def imu_cb(self, msg):
        now = time.monotonic()
        dt = 0.01 if self.last_imu is None else min(max(now - self.last_imu, 1e-4), 1.5)
        self.last_imu = now
        gz = -msg.angular_velocity.z * 180.0 / math.pi
        if self.calibrando:
            self.muestras.append(gz)
            if len(self.muestras) >= 20:
                self.bias = sum(self.muestras) / len(self.muestras)
                self.calibrando = False
            return
        gz = (gz - self.bias) * self.get_parameter('escala_gyro').value
        if abs(gz) > self.get_parameter('deadband_gyro').value:
            self.yaw_imu += gz * dt

    def angulo_enc(self):
        """Grados girados según encoders (suma de lo que recorrió cada rueda / separación)."""
        tpm = float(self.get_parameter('ticks_por_metro').value)
        b = float(self.get_parameter('separacion_ruedas_m').value)
        arco = (abs(self.ticksL - self.iniL) + abs(self.ticksR - self.iniR)) / tpm
        return math.degrees(arco / b)

    def angulo(self):
        return self.angulo_enc() if self.modo == 'encoders' else abs(self.yaw_imu)

    def loop(self):
        if self.fase == 'CALIBRANDO':
            self.pwm(0, 0)
            if not self.calibrando and self.ticksL is not None:
                self.iniL, self.iniR = self.ticksL, self.ticksR
                self.yaw_imu = 0.0
                self.fase = 'GIRANDO'
                self.get_logger().info('Girando...')
            return
        if self.fase == 'GIRANDO':
            obj = float(self.get_parameter('angulo_deg').value)
            falta = obj - self.angulo()
            if falta > 0:
                p = (self.get_parameter('pwm_giro').value
                     if falta > self.get_parameter('giro_lento_deg').value
                     else self.get_parameter('pwm_giro_fino').value)
                s = int(self.get_parameter('sentido').value)
                self.pwm(s * p, -s * p)
            else:
                self.pwm(0, 0)
                self.t_paro = time.monotonic()
                self.ang_paro = self.angulo()
                self.fase = 'INERCIA'
            return
        if self.fase == 'INERCIA':
            self.pwm(0, 0)
            if time.monotonic() - self.t_paro > 1.5:
                self.terminado = True
            return
        self.pwm(0, 0)


def guardar_y_promediar(archivo, valor):
    with open(archivo, 'a') as f:
        f.write(f'{valor:.5f}\n')
    vals = [float(v) for v in open(archivo).read().split()]
    return vals, sum(vals) / len(vals)


def main(args=None):
    rclpy.init(args=args)
    n = CalibrarGiro()
    try:
        while rclpy.ok() and not n.terminado:
            rclpy.spin_once(n, timeout_sec=0.05)
    except KeyboardInterrupt:
        n.pwm(0, 0)
        n.destroy_node()
        rclpy.shutdown()
        return
    for _ in range(5):
        n.pwm(0, 0)

    total = n.angulo()
    print('\n' + '=' * 60)
    print(f'  Modo:                         {n.modo.upper()}')
    print(f'  Ángulo pedido:                {n.get_parameter("angulo_deg").value:.1f}°')
    print(f'  Medido al apagar motores:     {n.ang_paro:.1f}°')
    print(f'  Medido total (con inercia):   {total:.1f}°')
    if n.modo == 'encoders':
        print(f'  (La IMU, para comparar, midió {abs(n.yaw_imu):.1f}°)')
    print('=' * 60)
    try:
        txt = input('\n¿Cuántos grados giró REALMENTE? (ej. 360, 350, 370; Enter = omitir): ').strip()
    except EOFError:
        txt = ''
    if txt:
        real = float(txt.replace(',', '.'))
        if n.modo == 'encoders':
            b = float(n.get_parameter('separacion_ruedas_m').value)
            nueva = b * total / real
            print(f'\n  separacion_ruedas_m = {b:.4f} x {total:.1f} / {real:.1f} = {nueva:.4f} m')
            vals, prom = guardar_y_promediar(os.path.expanduser('~/calibracion_separacion.txt'), nueva)
            print(f'  Pruebas: {", ".join(f"{v:.4f}" for v in vals)}')
            print(f'  PROMEDIO: separacion_ruedas_m = {prom:.4f}')
            print(f'\n  Úsalo: -p separacion_ruedas_m:={prom:.4f}  (o cámbialo en navegacion_astar.py)')
            print('  Empezar de cero: rm ~/calibracion_separacion.txt')
        else:
            esc = float(n.get_parameter('escala_gyro').value)
            nueva = esc * real / total
            print(f'\n  escala_gyro = {esc:.4f} x {real:.1f} / {total:.1f} = {nueva:.4f}')
            vals, prom = guardar_y_promediar(os.path.expanduser('~/calibracion_gyro.txt'), nueva)
            print(f'  Pruebas: {", ".join(f"{v:.4f}" for v in vals)}')
            print(f'  PROMEDIO: escala_gyro = {prom:.4f}')
        if len(vals) < 3:
            print('  Haz al menos 3 pruebas (prueba también con -p sentido:=-1).')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
