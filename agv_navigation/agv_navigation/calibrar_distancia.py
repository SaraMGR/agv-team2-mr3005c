#!/usr/bin/env python3
"""
Calibración de ticks_por_metro.

Uso:
  1. Marca en el piso la posición de la rueda (o del frente) del AGV.
  2. ros2 run agv_navigation calibrar_distancia --ros-args -p distancia_m:=1.0
  3. Mantén el AGV quieto 1 s (calibra IMU). Avanza recto con el mismo control que el A*.
  4. Cuando se detenga, mide con cinta cuánto avanzó realmente y escríbelo en cm.
  5. El script te da el ticks_por_metro corregido y lo guarda en ~/calibracion_ticks.txt.
     Repite 3 veces: al final usa el PROMEDIO que te muestra.
"""
import os
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu

ARCHIVO = os.path.expanduser('~/calibracion_ticks.txt')


class CalibrarDistancia(Node):
    def __init__(self):
        super().__init__('calibrar_distancia')

        self.declare_parameter('distancia_m', 1.0)        # Distancia a recorrer
        self.declare_parameter('ticks_por_metro', 2340.0)  # Valor ACTUAL (el del A*)
        self.declare_parameter('pwm_recto', 94)            # Mismo que navegacion_astar
        self.declare_parameter('pwm_lento', 66)
        self.declare_parameter('dist_frenado', 0.20)
        self.declare_parameter('kp_yaw', 4.0)
        self.declare_parameter('ki_yaw', 0.35)
        self.declare_parameter('kd_yaw', 0.65)
        self.declare_parameter('i_max', 40.0)
        self.declare_parameter('trim_fijo', 0)
        self.declare_parameter('deadband_gyro', 0.03)
        self.declare_parameter('escala_gyro', 1.0)

        self.ticksL = None
        self.ticksR = None
        self.iniL = None
        self.iniR = None
        self.paroL = None
        self.paroR = None

        self.yaw = 0.0
        self.bias = 0.0
        self.muestras = []
        self.calibrando = True
        self.last_imu = None
        self.integral = 0.0
        self.last_err = 0.0

        self.fase = 'CALIBRANDO'   # CALIBRANDO -> AVANZANDO -> INERCIA -> FIN
        self.t_paro = 0.0
        self.terminado = False

        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.ticks_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.pwm_pub = self.create_publisher(Int32MultiArray, '/motors_pwm', 10)
        self.create_timer(0.01, self.loop)

        d = self.get_parameter('distancia_m').value
        tpm = self.get_parameter('ticks_por_metro').value
        self.get_logger().info(
            f'Prueba: avanzar {d:.2f} m con ticks_por_metro={tpm:.1f}. '
            f'Mantén el AGV quieto 1 s...')

    def pwm(self, l, r):
        m = Int32MultiArray()
        m.data = [int(l), int(r)]
        self.pwm_pub.publish(m)

    def ticks_cb(self, msg):
        if len(msg.data) >= 2:
            self.ticksL = msg.data[0]
            self.ticksR = msg.data[1]

    def imu_cb(self, msg):
        now = time.monotonic()
        dt = 0.01 if self.last_imu is None else min(max(now - self.last_imu, 1e-4), 0.1)
        self.last_imu = now
        gz = -msg.angular_velocity.z * 180.0 / math.pi
        if self.calibrando:
            self.muestras.append(gz)
            if len(self.muestras) >= 100:
                self.bias = sum(self.muestras) / len(self.muestras)
                self.calibrando = False
            return
        gz = (gz - self.bias) * self.get_parameter('escala_gyro').value
        if abs(gz) > self.get_parameter('deadband_gyro').value:
            self.yaw += gz * dt

    def loop(self):
        if self.fase == 'CALIBRANDO':
            self.pwm(0, 0)
            if not self.calibrando and self.ticksL is not None:
                self.iniL, self.iniR = self.ticksL, self.ticksR
                self.yaw = 0.0
                self.fase = 'AVANZANDO'
                self.get_logger().info('Avanzando...')
            elif self.ticksL is None:
                self.get_logger().warn('Esperando /wheel_ticks...', throttle_duration_sec=2.0)
            return

        if self.fase == 'AVANZANDO':
            tpm = float(self.get_parameter('ticks_por_metro').value)
            dist = float(self.get_parameter('distancia_m').value)
            recorrido = ((abs(self.ticksL - self.iniL) + abs(self.ticksR - self.iniR)) / 2.0) / tpm
            restante = dist - recorrido
            if restante > 0:
                base = (self.get_parameter('pwm_recto').value
                        if restante > self.get_parameter('dist_frenado').value
                        else self.get_parameter('pwm_lento').value)
                kp = self.get_parameter('kp_yaw').value
                ki = self.get_parameter('ki_yaw').value
                kd = self.get_parameter('kd_yaw').value
                imax = self.get_parameter('i_max').value
                err = self.yaw
                self.integral = max(min(self.integral + err * 0.01, imax), -imax)
                trim = kp * err + ki * self.integral + kd * (err - self.last_err) / 0.01
                self.last_err = err
                trim = int(max(min(trim, 30), -30))
                tf = int(self.get_parameter('trim_fijo').value)
                self.pwm(base - trim + tf, base + trim - tf)
            else:
                self.pwm(0, 0)
                self.paroL, self.paroR = self.ticksL, self.ticksR
                self.t_paro = time.monotonic()
                self.fase = 'INERCIA'
                self.get_logger().info('Motores apagados, midiendo inercia 1.5 s...')
            return

        if self.fase == 'INERCIA':
            self.pwm(0, 0)
            if time.monotonic() - self.t_paro > 1.5:
                self.fase = 'FIN'
                self.terminado = True
            return

        self.pwm(0, 0)


def main(args=None):
    rclpy.init(args=args)
    n = CalibrarDistancia()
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

    tpm = float(n.get_parameter('ticks_por_metro').value)
    dist = float(n.get_parameter('distancia_m').value)
    dL = abs(n.ticksL - n.iniL)
    dR = abs(n.ticksR - n.iniR)
    dL_paro = abs(n.paroL - n.iniL)
    dR_paro = abs(n.paroR - n.iniR)
    ticks_prom = (dL + dR) / 2.0
    inercia_ticks = ticks_prom - (dL_paro + dR_paro) / 2.0

    print('\n' + '=' * 60)
    print(f'  Distancia pedida:            {dist * 100:.1f} cm')
    print(f'  Ticks totales  L={dL}  R={dR}  (promedio {ticks_prom:.0f})')
    print(f'  Encoders dicen que avanzó:   {ticks_prom / tpm * 100:.1f} cm')
    print(f'  Inercia después de apagar:   {inercia_ticks:.0f} ticks = {inercia_ticks / tpm * 100:.1f} cm')
    print(f'  Desvío de rumbo (IMU):       {n.yaw:+.1f}°')
    if max(dL, dR) > 0:
        dif = abs(dL - dR) / max(dL, dR) * 100
        print(f'  Diferencia entre encoders:   {dif:.1f} %')
        if dif > 5:
            print('  ⚠ Más de 5% de diferencia L/R: revisa un encoder o una rueda que patina.')
    print('=' * 60)

    try:
        txt = input('\nMide con cinta cuánto avanzó REALMENTE (cm) y escríbelo (Enter = omitir): ').strip()
    except EOFError:
        txt = ''
    if txt:
        real_m = float(txt.replace(',', '.')) / 100.0
        nuevo = ticks_prom / real_m
        print(f'\n  Real: {real_m * 100:.1f} cm  ->  ticks_por_metro = {ticks_prom:.0f} / {real_m:.3f} = {nuevo:.1f}')
        print(f'  (antes {tpm:.1f}; cambio {(nuevo - tpm) / tpm * 100:+.1f} %)')
        with open(ARCHIVO, 'a') as f:
            f.write(f'{nuevo:.2f}\n')
        vals = [float(v) for v in open(ARCHIVO).read().split()]
        prom = sum(vals) / len(vals)
        print(f'\n  Pruebas guardadas en {ARCHIVO}: {len(vals)} -> {", ".join(f"{v:.0f}" for v in vals)}')
        print(f'  PROMEDIO: ticks_por_metro = {prom:.1f}')
        if len(vals) < 3:
            print('  Haz al menos 3 pruebas para un valor confiable.')
        print(f'\n  Para usarlo: ros2 param set /navegacion_astar_node ticks_por_metro {prom:.1f}')
        print('  o cámbialo en navegacion_astar.py (declare_parameter ticks_por_metro).')
        print(f'  Para empezar de cero: rm {ARCHIVO}')

    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
