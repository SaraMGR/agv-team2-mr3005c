#!/usr/bin/env python3
"""
GRABADOR DE RUTAS (enseñar y repetir) — 3-dic

Manejas el AGV con el teclado desde la pose donde se detiene frente a un tag de inicio
hasta una estación, y el programa guarda lo que hiciste como SECUENCIA, el mismo formato
que ya repite navegacion_astar:   G<ángulo global>;A<metros>;R<metros>;...

  - Las rectas se miden con el encoder IZQUIERDO (ticks_por_metro) y se manejan con
    PID sobre el giroscopio (van rectas aunque el teclado no sea perfecto).
  - Los giros se miden con el giroscopio. J / L giran exacto 90° (recomendado).
  - Se guarda en un archivo de parámetros (por defecto ~/rutas_agv.yaml) como
    secuencia_id<ID>_est<EST>  (ID -> estación)  o  secuencia_salida_est<EST> + salida_num_est<EST>
    (estación -> salida, 3-dic).  Luego:
      ros2 run agv_navigation navegacion_astar --ros-args --params-file ~/rutas_agv.yaml

Uso (con el micro-ROS agent corriendo y SIN navegacion_astar ni teleop abiertos):
  python3 ~/ros2_ws/src/agv_navigation/agv_navigation/grabar_rutas.py

TECLAS
  w  avanzar (recto, con PID)        s  retroceder         ESPACIO  detener
  j  girar 90° a la izquierda        l  girar 90° a la derecha
  a / d  girar libre izq / der (para ajustes finos; se detiene con ESPACIO)
  f  avanzar 5 cm                    +/-  más / menos velocidad de avance
  g  GUARDAR la ruta                 n  empezar de nuevo esta ruta (sin guardar)
  q  salir
"""
import json
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32MultiArray

try:
    import yaml
except ImportError:
    yaml = None

# Pose donde el AGV queda al confirmar cada tag de inicio (igual que navegacion_astar)
ESTACIONES_TAG = {1: (4.30, 0.30, 90.0), 2: (4.75, 3.30, -90.0), 3: (0.45, 4.00, -90.0), 4: (0.15, 2.40, 0.0)}
NODO_NAV = 'navegacion_astar_node'
# Hacia dónde queda mirando el AGV al terminar en cada estación (estación 2 = estacionado en el RFID)
YAW_FIN_ESTACION = {1: 90.0, 2: 180.0, 3: -90.0, 4: 0.0}
SALIDAS = {1: (4.50, -1.90), 2: (4.35, 5.60), 3: (0.70, 6.50), 4: (-1.50, 2.50)}


def norm(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def redondear_angulo(a, tol):
    """Si está a menos de 'tol' grados de un múltiplo de 90°, lo pega a ese múltiplo."""
    m = round(a / 90.0) * 90.0
    return norm(m) if abs(norm(a - m)) <= tol else round(norm(a))


class Grabador(Node):
    def __init__(self):
        super().__init__('grabar_rutas')
        p = self.declare_parameter
        p('archivo', '~/rutas_agv.yaml')
        p('ticks_por_metro', 2245.0)
        p('pwm_avance', 90)
        p('pwm_retro', 70)
        p('pwm_giro', 90)
        p('pwm_giro_fino', 58)
        p('giro_lento_deg', 65.0)
        p('tol_giro', 1.5)
        p('kp_yaw', 4.6)
        p('ki_yaw', 0.45)
        p('kd_yaw', 0.65)
        p('i_max', 40.0)
        p('deadband_gyro', 0.03)
        p('escala_gyro', 1.0)
        p('muestras_calibracion', 300)
        p('pegar_giros_a_90_deg', 6.0)   # giros libres a menos de 6° de un múltiplo de 90 se pegan a él
        p('paso_f_m', 0.05)

        self.pwm_pub = self.create_publisher(Int32MultiArray, '/motors_pwm', 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 50)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.ticks_cb, 20)

        self.lock = threading.Lock()
        self.bias = 0.0
        self.muestras = []
        self.calibrado = False
        self.yaw = 0.0
        self.gz = 0.0
        self.t_imu = None
        self.t_imu_rx = 0.0
        self.ticksL = None
        self.t_ticks_rx = 0.0

        self.modo = 'QUIETO'          # QUIETO | AVANZA | RETRO | GIRO_90 | GIRO_LIBRE | PASO
        self.obj = 0.0                # rumbo a mantener / ángulo objetivo del giro
        self.dir_libre = 0
        self.integral = 0.0
        self.t_ctrl = time.time()
        self.ref_ticks = None
        self.dist_paso = 0.0
        self.quieto_desde = None
        self.pwm_av = int(self.get_parameter('pwm_avance').value)

        self.id_ini = None
        self.est = None
        self.clave = None             # nombre del parámetro donde se guarda
        self.extra = {}               # parámetros extra (p. ej. salida_num_est2)
        self.yaw0 = 0.0               # ángulo con el que empieza la grabación
        self.pasos = []               # [['G', ang] | ['A', m] | ['R', m]]
        self.rumbo_seq = 0.0          # ángulo vigente de la secuencia (último G o el del tag)
        self.ultimo_pwm = None
        self.create_timer(0.01, self.control)

    # ------------------------------------------------------------------ sensores
    def imu_cb(self, msg):
        now = time.time()
        st = msg.header.stamp
        t = st.sec + st.nanosec * 1e-9 if st.sec > 0 else now
        gz_raw = -msg.angular_velocity.z * 180.0 / math.pi      # mismo signo que navegacion_astar
        with self.lock:
            self.t_imu_rx = now
            if not self.calibrado:
                self.muestras.append(gz_raw)
                n = int(self.get_parameter('muestras_calibracion').value)
                if len(self.muestras) >= n:
                    m = sorted(self.muestras)
                    k = len(m) // 10
                    self.bias = sum(m[k:len(m) - k]) / max(1, len(m) - 2 * k)
                    self.calibrado = True
                self.t_imu = t
                return
            dt = 0.01 if self.t_imu is None else min(max(t - self.t_imu, 0.0), 1.5)
            self.t_imu = t
            gz = (gz_raw - self.bias) * float(self.get_parameter('escala_gyro').value)
            if abs(gz) <= float(self.get_parameter('deadband_gyro').value):
                gz = 0.0
            self.yaw = norm(self.yaw + 0.5 * (gz + self.gz) * dt)
            self.gz = gz

    def ticks_cb(self, msg):
        if len(msg.data) >= 1:
            with self.lock:
                self.ticksL = int(msg.data[0])
                self.t_ticks_rx = time.time()

    # ------------------------------------------------------------------ motores
    def pwm(self, l, r, forzar=False):
        par = (int(l), int(r))
        if not forzar and par == self.ultimo_pwm:
            return
        m = Int32MultiArray()
        m.data = [par[0], par[1]]
        self.pwm_pub.publish(m)
        self.ultimo_pwm = par

    def detener(self):
        self.modo = 'QUIETO'
        self.pwm(0, 0, forzar=True)

    def metros(self):
        if self.ref_ticks is None or self.ticksL is None:
            return 0.0
        return abs(self.ticksL - self.ref_ticks) / float(self.get_parameter('ticks_por_metro').value)

    # ------------------------------------------------------------------ grabación
    def agregar(self, tipo, v):
        if tipo == 'G':
            v = round(norm(v))
            if self.pasos and self.pasos[-1][0] == 'G':
                self.pasos[-1][1] = v               # dos giros seguidos = uno solo
            else:
                self.pasos.append(['G', v])
            self.rumbo_seq = v
            if self.pasos[-1][0] == 'G' and len(self.pasos) == 1 and abs(norm(v - self.yaw_tag())) < 0.5:
                self.pasos.pop()                    # girar al mismo ángulo del tag no hace falta
        else:
            v = round(v, 3)
            if v < 0.01:
                return
            if self.pasos and self.pasos[-1][0] == tipo:
                self.pasos[-1][1] = round(self.pasos[-1][1] + v, 3)   # rectas seguidas = una sola
            else:
                self.pasos.append([tipo, v])

    def yaw_tag(self):
        return self.yaw0

    def texto(self):
        out = []
        for t, v in self.pasos:
            if t == 'G':
                out.append(f'G{v:g}')
            else:
                out.append(f'{t}{v:.2f}')
        return ';'.join(out)

    def terminar_movimiento(self):
        """Cierra el paso en curso y lo agrega a la secuencia."""
        if self.modo in ('AVANZA', 'PASO'):
            self.agregar('A', self.metros())
        elif self.modo == 'RETRO':
            self.agregar('R', self.metros())
        elif self.modo == 'GIRO_LIBRE':
            tol = float(self.get_parameter('pegar_giros_a_90_deg').value)
            self.agregar('G', redondear_angulo(self.yaw, tol))
        self.detener()

    def iniciar(self, modo):
        with self.lock:
            if self.modo != 'QUIETO':
                self.terminar_movimiento()
            self.integral = 0.0
            self.ref_ticks = self.ticksL
            self.quieto_desde = None
            if modo in ('AVANZA', 'PASO', 'RETRO'):
                # La recta se maneja sobre el rumbo de la secuencia si el AGV está apuntando ahí;
                # si no (giró libre sin pegar), se registra un G con el rumbo actual.
                if abs(norm(self.yaw - self.rumbo_seq)) > 5.0:
                    tol = float(self.get_parameter('pegar_giros_a_90_deg').value)
                    self.agregar('G', redondear_angulo(self.yaw, tol))
                self.obj = self.rumbo_seq
            self.modo = modo

    def girar_90(self, signo):
        with self.lock:
            if self.modo != 'QUIETO':
                self.terminar_movimiento()
            base = round(self.rumbo_seq / 90.0) * 90.0
            self.obj = norm(base + signo * 90.0)
            self.quieto_desde = None
            self.modo = 'GIRO_90'

    # ------------------------------------------------------------------ control 100 Hz
    def control(self):
        now = time.time()
        dt = min(max(now - self.t_ctrl, 0.001), 0.1)
        self.t_ctrl = now
        with self.lock:
            if self.modo == 'QUIETO':
                self.pwm(0, 0)
                return
            if now - self.t_imu_rx > 0.3 or now - self.t_ticks_rx > 0.3:
                self.detener()
                print('\r\n  !! Sin datos frescos de /imu/data o /wheel_ticks: AGV detenido.\r')
                return

            if self.modo in ('AVANZA', 'PASO', 'RETRO'):
                if self.modo == 'PASO' and self.metros() >= float(self.get_parameter('paso_f_m').value):
                    self.terminar_movimiento()
                    return
                err = norm(self.yaw - self.obj)
                imax = float(self.get_parameter('i_max').value)
                self.integral = max(min(self.integral + err * dt, imax), -imax)
                trim = (float(self.get_parameter('kp_yaw').value) * err
                        + float(self.get_parameter('ki_yaw').value) * self.integral
                        + float(self.get_parameter('kd_yaw').value) * self.gz)
                trim = int(max(min(trim, 30.0), -30.0))
                if self.modo == 'RETRO':
                    b = int(self.get_parameter('pwm_retro').value)
                    self.pwm(-b, -b)                  # reversa corta: sin PID (igual que al repetir)
                else:
                    b = self.pwm_av if self.modo == 'AVANZA' else int(self.get_parameter('pwm_giro_fino').value) + 6
                    self.pwm(b - trim, b + trim)
                return

            if self.modo == 'GIRO_LIBRE':
                g = int(self.get_parameter('pwm_giro_fino').value)
                self.pwm(g, -g) if self.dir_libre > 0 else self.pwm(-g, g)
                return

            if self.modo == 'GIRO_90':
                err = norm(self.obj - self.yaw)
                tol = float(self.get_parameter('tol_giro').value)
                if abs(err) > tol + abs(self.gz) * 0.08:
                    self.quieto_desde = None
                    gmax = int(self.get_parameter('pwm_giro').value)
                    gmin = int(self.get_parameter('pwm_giro_fino').value)
                    f = min(1.0, abs(err) / float(self.get_parameter('giro_lento_deg').value))
                    g = int(gmin + (gmax - gmin) * f)
                    self.pwm(g, -g) if err > 0 else self.pwm(-g, g)   # err > 0 -> el yaw sube (izquierda)
                    return
                self.pwm(0, 0)
                if abs(self.gz) > 4.0:
                    self.quieto_desde = None
                    return
                if self.quieto_desde is None:
                    self.quieto_desde = now
                    return
                if now - self.quieto_desde > 0.15 and abs(err) <= tol:
                    self.agregar('G', self.obj)
                    self.detener()

    # ------------------------------------------------------------------ archivo
    def guardar(self):
        ruta = os.path.expanduser(str(self.get_parameter('archivo').value))
        datos = {}
        if os.path.exists(ruta):
            with open(ruta) as f:
                datos = (yaml.safe_load(f) if yaml else json.load(f)) or {}
        params = datos.setdefault(NODO_NAV, {}).setdefault('ros__parameters', {})
        clave = self.clave
        params[clave] = self.texto()
        params.update(self.extra)
        with open(ruta, 'w') as f:
            if yaml:
                yaml.safe_dump(datos, f, default_flow_style=False, allow_unicode=True, sort_keys=True)
            else:
                json.dump(datos, f, indent=2)
        # respaldo legible con fecha
        with open(ruta + '.log', 'a') as f:
            f.write(f'{time.strftime("%Y-%m-%d %H:%M:%S")}  {clave}: {self.texto()}\n')
        return ruta, clave, params


# ---------------------------------------------------------------------- teclado
def leer_tecla(timeout=0.1):
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if r else None


def preguntar(texto, opciones):
    while True:
        v = input(texto).strip().lower()
        if v in opciones:
            return v
        print('  Opción no válida.')


def estado(n):
    print(f'\r\033[K  [{n.modo:<10}] yaw={n.yaw:7.1f}°  rumbo={n.rumbo_seq:6.0f}°  '
          f'tramo={n.metros() * 100:5.1f} cm  pwm={n.pwm_av}  |  {n.texto() or "(vacía)"}', end='', flush=True)


def main():
    rclpy.init()
    n = Grabador()
    hilo = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    hilo.start()
    print(__doc__.split('TECLAS')[0].split('Uso')[0])
    try:
        while True:
            print('\n' + '=' * 60)
            tipo = preguntar('  ¿Qué grabas?  1) ruta ID -> estación   2) salida estación -> salida   q) salir: ',
                             ['1', '2', 'q'])
            if tipo == 'q':
                break
            if tipo == '1':
                id_ini = int(preguntar('  ¿Desde qué ID sale? (1-4): ', ['1', '2', '3', '4']))
                est = int(preguntar('  ¿A qué estación va? (1-4): ', ['1', '2', '3', '4']))
                x, y, a = ESTACIONES_TAG[id_ini]
                clave, extra = f'secuencia_id{id_ini}_est{est}', {}
                print(f'\n  Coloca el AGV donde se detiene al confirmar el tag ID {id_ini}: '
                      f'({x:.2f}, {y:.2f}) mirando a {a:.0f}°.')
                if est == 2:
                    print('  Estación 2: termina la ruta en la LLEGADA (antes del giro a 180°).\n'
                          '  Al repetir, el AGV hace solo el giro, el tag 200 y el avance al RFID.')
                else:
                    print(f'  Estación {est}: termina mirando hacia donde debe quedar (gira con J/L antes de guardar).')
            else:
                est = int(preguntar('  ¿De qué estación sale? (1-4): ', ['1', '2', '3', '4']))
                sal = int(preguntar('  ¿A qué salida va? (1-4): ', ['1', '2', '3', '4']))
                id_ini, a = 0, YAW_FIN_ESTACION[est]
                clave, extra = f'secuencia_salida_est{est}', {f'salida_num_est{est}': sal}
                sx, sy = SALIDAS[sal]
                print(f'\n  Coloca el AGV como queda al TERMINAR en la estación {est}, mirando a {a:.0f}°.')
                if est == 2:
                    print('  Estación 2: empieza ESTACIONADO en el RFID. Primero retrocede con S unos 15 cm\n'
                          '  (al repetir ya no hace el retroceso automático: usa el tuyo).')
                print(f'  Maneja hasta la salida {sal} ({sx:.2f}, {sy:.2f}) y guarda con G.')
            input('  Cuando esté en su lugar y QUIETO, presiona Enter (calibra ~3 s)...')

            with n.lock:
                n.calibrado = False
                n.muestras = []
                n.id_ini, n.est = id_ini, est
                n.clave, n.extra, n.yaw0 = clave, extra, a
                n.yaw = a
                n.gz = 0.0
                n.rumbo_seq = a
                n.pasos = []
            while not n.calibrado:
                time.sleep(0.05)
            print(f'  Bias del giroscopio: {n.bias:+.3f} °/s. ¡Listo! Maneja con el teclado (g = guardar).\n')

            viejo = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            guardada = False
            try:
                while True:
                    k = leer_tecla(0.1)
                    estado(n)
                    if k is None:
                        continue
                    k = k.lower()
                    if k == 'w':
                        n.iniciar('AVANZA')
                    elif k == 's':
                        n.iniciar('RETRO')
                    elif k == 'f':
                        n.iniciar('PASO')
                    elif k == ' ':
                        with n.lock:
                            n.terminar_movimiento()
                    elif k == 'j':
                        n.girar_90(+1)
                    elif k == 'l':
                        n.girar_90(-1)
                    elif k in ('a', 'd'):
                        with n.lock:
                            if n.modo != 'QUIETO':
                                n.terminar_movimiento()
                            n.dir_libre = 1 if k == 'a' else -1
                            n.modo = 'GIRO_LIBRE'
                    elif k in ('+', '='):
                        n.pwm_av = min(130, n.pwm_av + 5)
                    elif k == '-':
                        n.pwm_av = max(60, n.pwm_av - 5)
                    elif k == 'n':
                        with n.lock:
                            n.detener()
                        print('\n  Ruta descartada. Regresa el AGV al tag.')
                        break
                    elif k == 'g':
                        with n.lock:
                            if n.modo != 'QUIETO':
                                n.terminar_movimiento()
                        time.sleep(0.2)
                        if not n.pasos:
                            print('\n  La ruta está vacía; no se guarda.')
                            continue
                        ruta, clave, _ = n.guardar()
                        print(f'\n\n  GUARDADA en {ruta}:\n    {clave}: "{n.texto()}"')
                        guardada = True
                        break
                    elif k == 'q':
                        with n.lock:
                            n.detener()
                        raise KeyboardInterrupt
            finally:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, viejo)
                with n.lock:
                    n.detener()
            if guardada:
                print('  Para usarla:  ros2 run agv_navigation navegacion_astar --ros-args '
                      f'--params-file {os.path.expanduser(str(n.get_parameter("archivo").value))}')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.pwm(0, 0, forzar=True)
            time.sleep(0.1)
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print('\n  Adiós.')


if __name__ == '__main__':
    main()
