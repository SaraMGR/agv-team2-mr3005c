#!/usr/bin/env python3
"""
SIMULADOR DE TELEMETRÍA DEL AGV (no necesita el AGV ni ROS).

Manda por MQTT exactamente el mismo formato que telemetria_mqtt, como si el AGV hiciera un recorrido:
  agv_rubik_equipo/agv/pose    -> {"t", "x", "y", "yaw", "estado"}   (5 veces por segundo)
  agv_rubik_equipo/agv/evento  -> INICIO, AVANCE_INICIO, AVANCE_FIN, GIRO_INICIO, GIRO_FIN, LLEGADA, FIN

Se corre en el AGV o en cualquier compu con Python:
    pip install paho-mqtt          (en el AGV ya está)
    python3 simular_telemetria.py                  # un cuadrado de 1 m
    python3 simular_telemetria.py --repetir        # lo repite sin parar (Ctrl+C para salir)
    python3 simular_telemetria.py --secuencia "A1.0;G90;A2.0;G180;A1.0"   # otro recorrido
Secuencia: A<m> avanza, R<m> retrocede, G<grados> gira a ese ángulo (0 = +X, positivo = izquierda).
"""
import argparse
import json
import math
import time

import paho.mqtt.client as mqtt

BROKER = 'broker.hivemq.com'
PUERTO = 1883
TOPIC_POSE = 'agv_rubik_equipo/agv/pose'
TOPIC_EVENTO = 'agv_rubik_equipo/agv/evento'

VEL_M_S = 0.25        # velocidad de avance parecida al AGV real
VEL_GIRO_DPS = 60.0   # velocidad de giro
PAUSA_S = 0.4         # pausa entre movimientos (como el AGV real)


def norm(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


class Sim:
    def __init__(self, cli, hz):
        self.cli = cli
        self.dt = 1.0 / hz
        self.x = self.y = self.yaw = 0.0
        self.estado = 'PARADO'

    def pose(self):
        d = {'t': round(time.time(), 2), 'x': round(self.x, 3), 'y': round(self.y, 3),
             'yaw': round(self.yaw, 1), 'estado': self.estado}
        self.cli.publish(TOPIC_POSE, json.dumps(d), qos=0)
        print(f'  pose  x={self.x:6.3f}  y={self.y:6.3f}  yaw={self.yaw:6.1f}  {self.estado}')

    def evento(self, tipo, **datos):
        d = {'evento': tipo, 't': round(time.time(), 3), 'x': round(self.x, 3), 'y': round(self.y, 3),
             'yaw': round(self.yaw, 1)}
        d.update(datos)
        self.cli.publish(TOPIC_EVENTO, json.dumps(d), qos=1)
        print(f'EVENTO {json.dumps(d)}')

    def esperar(self, seg):
        fin = time.time() + seg
        while time.time() < fin:
            self.pose()
            time.sleep(self.dt)

    def avanzar(self, d):
        atras = d < 0
        d = abs(d)
        a = math.radians(self.yaw)
        sgn = -1.0 if atras else 1.0
        self.evento('AVANCE_INICIO', distancia=round(d, 3), rumbo=round(self.yaw, 1),
                    direccion='ATRAS' if atras else 'ADELANTE',
                    destino_x=round(self.x + sgn * d * math.cos(a), 3),
                    destino_y=round(self.y + sgn * d * math.sin(a), 3))
        self.estado = 'RETROCEDIENDO' if atras else 'AVANZANDO'
        hecho = 0.0
        while hecho < d:
            paso = min(VEL_M_S * self.dt, d - hecho)
            self.x += sgn * paso * math.cos(a)
            self.y += sgn * paso * math.sin(a)
            hecho += paso
            self.pose()
            time.sleep(self.dt)
        self.estado = 'PARADO'
        self.evento('AVANCE_FIN', error_lateral_cm=0.0)
        self.esperar(PAUSA_S)

    def girar(self, objetivo):
        dif = norm(objetivo - self.yaw)
        if abs(dif) < 0.5:
            return
        self.evento('GIRO_INICIO', objetivo=round(objetivo, 1), grados=round(abs(dif), 1),
                    direccion='IZQUIERDA' if dif > 0 else 'DERECHA')
        self.estado = 'GIRANDO'
        sgn = 1.0 if dif > 0 else -1.0
        hecho = 0.0
        while hecho < abs(dif):
            paso = min(VEL_GIRO_DPS * self.dt, abs(dif) - hecho)
            self.yaw = norm(self.yaw + sgn * paso)
            hecho += paso
            self.pose()
            time.sleep(self.dt)
        self.yaw = norm(objetivo)
        self.estado = 'PARADO'
        self.evento('GIRO_FIN', objetivo=round(objetivo, 1))
        self.esperar(PAUSA_S)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secuencia', default='A1.0;G90;A1.0;G180;A1.0;G-90;A1.0;G0')
    ap.add_argument('--hz', type=float, default=5.0)
    ap.add_argument('--repetir', action='store_true')
    args = ap.parse_args()

    try:
        cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        cli = mqtt.Client()
    print(f'Conectando a {BROKER}:{PUERTO}...')
    cli.connect(BROKER, PUERTO, 60)
    cli.loop_start()
    time.sleep(1.0)

    pasos = [p for p in args.secuencia.replace(' ', '').split(';') if p]
    try:
        while True:
            sim = Sim(cli, args.hz)
            sim.evento('INICIO', id=0, prueba=args.secuencia)
            sim.esperar(1.0)
            for p in pasos:
                letra, v = p[0].upper(), float(p[1:])
                if letra == 'A':
                    sim.avanzar(v)
                elif letra == 'R':
                    sim.avanzar(-v)
                elif letra == 'G':
                    sim.girar(v)
            sim.evento('LLEGADA', estacion=0)
            sim.evento('FIN', estacion=0)
            sim.esperar(2.0)
            if not args.repetir:
                break
    except KeyboardInterrupt:
        pass
    finally:
        time.sleep(0.5)
        cli.loop_stop()
        cli.disconnect()
        print('Listo.')


if __name__ == '__main__':
    main()
