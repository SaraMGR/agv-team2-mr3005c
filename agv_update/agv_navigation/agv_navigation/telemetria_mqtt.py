#!/usr/bin/env python3
"""
TELEMETRÍA DEL AGV -> MQTT (para Node-RED / Process Simulate).

Escucha lo que publica navegacion_astar y lo reenvía por MQTT en JSON:

  agv_rubik_equipo/agv/pose    (5 veces por segundo)
      {"t": 1733.12, "x": 1.234, "y": 0.456, "yaw": 90.0, "estado": "AVANZANDO",
       "pwm_l": 108, "pwm_r": 104, "gz": -0.4, "ticks_l": 52310}     <- 3-dic: para el dashboard
         pwm_l/pwm_r = último /motors_pwm, gz = /imu/data angular_velocity.z en °/s, ticks_l = /wheel_ticks[0]

  agv_rubik_equipo/agv/evento  (cada vez que pasa algo)
      INICIO        {"id": 1, "estacion": 2}            (id 0 = modo prueba)
      GIRO_INICIO   {"objetivo": 90.0, "grados": 90.0, "direccion": "IZQUIERDA" | "DERECHA"}
      GIRO_FIN      {"objetivo": 90.0}
      AVANCE_INICIO {"distancia": 1.0, "rumbo": 0.0, "direccion": "ADELANTE" | "ATRAS",
                     "destino_x": 1.0, "destino_y": 0.0}
      AVANCE_FIN    {"error_lateral_cm": -0.1}
      LLEGADA / FIN {"estacion": 1}
      SALIDA        {"salida": 2}
    Todos traen además "t", "x", "y" (metros) y "yaw" (grados; 0 = +X, positivo = izquierda).

Uso (en otra terminal, junto con navegacion_astar):
  ros2 run agv_navigation telemetria_mqtt
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String, Int32, Int32MultiArray
from sensor_msgs.msg import Imu

import paho.mqtt.client as mqtt


class TelemetriaMQTT(Node):
    def __init__(self):
        super().__init__('telemetria_mqtt')
        self.declare_parameter('mqtt_broker', 'broker.hivemq.com')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('topic_pose', 'agv_rubik_equipo/agv/pose')
        self.declare_parameter('topic_evento', 'agv_rubik_equipo/agv/evento')
        self.declare_parameter('pose_hz', 5.0)
        # 3-dic: órdenes del dashboard -> /agv_orden (la navegación las espera en vez del menú)
        self.declare_parameter('topic_cmd', 'agv_rubik_equipo/agv/cmd')

        self.pose = None
        self.estado = 'ESPERANDO'
        self.activo = False      # solo manda pose después del INICIO (cuando ya identificó el ID)
        self.pwm = None          # 3-dic: datos extra para el dashboard
        self.gz = None
        self.ticks_l = None

        self.mqtt_ok = False
        try:
            self.cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
        except AttributeError:
            self.cli = mqtt.Client()                                   # paho-mqtt 1.x
        self.cli.on_connect = self.on_connect
        self.cli.on_disconnect = self.on_disconnect
        self.cli.on_message = self.on_message
        self.orden_pub = self.create_publisher(Int32, '/agv_orden', 10)
        self.control_pub = self.create_publisher(String, '/agv_control', 10)     # PARO / REANUDAR / CANCELAR
        self.inv_pub = self.create_publisher(String, '/rfid_inventario', 10)     # inventario para lector_rfid
        self.plc_pub = self.create_publisher(Bool, '/plc_salir', 10)             # señal de PLC de prueba (dashboard)
        broker = str(self.get_parameter('mqtt_broker').value)
        port = int(self.get_parameter('mqtt_port').value)
        self.cli.connect_async(broker, port, 60)
        self.cli.loop_start()

        self.create_subscription(PoseStamped, '/robot_pose', self.pose_cb, 10)
        self.create_subscription(String, '/agv_evento', self.evento_cb, 20)
        self.create_subscription(Int32MultiArray, '/motors_pwm', self.pwm_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.ticks_cb, 10)
        self.create_timer(1.0 / float(self.get_parameter('pose_hz').value), self.enviar_pose)
        self.get_logger().info(f'Telemetría lista -> {broker}:{port}  '
                               f'({self.get_parameter("topic_pose").value}, {self.get_parameter("topic_evento").value})')

    def on_connect(self, client, userdata, flags, reason_code, properties=None):
        self.mqtt_ok = True
        client.subscribe(str(self.get_parameter('topic_cmd').value), qos=1)
        self.get_logger().info(f'[MQTT] Conectado ({reason_code}). Escuchando órdenes en {self.get_parameter("topic_cmd").value}')
        client.publish('agv_rubik_equipo/agv/evento', json.dumps({'evento': 'TELEMETRIA', 'version': '3dic-c',
                       'acciones': ['ir', 'paro', 'reanudar', 'cancelar', 'ignorar_obstaculos', 'detectar_obstaculos',
                                    'inventario', 'escribir_inventario', 'plc_salir']}), qos=1, retain=True)

    def on_message(self, client, userdata, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        acc = d.get('accion')
        self.get_logger().info(f'[CMD] {m.topic} -> {d}')
        mapa = {'paro': 'PARO', 'reanudar': 'REANUDAR', 'cancelar': 'CANCELAR',
                'ignorar_obstaculos': 'IGNORAR_OBST', 'detectar_obstaculos': 'DETECTAR_OBST'}
        if acc in mapa:
            self.get_logger().warn(f'[CONTROL] Dashboard: {acc.upper()}')
            self.control_pub.publish(String(data=mapa[acc]))
            return
        if acc == 'plc_salir':
            self.get_logger().warn('[PLC] Señal de salida SIMULADA desde el dashboard -> /plc_salir')
            self.plc_pub.publish(Bool(data=True))
            self.cli.publish('agv_rubik_equipo/agv/evento', json.dumps({'evento': 'PLC_SIMULADO', 't': round(time.time(), 2)}), qos=1)
            return
        if acc in ('inventario', 'escribir_inventario'):
            self.get_logger().info(f'[INVENTARIO] Dashboard: {d}')
            self.inv_pub.publish(String(data=json.dumps(d)))
            return
        if acc != 'ir':
            return
        try:
            est = int(d.get('estacion'))
        except (TypeError, ValueError):
            return
        if est not in (1, 2, 3, 4):
            self.get_logger().warn(f'[ORDEN] Estación inválida: {d}')
            return
        self.get_logger().info(f'[ORDEN] Dashboard: ir a la estación {est} -> /agv_orden')
        self.orden_pub.publish(Int32(data=est))

    def on_disconnect(self, client, userdata, *args):
        self.mqtt_ok = False
        self.get_logger().warn('[MQTT] Desconectado (reintentando solo)...')

    def pose_cb(self, msg):
        q = msg.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw)

    def pwm_cb(self, msg):
        if len(msg.data) >= 2:
            self.pwm = (int(msg.data[0]), int(msg.data[1]))

    def imu_cb(self, msg):
        self.gz = math.degrees(msg.angular_velocity.z)

    def ticks_cb(self, msg):
        if len(msg.data) >= 1:
            self.ticks_l = int(msg.data[0])

    def evento_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        ev = d.get('evento', '')
        if ev == 'INICIO':
            self.activo = True
        self.estado = {'GIRO_INICIO': 'GIRANDO', 'GIRO_FIN': 'PARADO', 'AVANCE_INICIO': 'AVANZANDO',
                       'AVANCE_FIN': 'PARADO', 'LLEGADA': 'LLEGADA', 'FIN': 'FIN',
                       'SALIDA': 'FIN', 'INICIO': 'PARADO'}.get(ev, self.estado)
        if ev == 'AVANCE_INICIO' and d.get('direccion') == 'ATRAS':
            self.estado = 'RETROCEDIENDO'
        texto = json.dumps(d)
        self.cli.publish(str(self.get_parameter('topic_evento').value), texto, qos=1)
        self.get_logger().info(f'[EVENTO] {texto}')

    def enviar_pose(self):
        if not self.activo or self.pose is None:
            return
        x, y, yaw = self.pose
        d = {'t': round(time.time(), 2), 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 1),
             'estado': self.estado}
        if self.pwm is not None:
            d['pwm_l'], d['pwm_r'] = self.pwm
        if self.gz is not None:
            d['gz'] = round(self.gz, 2)
        if self.ticks_l is not None:
            d['ticks_l'] = self.ticks_l
        self.cli.publish(str(self.get_parameter('topic_pose').value), json.dumps(d), qos=0)


def main(args=None):
    rclpy.init(args=args)
    n = TelemetriaMQTT()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.cli.loop_stop()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
