#!/usr/bin/env python3
"""
ENLACE AGV <-> Node-RED por AWS IoT Core (formato del equipo: mps/agv/estado y mps/agv/cmd).
Basado en agv_rubik.py (EnlaceAGV) de Carlos, conectado a la navegación del AGV.

  Publica  mps/agv/estado  cada 1 s (y uno inmediato al llegar / irse):
      {"latido": n, "en_estacion": true/false, "bateria": null, "nota": "...", "ts": ...,
       "x": 1.23, "y": 0.45, "yaw": 90.0}        <- x, y, yaw solo si incluir_pose = true
  Escucha  mps/agv/cmd : cuando llega "salir_nuevo": true -> publica /agv_salir (el AGV se va).

  en_estacion = true  cuando lector_rfid confirma la tarjeta correcta (/rfid_estacion, STATION:02)
  en_estacion = false cuando sale (llega la orden de salir) o cuando el AGV va a otra cosa.
  nota = lo que está haciendo el AGV (sale de /agv_evento): "GIRANDO a 90", "AVANZANDO 1.00 m", ...

Certificados (los da Carlos; NO se suben a GitHub ni se mandan por chat), en la carpeta 'carpeta_certs':
  agv-certificate.pem.crt   agv-private.pem.key   AmazonRootCA1.pem

Uso:
  ros2 run agv_navigation enlace_aws
  (prueba sin AGV: ros2 run agv_navigation enlace_aws --ros-args -p prueba_teclado:=true
   y con Enter cambia llegar/irse de la estación)
"""
import json
import math
import os
import ssl
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped

import paho.mqtt.client as mqtt

T_ESTADO, T_CMD = 'mps/agv/estado', 'mps/agv/cmd'


class EnlaceAWS(Node):
    def __init__(self):
        super().__init__('enlace_aws')
        self.declare_parameter('endpoint', 'ak8ghhovj2pub-ats.iot.us-east-1.amazonaws.com')
        self.declare_parameter('client_id', 'agv-rubik')
        self.declare_parameter('carpeta_certs', '~/agv_aws')
        self.declare_parameter('incluir_pose', True)    # agrega x, y, yaw al mensaje de estado
        self.declare_parameter('prueba_teclado', False)
        # Batería ESTIMADA por tiempo de uso (la power bank no reporta su carga):
        # horas_bateria = cuánto dura llena; bateria_cargada:=true al arrancar con la power bank recién cargada.
        # Se guarda en carpeta_certs/bateria.json para no volver a 100% en cada reinicio.
        self.declare_parameter('horas_bateria', 5.0)
        self.declare_parameter('bateria_cargada', False)
        # 3-dic: copia de mps/agv/estado a HiveMQ para el dashboard web (el navegador no puede usar los certificados de AWS)
        self.declare_parameter('espejo_hivemq', True)
        # 3-dic: la señal de salida va primero al lector (/plc_salir): escribe el inventario en la tarjeta
        # y él publica /agv_salir. False = directo a /agv_salir como antes.
        self.declare_parameter('salida_via_lector', True)
        self.declare_parameter('broker_hivemq', 'broker.hivemq.com')
        self.declare_parameter('topic_espejo', 'agv_rubik_equipo/agv/estado')

        carpeta = os.path.expanduser(str(self.get_parameter('carpeta_certs').value))
        cert = os.path.join(carpeta, 'agv-certificate.pem.crt')
        key = os.path.join(carpeta, 'agv-private.pem.key')
        ca = os.path.join(carpeta, 'AmazonRootCA1.pem')
        faltan = [f for f in (cert, key, ca) if not os.path.exists(f)]
        if faltan:
            self.get_logger().error('Faltan certificados: ' + ', '.join(faltan))
            raise SystemExit(1)

        self.archivo_bat = os.path.join(carpeta, 'bateria.json')
        self.bat_restante_s = float(self.get_parameter('horas_bateria').value) * 3600.0
        if not bool(self.get_parameter('bateria_cargada').value):
            try:
                with open(self.archivo_bat) as f:
                    self.bat_restante_s = float(json.load(f)['restante_s'])
            except (OSError, ValueError, KeyError):
                pass
        self.t_bat = time.time()
        self._en_estacion = False
        self._latido = 0
        self._ultimo_cmd = 0.0
        self.respuesta = {}
        self.nota = 'ENCENDIDO'
        self.pose = None
        self.lock = threading.Lock()

        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                             client_id=str(self.get_parameter('client_id').value))
        self.c.tls_set(ca_certs=ca, certfile=cert, keyfile=key, tls_version=ssl.PROTOCOL_TLS_CLIENT)
        self.c.reconnect_delay_set(1, 10)
        self.c.on_connect = self._conectado
        self.c.on_message = self._mensaje
        self.c.on_disconnect = lambda *a: self.get_logger().warn('[AWS] Desconectado, reintentando...')
        self.c.connect_async(str(self.get_parameter('endpoint').value), 8883, keepalive=30)
        self.c.loop_start()

        # 3-dic: espejo a HiveMQ (sin certificados, solo lectura para el dashboard)
        self.h = None
        if bool(self.get_parameter('espejo_hivemq').value):
            try:
                self.h = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
            except AttributeError:
                self.h = mqtt.Client()
            self.h.connect_async(str(self.get_parameter('broker_hivemq').value), 1883, 60)
            self.h.loop_start()

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/agv_estacionado', self.estacionado_cb, qos)
        # en_estacion = true SOLO cuando lector_rfid confirma la tarjeta correcta (STATION:02)
        self.create_subscription(String, '/rfid_estacion', self.rfid_cb, 10)
        self.create_subscription(String, '/agv_evento', self.evento_cb, 20)
        self.create_subscription(PoseStamped, '/robot_pose', self.pose_cb, 10)
        self.salir_pub = self.create_publisher(Bool, '/agv_salir', 10)
        self.plc_salir_pub = self.create_publisher(Bool, '/plc_salir', 10)
        self.create_timer(1.0, self.latir)
        self.create_timer(5.0, self.revisar_nodered)
        self.get_logger().info(f'Enlace AWS iniciando ({self.get_parameter("endpoint").value}, '
                               f'client_id={self.get_parameter("client_id").value})')

    # ----------------------------------------------------------- MQTT
    def _conectado(self, client, userdata, flags, rc, props=None):
        if rc == 0:
            client.subscribe(T_CMD, qos=0)
            self.get_logger().info('[AWS] Conectado. Publicando mps/agv/estado cada 1 s.')
        else:
            self.get_logger().error(f'[AWS] Error al conectar: {rc}')

    def _mensaje(self, client, userdata, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        self._ultimo_cmd = time.time()
        self.respuesta = d
        if d.get('salir_nuevo'):
            self.nota = 'SALIENDO'
            if bool(self.get_parameter('salida_via_lector').value):
                self.get_logger().info('[AWS] Node-RED: salida -> /plc_salir (el lector escribe el inventario y suelta al AGV)')
                self.plc_salir_pub.publish(Bool(data=True))
            else:
                self.get_logger().info('[AWS] Node-RED: el Handling ya tomó la pieza -> /agv_salir')
                self.salir_pub.publish(Bool(data=True))
            self.en_estacion(False)

    def publicar(self):
        with self.lock:
            self._latido += 1
            d = {'latido': self._latido, 'en_estacion': self._en_estacion, 'bateria': self.bateria(),
                 'nota': self.nota[:60], 'ts': int(time.time())}
            if bool(self.get_parameter('incluir_pose').value) and self.pose is not None:
                d['x'], d['y'], d['yaw'] = self.pose
        texto = json.dumps(d)
        self.c.publish(T_ESTADO, texto, qos=0)
        if self.h is not None:
            self.h.publish(str(self.get_parameter('topic_espejo').value), texto, qos=0)

    def bateria(self):
        """% estimado: descuenta el tiempo encendido y lo guarda cada minuto."""
        ahora = time.time()
        self.bat_restante_s = max(0.0, self.bat_restante_s - (ahora - self.t_bat))
        self.t_bat = ahora
        if self._latido % 60 == 0:
            try:
                with open(self.archivo_bat, 'w') as f:
                    json.dump({'restante_s': self.bat_restante_s, 'guardado': int(ahora)}, f)
            except OSError:
                pass
        total = float(self.get_parameter('horas_bateria').value) * 3600.0
        return int(round(100.0 * self.bat_restante_s / total)) if total > 0 else None

    def latir(self):
        if self.c.is_connected():
            self.publicar()

    def revisar_nodered(self):
        if self.c.is_connected() and self._ultimo_cmd and time.time() - self._ultimo_cmd > 5:
            self.get_logger().warn('[AWS] Más de 5 s sin mps/agv/cmd: Node-RED no contesta.',
                                   throttle_duration_sec=15)

    def en_estacion(self, valor):
        if bool(valor) != self._en_estacion:
            self._en_estacion = bool(valor)
            self.get_logger().info(f'[AWS] en_estacion = {self._en_estacion}')
            if self.c.is_connected():
                self.publicar()   # aviso inmediato

    # ----------------------------------------------------------- ROS
    def estacionado_cb(self, msg):
        if msg.data and not self._en_estacion:
            self.nota = 'ESTACIONADO, leyendo RFID'

    def rfid_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get('estacion_confirmada'):
            self.nota = f'EN ESTACIÓN {d.get("estacion")} (RFID OK, esperando Handling)'
            self.en_estacion(True)
        else:
            self.nota = f'ERROR RFID: {d.get("estado")}'[:60]
            self.get_logger().warn(f'[AWS] RFID no confirmó la estación ({d.get("estado")}): en_estacion sigue false.')

    def pose_cb(self, msg):
        q = msg.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.pose = (round(msg.pose.position.x, 3), round(msg.pose.position.y, 3), round(yaw, 1))

    def evento_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        ev = d.get('evento', '')
        if ev == 'INICIO':
            self.nota = f'INICIO desde ID {d.get("id")} a estación {d.get("estacion", "")}'
            self.en_estacion(False)
        elif ev == 'GIRO_INICIO':
            self.nota = f'GIRANDO {d.get("direccion", "").lower()} a {d.get("objetivo")}°'
        elif ev == 'AVANCE_INICIO':
            atras = d.get('direccion') == 'ATRAS'
            self.nota = f'{"RETROCEDIENDO" if atras else "AVANZANDO"} {d.get("distancia")} m a {d.get("rumbo")}°'
        elif ev in ('GIRO_FIN', 'AVANCE_FIN'):
            self.nota = 'PARADO'
        elif ev == 'LLEGADA':
            self.nota = f'LLEGÓ a estación {d.get("estacion")}'
        elif ev == 'FIN':
            self.nota = f'EN ESTACIÓN {d.get("estacion")}'
        elif ev == 'SALIDA':
            self.nota = f'EN SALIDA {d.get("salida")}'
            self.en_estacion(False)


def main(args=None):
    rclpy.init(args=args)
    n = EnlaceAWS()
    if bool(n.get_parameter('prueba_teclado').value):
        def teclado():
            print('Enter = llegar / irse de la estación')
            for _ in sys.stdin:
                n.nota = 'PRUEBA'
                n.en_estacion(not n._en_estacion)
        threading.Thread(target=teclado, daemon=True).start()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.en_estacion(False)
            time.sleep(0.5)
            n.c.loop_stop()
            n.c.disconnect()
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
