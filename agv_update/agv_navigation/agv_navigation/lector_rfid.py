#!/usr/bin/env python3
"""
Lector RFID de la estación (MFRC522) + aviso por MQTT.

Flujo:
  navegacion_astar publica /agv_estacionado = True al terminar de estacionarse
  -> este nodo busca la tarjeta (máx. 8 s), lee el bloque 4 y lo compara con "STATION:02"
  -> imprime el resultado en terminal
  -> publica en MQTT (HiveMQ) si la estación quedó confirmada y el AGV estacionado
  -> publica también en ROS /rfid_estacion (String JSON) para quien lo necesite.

  -> después espera al PLC en MQTT (agv_rubik_equipo/plc/resultado). Cuando llega
     "LISTO"/"DONE"/"GOOD"/"SCRAP", publica /agv_salir = True y el AGV se va a la salida más cercana.
  -> cuando el AGV llega a la salida (/agv_en_salida), lo avisa por MQTT.

Prueba sin mover el robot:
  ros2 run agv_navigation lector_rfid
  ros2 topic pub --once /agv_estacionado std_msgs/msg/Bool "{data: true}"
  (luego, en HiveMQ, publica "LISTO" en agv_rubik_equipo/plc/resultado)

3-dic: INVENTARIO EN LA TARJETA AL SALIR
  Cuando llega la señal de salida del PLC (enlace_aws publica /plc_salir; o el PLC por HiveMQ),
  ANTES de soltar al AGV este nodo escribe el inventario en la tarjeta (en inglés, 16 caracteres):
        "BOX:02 GOOD:006"      (cajas y piezas buenas acumuladas; no hay scrap)
  en el sector/bloque que elijas (parámetros sector_inventario, bloque_inventario), lo verifica
  leyéndolo y luego publica /agv_salir. Lo que se suma se elige desde el dashboard
  (/rfid_inventario, lo reenvía telemetria_mqtt) o con los parámetros cajas_por_salida / buenas_por_salida.
  Resultado por MQTT en agv_rubik_equipo/agv/rfid para el dashboard.
"""
import json
import re
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, String

# La librería MFRC522 puede estar dentro del paquete o instalada aparte
try:
    from agv_navigation import MFRC522
except ImportError:
    import MFRC522

import paho.mqtt.client as mqtt

KEY = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]
RETRIES = 3
BLOCK_STATION_ID = 4   # Sector 1, Block 0 -> "STATION:02"


class LectorRFID(Node):
    def __init__(self):
        super().__init__('lector_rfid')

        # --- Parámetros ---
        self.declare_parameter('estacion_esperada', 'STATION:02')
        # 2-dic: la orden de salir ahora llega por AWS (enlace_aws / Node-RED del equipo).
        # True = también obedece al PLC por HiveMQ como antes.
        self.declare_parameter('usar_plc_hivemq', False)
        self.declare_parameter('numero_estacion', 2)
        self.declare_parameter('timeout_lectura_s', 8.0)
        self.declare_parameter('spi_bus', 12)
        self.declare_parameter('spi_dev', 0)
        self.declare_parameter('mqtt_broker', 'broker.hivemq.com')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_topic_ubicado', 'agv_rubik_equipo/agv/ubicado')
        # CAMBIO: PLC -> AGV y avisos de salida
        self.declare_parameter('mqtt_topic_plc', 'agv_rubik_equipo/plc/resultado')
        self.declare_parameter('mqtt_topic_listo', 'agv_rubik_equipo/agv/listo')
        self.declare_parameter('palabras_plc_ok', ['LISTO', 'DONE', 'GOOD', 'SCRAP', 'TRUE', 'SALIR', 'OK'])
        self.declare_parameter('exigir_estacion_confirmada', True)  # Ignora al PLC si no se confirmó la estación
        # --- 3-dic: inventario que se escribe en la tarjeta antes de salir ---
        self.declare_parameter('escribir_inventario_al_salir', True)
        self.declare_parameter('sector_inventario', 2)        # sector 2 ...
        self.declare_parameter('bloque_inventario', 0)        # ... bloque 0 del sector = bloque 8
        self.declare_parameter('modo_inventario', 'sumar')    # 'sumar' a lo que ya tiene | 'reemplazar'
        self.declare_parameter('cajas_por_salida', 1)
        self.declare_parameter('buenas_por_salida', 3)
        self.declare_parameter('salir_si_falla_escritura', True)  # False = se queda hasta que se pueda escribir
        self.declare_parameter('intentos_escritura', 3)
        self.declare_parameter('mqtt_topic_rfid', 'agv_rubik_equipo/agv/rfid')

        # --- RFID ---
        bus = int(self.get_parameter('spi_bus').value)
        dev = int(self.get_parameter('spi_dev').value)
        self.R = MFRC522.MFRC522(bus=bus, dev=dev)
        self.ocupado = False
        self.lock = threading.Lock()
        self.esperando_plc = False
        self.cajas = int(self.get_parameter('cajas_por_salida').value)
        self.buenas = int(self.get_parameter('buenas_por_salida').value)

        # --- MQTT ---
        self.mqtt_ok = False
        try:
            self.mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
        except AttributeError:
            self.mqtt = mqtt.Client()                                   # paho-mqtt 1.x
        self.mqtt.on_connect = self.on_mqtt_connect
        self.mqtt.on_disconnect = self.on_mqtt_disconnect
        self.mqtt.on_message = self.on_mqtt_message
        broker = self.get_parameter('mqtt_broker').value
        port = int(self.get_parameter('mqtt_port').value)
        try:
            self.mqtt.connect_async(broker, port, 60)
            self.mqtt.loop_start()     # hilo propio, reconecta solo
        except Exception as e:
            self.get_logger().error(f'[MQTT] No se pudo iniciar la conexión: {e}')

        # --- ROS ---
        # TRANSIENT_LOCAL: si este nodo arranca después de que el AGV ya se estacionó, igual recibe el aviso
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/agv_estacionado', self.estacionado_cb, qos)
        self.res_pub = self.create_publisher(String, '/rfid_estacion', 10)
        # CAMBIO: orden de salida para navegacion_astar y aviso de llegada a la salida
        self.salir_pub = self.create_publisher(Bool, '/agv_salir', 10)
        self.create_subscription(String, '/agv_en_salida', self.en_salida_cb, qos)
        # 3-dic: señal de salida del PLC (enlace_aws) e inventario desde el dashboard
        self.create_subscription(Bool, '/plc_salir', self.plc_salir_cb, 10)
        self.create_subscription(String, '/rfid_inventario', self.inventario_cb, 10)
        self.create_timer(5.0, self.anunciar_inventario)

        self.get_logger().info(
            f'Lector RFID listo (SPI bus={bus}, dev={dev}). Esperando /agv_estacionado...')

    # ------------------------------------------------------------------ MQTT
    def on_mqtt_connect(self, client, userdata, flags, reason_code, properties=None):
        self.mqtt_ok = True
        topic_plc = self.get_parameter('mqtt_topic_plc').value
        client.subscribe(topic_plc, qos=1)     # se re-suscribe solo si se reconecta
        self.get_logger().info(
            f'[MQTT] Conectado a {self.get_parameter("mqtt_broker").value} ({reason_code}). '
            f'Escuchando PLC en {topic_plc}')

    def on_mqtt_message(self, client, userdata, msg):
        payload = msg.payload.decode('utf-8', errors='ignore').strip()
        self.get_logger().info(f'[MQTT RX] {msg.topic} -> {payload}')
        if msg.topic != self.get_parameter('mqtt_topic_plc').value:
            return
        if not bool(self.get_parameter('usar_plc_hivemq').value):
            self.get_logger().info('[PLC] Mensaje por HiveMQ ignorado: la salida la manda AWS (enlace_aws).')
            return
        texto = payload.upper()
        palabras = [p.upper() for p in self.get_parameter('palabras_plc_ok').value]
        if not any(p in texto for p in palabras):
            self.get_logger().warn(f'[PLC] Mensaje no reconocido. Usa alguno de: {palabras}')
            return
        if bool(self.get_parameter('exigir_estacion_confirmada').value) and not self.esperando_plc:
            self.get_logger().warn('[PLC] Aviso ignorado: no hay una estación confirmada esperando al PLC.')
            return

        self.esperando_plc = False
        self.get_logger().info(
            '======================================================\n'
            '  ✓ PLC TERMINÓ: piezas listas. Escribo el inventario y el AGV sale.\n'
            '======================================================')
        threading.Thread(target=self.escribir_y_salir, daemon=True).start()
        self.publicar_mqtt({'status': 'SALIENDO', 'plc': payload,
                            't': time.strftime('%Y-%m-%d %H:%M:%S')},
                           topic=self.get_parameter('mqtt_topic_listo').value)

    def en_salida_cb(self, msg):
        try:
            datos = json.loads(msg.data)
        except Exception:
            datos = {'raw': msg.data}
        datos.update({'status': 'EN_SALIDA', 't': time.strftime('%Y-%m-%d %H:%M:%S')})
        self.get_logger().info(f'[SALIDA] AGV llegó a la salida {datos.get("salida")}')
        self.publicar_mqtt(datos, topic=self.get_parameter('mqtt_topic_listo').value)

    def on_mqtt_disconnect(self, client, userdata, *args):
        self.mqtt_ok = False
        self.get_logger().warn('[MQTT] Desconectado (reintentando solo)...')

    def publicar_mqtt(self, payload, topic=None, log=True):
        topic = topic or self.get_parameter('mqtt_topic_ubicado').value
        texto = json.dumps(payload)
        if not self.mqtt_ok:
            if log:
                self.get_logger().warn('[MQTT] Sin conexión todavía; se intenta publicar igual.')
        info = self.mqtt.publish(topic, texto, qos=1)
        if log:
            self.get_logger().info(f'[MQTT TX] {topic} -> {texto} (rc={info.rc})')

    # ------------------------------------------------------------------ RFID
    def select_card(self):
        R = self.R
        for _ in range(RETRIES):
            st, _ = R.MFRC522_Request(R.PICC_REQALL)
            if st == R.MI_OK:
                st, uid = R.MFRC522_Anticoll1()
                if st == R.MI_OK and len(uid) >= 5 and R.MFRC522_PcdSelect1(uid) == 1:
                    return uid
            R.MFRC522_Read(0)
            time.sleep(0.02)
        return None

    def read_text(self, uid, block):
        R = self.R
        if uid is not None and R.MFRC522_Auth(R.PICC_AUTHENT1A, block, KEY, uid) == R.MI_OK:
            data = R.MFRC522_Read(block)
            R.MFRC522_StopCrypto1()
            if data and len(data) == 16:
                return "".join(chr(b) for b in bytes(data).rstrip(b"\x00") if 32 <= b < 127)
        R.MFRC522_StopCrypto1()
        return None

    @staticmethod
    def uid_str(uid):
        return "".join('{0:02x}'.format(b) for b in uid[:4]) if uid else "N/A"

    # ------------------------------------------------------------------ 3-dic: INVENTARIO
    def bloque_inv(self):
        s = int(self.get_parameter('sector_inventario').value)
        b = int(self.get_parameter('bloque_inventario').value)
        if not (0 <= b <= 2) or (s == 0 and b == 0) or s < 0 or s > 15:
            raise ValueError(f'sector {s} / bloque {b} no válido (bloque 0-2; el 3 son las llaves)')
        return 4 * s + b

    @staticmethod
    def parsear_inv(texto):
        m = re.search(r'BOX:(\d+).*?GOOD:(\d+)', texto or '')
        return (int(m.group(1)), int(m.group(2))) if m else (0, 0)

    @staticmethod
    def texto_inv(cajas, buenas):
        return f'BOX:{min(cajas, 99):02d} GOOD:{min(buenas, 999):03d}'   # 15 caracteres

    def write_text(self, uid, block, texto):
        R = self.R
        if not hasattr(R, 'MFRC522_Write'):
            raise RuntimeError('la librería MFRC522 no tiene MFRC522_Write()')
        datos = list(texto.encode('ascii', 'replace')[:16].ljust(16, b'\x00'))
        uid = self.select_card() or uid    # re-selecciona: después de leer no acepta otra autenticación
        if R.MFRC522_Auth(R.PICC_AUTHENT1A, block, KEY, uid) != R.MI_OK:
            R.MFRC522_StopCrypto1()
            return False
        R.MFRC522_Write(block, datos)
        R.MFRC522_StopCrypto1()
        time.sleep(0.05)
        return self.read_text(self.select_card() or uid, block) == texto

    def inventario_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get('accion') == 'escribir_inventario':
            self.get_logger().info('[INVENTARIO] Escritura manual pedida desde el dashboard.')
            threading.Thread(target=self.escribir_inventario, kwargs={'manual': True}, daemon=True).start()
            return
        try:
            self.cajas = max(0, int(d.get('cajas', self.cajas)))
            self.buenas = max(0, int(d.get('buenas', self.buenas)))
        except (TypeError, ValueError):
            return
        self.get_logger().info(f'[INVENTARIO] Al salir se sumará: {self.cajas} caja(s), {self.buenas} piezas buenas.')
        self.anunciar_inventario(estado='CONFIGURADO')

    def anunciar_inventario(self, estado='PENDIENTE'):
        try:
            b = self.bloque_inv()
        except ValueError:
            b = -1
        self.publicar_mqtt({'tipo': 'inventario', 'estado': estado, 'cajas': self.cajas, 'buenas': self.buenas,
                            'modo': self.get_parameter('modo_inventario').value, 'bloque': b,
                            'sector': int(self.get_parameter('sector_inventario').value)},
                           topic=self.get_parameter('mqtt_topic_rfid').value, log=False)

    def escribir_inventario(self, manual=False):
        """Lee lo que tiene la tarjeta, suma (o reemplaza) y escribe. Regresa (ok, texto)."""
        with self.lock:
            if self.ocupado:
                return False, 'lector ocupado'
            self.ocupado = True
        try:
            b = self.bloque_inv()
            ok, texto, antes = False, None, None
            for intento in range(int(self.get_parameter('intentos_escritura').value)):
                uid = None
                t0 = time.time()
                while uid is None and time.time() - t0 < 4.0:
                    uid = self.select_card()
                    time.sleep(0.05)
                if uid is None:
                    continue
                antes = self.read_text(uid, b)
                c0, g0 = self.parsear_inv(antes)
                if self.get_parameter('modo_inventario').value == 'reemplazar':
                    c0, g0 = 0, 0
                texto = self.texto_inv(c0 + self.cajas, g0 + self.buenas)
                if self.write_text(uid, b, texto):
                    ok = True
                    break
                time.sleep(0.2)
            if ok:
                self.get_logger().info(f'[INVENTARIO] ✓ Tarjeta: "{antes}" -> "{texto}" (bloque {b})')
            else:
                self.get_logger().error(f'[INVENTARIO] ✗ No se pudo escribir el inventario (bloque {b}).')
            self.publicar_mqtt({'tipo': 'escritura', 'ok': ok, 'antes': antes, 'texto': texto, 'bloque': b,
                                'sector': int(self.get_parameter('sector_inventario').value), 'manual': manual,
                                't': time.strftime('%Y-%m-%d %H:%M:%S')},
                               topic=self.get_parameter('mqtt_topic_rfid').value)
            return ok, texto
        except Exception as e:
            self.get_logger().error(f'[INVENTARIO] Error: {e}')
            self.publicar_mqtt({'tipo': 'escritura', 'ok': False, 'error': str(e)},
                               topic=self.get_parameter('mqtt_topic_rfid').value)
            return False, None
        finally:
            with self.lock:
                self.ocupado = False

    def plc_salir_cb(self, msg):
        if not msg.data:
            return
        self.get_logger().info('[PLC] Señal de salida recibida (AWS).')
        threading.Thread(target=self.escribir_y_salir, daemon=True).start()

    def escribir_y_salir(self):
        confirmada = self.esperando_plc or not bool(self.get_parameter('exigir_estacion_confirmada').value)
        self.esperando_plc = False
        if bool(self.get_parameter('escribir_inventario_al_salir').value) and confirmada:
            while True:
                ok, _ = self.escribir_inventario()
                if ok or bool(self.get_parameter('salir_si_falla_escritura').value):
                    break
                self.get_logger().warn('[INVENTARIO] Reintentando en 2 s (salir_si_falla_escritura=false)...')
                time.sleep(2.0)
        elif not confirmada:
            self.get_logger().warn('[INVENTARIO] La estación no se confirmó: no escribo, solo dejo salir al AGV.')
        self.salir_pub.publish(Bool(data=True))
        self.get_logger().info('[PLC] /agv_salir -> el AGV sale.')
        self.publicar_mqtt({'status': 'SALIENDO', 't': time.strftime('%Y-%m-%d %H:%M:%S')},
                           topic=self.get_parameter('mqtt_topic_listo').value)

    # ------------------------------------------------------------------ Flujo
    def estacionado_cb(self, msg):
        if not msg.data:
            return
        with self.lock:
            if self.ocupado:
                self.get_logger().warn('[RFID] Ya hay una lectura en curso; aviso ignorado.')
                return
            self.ocupado = True
        # La lectura bloquea hasta 8 s: se hace en otro hilo para no trabar ROS
        threading.Thread(target=self.leer_y_reportar, daemon=True).start()

    def leer_y_reportar(self):
        try:
            esperada = self.get_parameter('estacion_esperada').value
            timeout = float(self.get_parameter('timeout_lectura_s').value)
            self.get_logger().info(f'[RFID] AGV estacionado. Buscando tarjeta (máx {timeout:.0f} s)...')

            uid = None
            t0 = time.time()
            while time.time() - t0 < timeout:
                uid = self.select_card()
                if uid is not None:
                    break
                time.sleep(0.05)

            if uid is None:
                self.get_logger().error('[RFID] ✗ No se detectó tarjeta RFID frente al lector.')
                self.reportar(False, None, None, 'SIN_TARJETA')
                return

            leido = self.read_text(uid, BLOCK_STATION_ID)
            self.R.MFRC522_StopCrypto1()
            self.get_logger().info(
                f'[RFID] Tarjeta UID {self.uid_str(uid)} | bloque {BLOCK_STATION_ID}: '
                f'"{leido}" | esperado: "{esperada}"')

            if leido == esperada:
                self.get_logger().info(
                    '======================================================\n'
                    f'  ✓ ESTACIÓN CONFIRMADA: {leido}\n'
                    '  AGV estacionado y validado. Aviso enviado por MQTT.\n'
                    '======================================================')
                self.esperando_plc = True
                self.reportar(True, uid, leido, 'OK')
                if bool(self.get_parameter('usar_plc_hivemq').value):
                    self.get_logger().info(
                        f'[PLC] Esperando que el PLC termine en {self.get_parameter("mqtt_topic_plc").value}...')
                else:
                    self.get_logger().info('[AWS] Estación confirmada -> enlace_aws avisa en_estacion=true '
                                           'y espera la orden de salir de Node-RED.')
            else:
                self.get_logger().error(
                    f'[RFID] ✗ ESTACIÓN INCORRECTA o tarjeta sin programar: '
                    f'leído "{leido}", se esperaba "{esperada}".')
                self.reportar(False, uid, leido, 'ESTACION_INCORRECTA')
        except Exception as e:
            self.get_logger().error(f'[RFID] Error leyendo la tarjeta: {e}')
            self.reportar(False, None, None, f'ERROR: {e}')
        finally:
            with self.lock:
                self.ocupado = False

    def reportar(self, ok, uid, leido, estado):
        payload = {
            'ubicado': True,                  # el AGV está estacionado
            'estacion_confirmada': ok,        # la tarjeta dice la estación correcta
            'estacion': int(self.get_parameter('numero_estacion').value),
            'leido': leido,
            'uid': self.uid_str(uid),
            'estado': estado,
            't': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        self.publicar_mqtt(payload)
        self.res_pub.publish(String(data=json.dumps(payload)))


def main(args=None):
    rclpy.init(args=args)
    nodo = LectorRFID()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            nodo.mqtt.loop_stop()
            nodo.mqtt.disconnect()
        except Exception:
            pass
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
