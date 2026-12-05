#!/usr/bin/env python3
# NAVEGACIÓN CON DETECCIÓN DE OBSTÁCULOS (3-dic). Copia de navegacion_astar + freno por LiDAR.
# Si algo aparece al frente durante una recta, frena, se queda quieto y, cuando se despeja,
# TERMINA LO QUE LE FALTABA de ese tramo (la distancia se sigue midiendo con el encoder, no se pierde).
# Mismo nombre de nodo (navegacion_astar_node): usa el mismo ~/rutas_agv.yaml.
#   ros2 run agv_navigation navegacion_obstaculos --ros-args --params-file ~/rutas_agv.yaml
import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Bool, Int32, Float32, Int32MultiArray, String
from sensor_msgs.msg import Imu, LaserScan
from rclpy.qos import qos_profile_sensor_data
from collections import deque
import numpy as np
import heapq
import math
import json

# Estados de la misión
CALIBRANDO_INICIO = 0
BUSCANDO_TAG_INICIAL = 1
PAUSA_LOCALIZACION = 2
PLANIFICANDO_ASTAR = 3
GIRANDO = 4
PAUSA_TRAMO = 5
AVANZANDO_TRAMO = 6
MISION_COMPLETADA = 7
ALINEANDO_RFID = 8      # CAMBIO: frente a la estación, alineándose con el tag del RFID
AVANZANDO_RFID = 9      # CAMBIO: avance final de 30 cm hacia el lector
ESTACIONADO = 10        # CAMBIO: en posición para leer el RFID
RETROCEDIENDO = 11      # CAMBIO: se despega de la estación antes de ir a la salida
SALIDA_COMPLETADA = 12  # CAMBIO: llegó a la salida más cercana
RETRO_TRAMO = 13        # CAMBIO: paso 'R' de una secuencia programada (reversa)
ESPERANDO_ORDEN = 14    # 3-dic: esperando que el dashboard diga a qué estación ir


class NavegacionAStarNode(Node):
    def __init__(self):
        super().__init__('navegacion_astar_node')

        # --- POSES DE PARADA FRENTE A APRILTAGS INICIALES (x_m, y_m, yaw_global_deg) ---
        # IMPORTANTE: (x, y) debe ser donde queda el robot cuando se detiene alineado frente al tag
        # (a la distancia en que el tag mide 'tamano_minimo_px'), no la posición del tag.
        self.estaciones_tag = {
            1: (4.30, 0.30,  90.0),  # Frente a ID 1
            2: (4.75, 3.30, -90.0),  # CAMBIO: el AGV ve el ID 2 mirando a -90° (antes decía 90 y giraba al lado equivocado)
            3: (0.45, 4.00, -90.0),  # Pasillo izquierdo frente a ID 3 mirando abajo (-Y)
            4: (0.15, 2.40,   0.0),  # Pasillo izquierdo frente a ID 4 mirando derecha (+X)
        }

        # --- PUNTO DE LLEGADA EN LA MARCA DEL PASILLO DERECHO ---
        self.declare_parameter('llegada_x', 4.80)
        self.declare_parameter('llegada_y', 3.90)
        # CAMBIO: Y de llegada según el ID de salida [ID1, ID2, ID3, ID4]
        self.declare_parameter('llegada_y_por_id', [3.80, 3.90, 3.90, 3.90])   # ID 4 de vuelta en 3.90
        # CAMBIO: X de llegada por ID. IDs 3 y 4 bajan más a la izquierda (se pasaban en la esquina)
        self.declare_parameter('llegada_x_por_id', [4.80, 4.80, 4.45, 4.45])
        self.declare_parameter('tags_inicio_validos', [1, 2, 3, 4])

        # --- CAMBIO: ESTACIÓN DESTINO ---
        # 0 = pregunta con un menú al arrancar. 1, 3, 4 = estación en el tag de ese ID.
        # 2 = estación RFID (llegada + estacionamiento + RFID + PLC + salida, como hasta ahora).
        self.declare_parameter('estacion_destino', 0)
        self.declare_parameter('estacion_rfid', 2)
        self.declare_parameter('retroceso_llegada_estacion_m', 0.20)  # Llega X m antes de la pose del tag
        self.declare_parameter('girar_al_llegar_estacion', True)      # Al llegar, queda mirando como al ver el tag
        # CAMBIO: llegada fija por estación: [x, y] o [x, y, yaw]. [0.0] = automática (20 cm antes del tag)
        self.declare_parameter('llegada_fija_est1', [0.0])
        self.declare_parameter('llegada_fija_est3', [0.0])
        self.declare_parameter('llegada_fija_est4', [-0.45, 1.15])   # Estación 4 = final de la ruta ID 3 (-0.45, 1.15)
        # Ajustes por tramo para cada pareja origen -> estación (además de los de la estación 2)
        for o in (1, 2, 3, 4):
            for d in (1, 3, 4):
                self.declare_parameter(f'ajuste_tramos_id{o}_est{d}',
                                       [0.45, 0.0] if (o, d) == (3, 4) else [0.0])
                # CAMBIO: ruta manual (sin A*): puntos [x1, y1, x2, y2, ...] que recorre en orden.
                # [0.0] = usa A*.
                self.declare_parameter(f'ruta_manual_id{o}_est{d}',
                                       [0.0, 4.00, 0.0, 1.15] if (o, d) == (3, 4) else [0.0])
        # CAMBIO: SECUENCIAS PROGRAMADAS por pareja origen -> estación (tienen prioridad sobre A* y ruta manual)
        # Pasos separados por ';':  R<m> retrocede | G<grados> gira a ángulo global | A<m> avanza
        #                           X<x> avanza hasta esa X | Y<y> avanza hasta esa Y
        #   A<m>L<m2>: avanza m metros y los últimos m2 muy lento (pwm_muy_lento). Ej.: A0.45L0.10
        #   (también X...L... y Y...L...: X-0.45L0.30 = avanza hasta x=-0.45, últimos 30 cm lento)
        # '' = no hay secuencia.
        # 3-dic: también para la estación 2 (la secuencia llega a la LLEGADA y luego hace el estacionamiento RFID)
        for o in (1, 2, 3, 4):
            for d in (1, 2, 3, 4):
                defecto = {(1, 4): 'R0.10;G180;A4.05;G90;A1.15;G0',
                           (2, 1): 'G0;A0.475;G-90;A4.00;G180;A0.75;G90',
                           (3, 3): 'G180;A0.80;G-90;A0.80;G0;A0.45L0.10',
                           # ID 2 -> estación 4: baja como hacia la estación 1 y luego va a la
                           # pose final de la ruta ID 3 -> estación 4 (-0.45, 1.15), mirando a 0°
                           (2, 4): 'G0;A0.475;G-90;A4.00;G180;X-0.45L0.30;G90;Y1.15L0.20;G0'}.get((o, d), '')
                self.declare_parameter(f'secuencia_id{o}_est{d}', defecto)
        self.declare_parameter('pwm_retro_tramo', 70)
        self.declare_parameter('pwm_muy_lento', 60)    # Velocidad del tramo lento 'L' de las secuencias
        self.secuencia_activa = False
        self.ang_secuencia = 0.0
        # ID 3 -> estación 4: gira a 180°, avanza 90 cm (45 + 45 de ajuste), gira a -90°,
        # baja hasta y = 1.15 y al final gira a 0°
        self.declare_parameter('girar_tras_ruta_manual', True)   # Al terminar una ruta manual, ¿gira al ángulo del tag?
        self.ruta_manual_activa = False
        self.retroL = 0
        self.retroR = 0

        # --- CAMBIO: FASE DE ESTACIONAMIENTO EN LA ESTACIÓN RFID ---
        self.declare_parameter('estacionar_rfid', True)     # False = se detiene en la llegada como antes
        self.declare_parameter('tag_rfid', 200)
        self.declare_parameter('angulo_estacion', 180.0)    # Giro al llegar (grados globales del mapa)
        self.declare_parameter('avance_rfid_m', 0.30)       # Avance después de confirmar el tag 200
        self.declare_parameter('tramo_lento_rfid_m', 0.10)  # Últimos metros muy lento
        self.declare_parameter('pwm_rfid', 75)              # Velocidad de los primeros 20 cm
        self.declare_parameter('pwm_rfid_lento', 60)        # Velocidad de los últimos 10 cm
        self.declare_parameter('pwm_acercar_tag_rfid', 64)  # Si el tag se ve chico, se acerca despacio
        self.declare_parameter('barrido_rfid_deg', 25.0)    # Si no ve el tag 200, lo busca girando ±25°
        self.declare_parameter('timeout_rfid_s', 25.0)

        # --- CAMBIO: SALIDAS (puntos dentro de cada corredor del mapa_anillo) ---
        # Al recibir /agv_salir (el PLC terminó) va a la salida con la ruta A* MÁS CORTA.
        self.declare_parameter('salidas_x', [4.50, 4.35, 0.70, -1.50])   # Salida 1, 2, 3, 4
        self.declare_parameter('salidas_y', [-1.90, 5.60, 6.50, 2.50])
        self.declare_parameter('retroceso_salida_m', 0.15)   # Se despega de la estación antes de girar
        self.declare_parameter('pwm_retroceso', 70)
        # CAMBIO: maniobra fija de salida (en vez de ir a la coordenada de la salida):
        # retrocede (retroceso_salida_m), gira al ángulo global indicado y avanza recto.
        self.declare_parameter('salida_fija', True)
        self.declare_parameter('salida_fija_angulo', 90.0)   # Ángulo global (90° = hacia la salida 2)
        self.declare_parameter('salida_fija_avance_m', 1.50)
        # 3-dic: al terminar en las estaciones 1, 3 y 4, espera y se va a la salida MÁS CERCANA (ruta A*).
        # (La estación 2 sigue igual: espera la orden del PLC y hace la maniobra fija.)
        self.declare_parameter('salir_tras_estacion', True)
        # 3-dic: salidas GRABADAS (grabar_rutas). Si existe secuencia_salida_est<N>, se usa en vez del A*.
        # salida_num_est<N> = a qué salida llega (para el aviso SALIDA). Estación 2: la secuencia ya incluye
        # su propio retroceso, así que no hace el retroceso automático.
        # --- 3-dic: DETECCIÓN DE OBSTÁCULOS CON EL LIDAR (solo en las rectas hacia adelante) ---
        # 3-dic: la estación se elige desde el dashboard (/agv_orden, la reenvía telemetria_mqtt).
        # False = menú en la terminal como antes.
        self.declare_parameter('orden_remota', True)
        self.declare_parameter('deteccion_obstaculos', True)
        self.declare_parameter('dist_frenado_obstaculo_m', 0.35)   # frena si algo está a menos de esto del frente
        self.declare_parameter('dist_reanudar_obstaculo_m', 0.45)  # para seguir, el frente debe estar libre hasta aquí
        self.declare_parameter('tiempo_libre_reanudar_s', 1.0)     # y así de tiempo seguido
        self.declare_parameter('ancho_ventana_obstaculo_m', 0.30)  # ancho del 'carril' que revisa al frente
        self.declare_parameter('lidar_offset_deg', 180.0)          # 3-dic: medido en el AGV (la pared al frente se veía a -178°)
        self.declare_parameter('lidar_a_frente_m', 0.10)           # del LiDAR a la defensa delantera
        self.declare_parameter('rango_min_lidar_m', 0.12)          # ignora puntos más cerca (el propio AGV)
        self.declare_parameter('timeout_scan_s', 0.6)
        self.declare_parameter('parar_sin_lidar', False)           # True = no avanza si no llega /scan
        self.declare_parameter('diagnostico_lidar', False)         # imprime el punto más cercano cada segundo
        for d in (1, 2, 3, 4):
            self.declare_parameter(f'secuencia_salida_est{d}', '')
            self.declare_parameter(f'salida_num_est{d}', 0)
        self.declare_parameter('espera_en_estacion_s', 3.0)

        # --- VELOCIDADES Y PARÁMETROS DE MOTORES ---
        self.declare_parameter('pwm_busqueda', 98)     # Era 90
        self.declare_parameter('pwm_recto', 108)       # Era 94
        self.declare_parameter('pwm_lento', 72)          # Velocidad al final de cada tramo (era 66)
        self.declare_parameter('rampa_pwm_s', 180.0)     # Aceleración suave al arrancar cada recta (PWM por segundo)
        self.declare_parameter('dist_frenado', 0.25)     # Metros antes del final en que baja a pwm_lento (era 0.20)
        self.declare_parameter('pwm_giro', 96)         # Máximo del giro (ahora frena suave, era 86)
        # 'auto' = detecta si un encoder no cuenta y usa solo el otro | 'izq' | 'der' | 'ambos'
        self.declare_parameter('encoder_unico', 'izq')   # 2-dic: el derecho falla a ratos -> solo izquierdo
        self.enc_ref = None
        self.enc_modo = None
        self.declare_parameter('ticks_por_metro', 2245.0)   # Calibrado 2-dic: rueda izquierda sola
        self.declare_parameter('tol_giro', 1.5)          # Era 2.5: cada grado = 6 cm de desvío en 3.6 m

        # PID Recta (IMU)
        self.declare_parameter('kp_yaw', 4.6)    # 2-dic: +15% (se ladeaba un poco)
        self.declare_parameter('ki_yaw', 0.45)   # 2-dic: corrige mejor el lado que jala
        self.declare_parameter('kd_yaw', 0.65)
        self.declare_parameter('i_max', 40.0)          # Era 15: no alcanzaba a compensar un motor más fuerte
        # CAMBIO: compensación fija de motores. Si va chueco a la IZQUIERDA, súbelo (2, 4, 6...).
        # Si va a la DERECHA, ponlo negativo.
        self.declare_parameter('trim_fijo', 0)
        # 3-dic: apagado por defecto. Valor > 0 hace que el AGV gire A PROPÓSITO a la izquierda en las rectas
        # (cada 0.1 °/s ≈ 7 cm de desvío al final de un tramo de 3.6 m). Úsalo solo si con el bias corregido
        # sigue yéndose a la derecha.
        self.declare_parameter('deriva_derecha_dps', 0.0)
        # CAMBIO: seguimiento de línea (corrige la POSICIÓN lateral, no solo el rumbo)
        self.declare_parameter('k_lateral', 2.5)          # grados de corrección por cm ≈ atan(k*error_m)
        self.declare_parameter('max_corr_lateral_deg', 12.0)
        # CAMBIO: pausas entre tramos y recalibración del bias de la IMU en cada pausa
        self.declare_parameter('pausa_tramo_s', 0.35)
        self.declare_parameter('recalibrar_bias_en_pausas', True)
        # 3-dic: recalibración del bias más estricta. Antes aceptaba hasta 1 °/s de diferencia con peso 0.85,
        # y medía 0.12 s después de parar: si tras un giro el AGV seguía meciéndose, ese movimiento se
        # guardaba como bias y en la siguiente recta el PID lo 'corregía' girando de verdad (se iba de lado).
        self.declare_parameter('peso_bias_pausa', 0.5)        # Era 0.85
        self.declare_parameter('espera_bias_pausa_s', 0.25)   # Era 0.12: espera a que deje de mecerse
        self.declare_parameter('min_muestras_bias_pausa', 15)  # Era 10
        self.declare_parameter('max_cambio_bias_dps', 0.3)    # Era 1.0: cambios más grandes se descartan
        self.declare_parameter('umbral_quieto_bias_dps', 0.8)  # Muestras que se alejan más del bias = movimiento, no bias
        self.declare_parameter('pausa_tras_giro_s', 0.7)      # Pausa más larga después de cada giro (ahí recalibra)
        self.declare_parameter('muestras_calibracion', 300)   # Era 100 (~1 s): ahora ~3 s quieto al arrancar
        # CAMBIO: IMU
        self.declare_parameter('deadband_gyro', 0.03)   # Era 0.15 °/s: ignoraba desvíos lentos
        self.declare_parameter('escala_gyro', 1.0)      # Calíbralo con calibrar_giro
        # CAMBIO: giros más precisos
        self.declare_parameter('giro_lento_deg', 65.0)  # Desde aquí baja la velocidad de forma gradual
        self.declare_parameter('pwm_giro_fino', 56)     # Velocidad mínima del giro
        self.declare_parameter('anticipo_giro_s', 0.08)  # Apaga antes según la velocidad de giro (inercia)
        self.declare_parameter('tiempo_asentar_s', 0.15)  # Espera quieto y re-verifica el ángulo
        self.declare_parameter('vel_quieto_dps', 4.0)     # Por debajo de esto se considera que dejó de girar
        # CAMBIO: los giros se miden con ENCODERS (la IMU a ~10 Hz pierde grados al arrancar/frenar).
        # ángulo girado = (ticks rueda izq + ticks rueda der) / ticks_por_metro / separacion_ruedas_m
        # Calíbralo con calibrar_giro (modo encoders).
        self.declare_parameter('giro_por_encoders', False)    # Activado: calibrado con calibrar_giro
        self.declare_parameter('separacion_ruedas_m', 0.2293)   # Calibrado (2 pruebas: 0.2291 y 0.2295)
        self.declare_parameter('kp_bal', 0.1)
        self.declare_parameter('bal_max', 10)

        # Servoing Visual (Cámara)
        self.declare_parameter('kp_vision', 0.80)      # Era 0.50: corrige más fuerte
        self.declare_parameter('trim_vision_max', 50)  # Era 35: permite curvas más cerradas
        self.declare_parameter('reduccion_por_error', 0.25)  # Con 100 px de error baja 25% la velocidad (0 = desactivado)
        self.declare_parameter('sentido_vision', -1)   # Probado en el AGV real
        self.declare_parameter('timeout_vision_s', 0.3)

        # CAMBIO: alineación final frente al tag (giro sobre su eje). Deben coincidir
        # con los valores de apriltag_alineacion.
        self.declare_parameter('tamano_minimo_px', 95.0)
        self.declare_parameter('tolerancia_centro_px', 12.0)
        self.declare_parameter('pwm_giro_tag', 56)       # PWM del giro fino (mínimo que mueve las ruedas)
        self.declare_parameter('zona_pulsos_px', 40.0)   # Con error menor a esto, gira a pulsos
        self.declare_parameter('pulso_on_s', 0.06)
        self.declare_parameter('pulso_off_s', 0.12)

        # CAMBIO: mapa / A*
        self.declare_parameter('radio_robot', 0.18)        # Inflado de obstáculos (m)
        self.declare_parameter('desconocido_es_obstaculo', True)
        self.declare_parameter('penalizacion_giro', 5.0)   # Era 0.2: rutas con menos giros
        # CAMBIO: metros extra en el PRIMER tramo recto según el ID de salida [ID1, ID2, ID3, ID4].
        # Ej.: ID 1 avanza 65 cm en vez de 50 para no ir pegado a la isla.
        self.declare_parameter('extra_primer_tramo_m', [0.15, 0.0, 0.0, 0.0])
        # CAMBIO: ajuste en metros de cada tramo recto, por ID de salida (en el orden de los AVANZAR).
        # Negativo = avanza menos. Los tramos siguientes se recorren igual para no regresar a la línea vieja.
        # IDs 3 y 4: la subida (tramo 1) se acorta 8 cm para no irse al borde del pasillo de arriba,
        # y la bajada final (tramo 3) también 8 cm para llegar a la misma Y.
        self.declare_parameter('ajuste_tramos_id1', [0.0])
        self.declare_parameter('ajuste_tramos_id2', [0.0])
        self.declare_parameter('ajuste_tramos_id3', [0.0, -0.08, 0.0, -0.08])
        self.declare_parameter('ajuste_tramos_id4', [0.0, -0.15, 0.30, -0.23])  # ID 4: subida -15 cm, tramo largo 4.50 m, bajada 0.92 m
        # CAMBIO: avance DIRECTO (sin A*) por ID: al confirmar el tag avanza X m en la misma dirección
        # en que lo vio y pasa al estacionamiento RFID. 0 = usa A* normal. [ID1, ID2, ID3, ID4]
        self.declare_parameter('avance_directo_m', [0.0, 0.475, 0.0, 0.0])   # ID 2: 10 cm menos que antes
        self.declare_parameter('tramo_minimo', 0.08)       # Tramos más cortos se ignoran (no gira por 5 cm)

        # Datos del mapa
        self.grid = None
        self.grid_nav = None      # Celdas bloqueadas (con inflado)
        self.grid_raw = None      # Celdas bloqueadas (sin inflado)
        self.resolucion = 0.05
        self.origin_x = -2.00
        self.origin_y = -2.50
        self.width = 0
        self.height = 0

        # Sensores y odometría en vivo
        self.ticksL = 0
        self.ticksR = 0
        self.prev_odomL = None
        self.prev_odomR = None
        self.yaw = 0.0
        self.gyro_bias = 0.0
        self.bias_samples = []
        self.imu_recibida = False
        self.t_imu_prev = None
        self.gz_prev = 0.0
        self.gz_raw_ultimo = 0.0
        self.bias_pausa = []
        self.inicio_pausa = 0.0
        self.ticks_pausa = None
        self.pwm_enviado = None
        self.t_pwm_enviado = 0.0
        self.ticks_recibidos = False
        self.confirmado = False
        self.tag_id = -1
        self.error_x_px = 0.0
        self.tam_px = 0.0
        self.ultimo_tag_valido = -1
        self.ultimo_tag_time = 0.0
        self.last_vision_time = 0.0
        self.ids_ignorados = set()
        self.ultimo_rfid_time = 0.0
        self.fase = 'RUTA'            # RUTA -> GIRO_ESTACION -> (ALINEANDO_RFID / AVANZANDO_RFID) -> ESTACIONADO
        self.inicio_fase_time = 0.0
        self.barrido = []
        self.yaw_rfid = 0.0
        self.rfidL = 0
        self.rfidR = 0
        self.retroL = 0
        self.retroR = 0
        self.salida_elegida = None
        self.salida_tras_estacion_t = None   # 3-dic: hora en que sale de una estación 1/3/4
        self.scan_t = 0.0
        self.frente_libre_m = float('inf')
        self.diag_scan = None
        self.obstaculo_activo = False
        self.libre_desde = None
        self.t_listo = 0.0
        self.paro_activo = False   # 3-dic: paro de emergencia desde el dashboard
        self.ignorar_obst = False  # 3-dic: botón 'Ignore obstacles' del dashboard
        self.t_paro = 0.0
        self.t_obst_inicio = 0.0
        self.inercia_recta = False

        # Variables de misión
        self.state = CALIBRANDO_INICIO
        self.id_inicio_detectado = 1
        self.pose_actual = [0.0, 0.0, 90.0]
        self.goal_actual_xy = (4.80, 3.90)
        self.comandos = []
        self.cmd_actual = None

        # Variables de control
        self.pausa_hasta = 0.0
        self.heading_obj = 0.0
        self.segL = 0
        self.segR = 0
        self.giroL = 0
        self.giroR = 0
        self.inicio_giro_time = 0.0
        self.giro_quieto_desde = None
        self.dir_giro = 0              # +1 / -1 según el último sentido de giro mandado
        self.giro_enc_activo = False
        self.inicio_tramo_time = 0.0
        self.integral_err = 0.0
        self.last_err = 0.0
        self.last_imu_time = self.get_clock().now()
        self.last_ticks_time = self.get_clock().now()
        self.last_control_time = self.get_clock().now()

        # Suscripciones
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.ticks_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Int32, '/agv_orden', self.orden_cb, 10)
        self.create_subscription(String, '/agv_control', self.control_cb, 10)
        self.create_timer(1.0, self.diagnostico_cb)
        self.create_subscription(Bool, '/apriltag_confirmado', self.confirmado_cb, 10)
        self.create_subscription(Int32, '/apriltag_id', self.id_cb, 10)
        self.create_subscription(Float32, '/apriltag_error_x', self.error_x_cb, 10)
        self.create_subscription(Float32, '/apriltag_tam_px', self.tam_cb, 10)

        # Publicadores
        self.pwm_pub = self.create_publisher(Int32MultiArray, '/motors_pwm', 10)
        self.path_pub = self.create_publisher(Path, '/plan', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose', 10)
        # CAMBIO: aviso al lector RFID de que el AGV terminó de estacionarse.
        # TRANSIENT_LOCAL: si lector_rfid arranca después, igual recibe el último aviso.
        qos_est = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.estacionado_pub = self.create_publisher(Bool, '/agv_estacionado', qos_est)
        # CAMBIO: orden de salida (la manda lector_rfid cuando el PLC avisa que terminó)
        self.create_subscription(Bool, '/agv_salir', self.salir_cb, 10)
        self.en_salida_pub = self.create_publisher(String, '/agv_en_salida', qos_est)
        self.en_estacion_pub = self.create_publisher(String, '/agv_en_estacion', qos_est)
        # CAMBIO: eventos para telemetría (los reenvía telemetria_mqtt a MQTT / Node-RED / Process Simulate)
        self.evento_pub = self.create_publisher(String, '/agv_evento', 20)
        # Prueba sin tags: secuencia que hace al terminar de calibrar, desde (0,0,0°). '' = normal.
        # Ej. cuadrado de 1 m: 'A1.0;G90;A1.0;G180;A1.0;G-90;A1.0;G0'
        self.declare_parameter('secuencia_prueba', '')
        # CAMBIO (localización LiDAR, fase 2): al confirmar el tag de salida le dice a AMCL dónde está.
        # No cambia nada del control; si AMCL no corre, nadie lo escucha.
        self.declare_parameter('publicar_pose_inicial_amcl', True)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        self.create_timer(0.01, self.control_loop)
        self.create_timer(0.05, self.publicar_pose_foxglove)
        self.get_logger().info('FASE 0: Calibrando IMU ~3 segundos (mantén el AGV quieto)...')

    # =====================================================================
    # CALLBACKS
    # =====================================================================
    def map_cb(self, msg):
        if self.grid is None:
            self.resolucion = msg.info.resolution
            self.origin_x = msg.info.origin.position.x
            self.origin_y = msg.info.origin.position.y
            self.width = msg.info.width
            self.height = msg.info.height
            self.grid = np.array(msg.data, dtype=np.int8).reshape((self.height, self.width))
            self.preparar_mapa()
            self.get_logger().info(f'Mapa /map cargado ({self.width}x{self.height} celdas).')

    def ticks_cb(self, msg):
        if len(msg.data) >= 2:
            self.last_ticks_time = self.get_clock().now()
            self.ticks_recibidos = True
            L, R = msg.data[0], msg.data[1]
            # CAMBIO: si un encoder no cuenta (se queda fijo mientras el otro avanza), se usa solo el bueno
            modo = str(self.get_parameter('encoder_unico').value).lower()
            if self.enc_ref is None:
                self.enc_ref = (L, R)
            if modo == 'auto' and self.enc_modo is None:
                aL, aR = abs(L - self.enc_ref[0]), abs(R - self.enc_ref[1])
                if aL > 300 and aR == 0:
                    self.enc_modo = 'izq'
                elif aR > 300 and aL == 0:
                    self.enc_modo = 'der'
                elif aL > 300 and aR > 300:
                    self.enc_modo = 'ambos'
                if self.enc_modo in ('izq', 'der'):
                    self.get_logger().warn(f'[ENCODER] La rueda {"DERECHA" if self.enc_modo == "izq" else "IZQUIERDA"} '
                                           f'no cuenta: uso solo la {"izquierda" if self.enc_modo == "izq" else "derecha"}.')
                    # referencias guardadas: que la rueda mala copie a la buena
                    for a, b in (('prev_odomL', 'prev_odomR'), ('giroL', 'giroR'), ('segL', 'segR'),
                                 ('retroL', 'retroR'), ('rfidL', 'rfidR')):
                        if hasattr(self, a) and hasattr(self, b):
                            if self.enc_modo == 'izq':
                                setattr(self, b, getattr(self, a))
                            else:
                                setattr(self, a, getattr(self, b))
                    if self.ticks_pausa is not None:
                        tp = self.ticks_pausa
                        self.ticks_pausa = (tp[0], tp[0]) if self.enc_modo == 'izq' else (tp[1], tp[1])
            usar = modo if modo in ('izq', 'der') else self.enc_modo
            if usar == 'izq':
                R = L
            elif usar == 'der':
                L = R
            self.ticksL = L
            self.ticksR = R
            if self.prev_odomL is None:
                self.prev_odomL = self.ticksL
                self.prev_odomR = self.ticksR
                return

            # CAMBIO: también cuenta lo que sigue rodando por inercia en la pausa después de una recta
            rodando = (self.state == PAUSA_TRAMO and self.inercia_recta)
            if self.state in (AVANZANDO_TRAMO, BUSCANDO_TAG_INICIAL, AVANZANDO_RFID, ALINEANDO_RFID,
                              RETROCEDIENDO, RETRO_TRAMO) or rodando:
                ticks_m = float(self.get_parameter('ticks_por_metro').value)
                d_ticks = ((self.ticksL - self.prev_odomL) + (self.ticksR - self.prev_odomR)) / 2.0
                ds = d_ticks / ticks_m
                if self.state in (RETROCEDIENDO, RETRO_TRAMO):
                    ds = -abs(ds)   # en reversa siempre resta, tengan o no signo los encoders
                rad = math.radians(self.yaw)
                self.pose_actual[0] += ds * math.cos(rad)
                self.pose_actual[1] += ds * math.sin(rad)

            # CAMBIO: durante el giro el ángulo sale de los encoders (no se pierde nada entre lecturas)
            if self.giro_enc_activo and self.dir_giro != 0:
                ticks_m = float(self.get_parameter('ticks_por_metro').value)
                b = float(self.get_parameter('separacion_ruedas_m').value)
                arco = (abs(self.ticksL - self.prev_odomL) + abs(self.ticksR - self.prev_odomR)) / ticks_m
                self.yaw = self.normalizar_angulo(self.yaw + self.dir_giro * math.degrees(arco / b))

            self.pose_actual[2] = self.yaw
            self.prev_odomL = self.ticksL
            self.prev_odomR = self.ticksR

    def publicar_pose_foxglove(self):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(self.pose_actual[0])
        ps.pose.position.y = float(self.pose_actual[1])
        half_yaw = math.radians(self.pose_actual[2]) * 0.5
        ps.pose.orientation.z = math.sin(half_yaw)
        ps.pose.orientation.w = math.cos(half_yaw)
        self.pose_pub.publish(ps)

    def confirmado_cb(self, msg):
        self.confirmado = msg.data

    def id_cb(self, msg):
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        self.tag_id = msg.data
        self.last_vision_time = now_sec
        tags_validos = list(self.get_parameter('tags_inicio_validos').value)
        if msg.data in tags_validos and msg.data in self.estaciones_tag:
            self.ultimo_tag_valido = msg.data
            self.ultimo_tag_time = now_sec
        elif msg.data == int(self.get_parameter('tag_rfid').value):
            self.ultimo_rfid_time = now_sec
        elif msg.data >= 0 and msg.data not in self.ids_ignorados:
            # CAMBIO: avisa en vez de ignorar en silencio
            self.ids_ignorados.add(msg.data)
            self.get_logger().warn(
                f'Veo el tag ID {msg.data}, pero no es un tag de inicio válido '
                f'{tags_validos} con estación definida {list(self.estaciones_tag)}. Se ignora.')

    def salir_cb(self, msg):
        if not msg.data:
            return
        if self.state != ESTACIONADO or self.fase != 'ESTACIONADO':
            self.get_logger().warn(
                f'[SALIDA] Orden de salida ignorada: el AGV no está estacionado (estado {self.state}).')
            return
        self.fase = 'SALIDA'
        if self.salida_grabada():
            self.state = PLANIFICANDO_ASTAR
            self.evento('SALIDA_INICIO', estacion=self.destino())
            self.get_logger().info('[SALIDA] PLC terminó. Usando la salida GRABADA de la estación.')
            return
        self.retroL, self.retroR = self.ticksL, self.ticksR
        self.state = RETROCEDIENDO
        self.evento('AVANCE_INICIO', distancia=round(float(self.get_parameter('retroceso_salida_m').value), 3),
                    rumbo=round(self.yaw, 1), direccion='ATRAS')   # 3-dic: evento para el dashboard
        self.get_logger().info(
            f'[SALIDA] PLC terminó. Retrocediendo '
            f'{self.get_parameter("retroceso_salida_m").value * 100:.0f} cm para despegarse de la estación...')

    def salida_grabada(self):
        return str(self.get_parameter(f'secuencia_salida_est{self.destino()}').value).strip() \
            if self.has_parameter(f'secuencia_salida_est{self.destino()}') else ''

    def destino(self):
        return int(self.get_parameter('estacion_destino').value)

    def es_destino_rfid(self):
        return self.destino() == int(self.get_parameter('estacion_rfid').value)

    def punto_estacion(self, est):
        """Pose donde el AGV ve el tag de esa estación, recorrida X m hacia atrás."""
        x, y, yaw = self.estaciones_tag[est]
        nombre = f'llegada_fija_est{est}'
        if self.has_parameter(nombre):
            fija = [float(v) for v in self.get_parameter(nombre).value]
            if len(fija) >= 2:
                return (fija[0], fija[1], fija[2] if len(fija) >= 3 else yaw)
        r = float(self.get_parameter('retroceso_llegada_estacion_m').value)
        a = math.radians(yaw)
        return (x - r * math.cos(a), y - r * math.sin(a), yaw)

    def elegir_salida(self):
        """Calcula la ruta A* a cada salida y regresa la más corta: (indice, (x, y), ruta)."""
        xs = [float(v) for v in self.get_parameter('salidas_x').value]
        ys = [float(v) for v in self.get_parameter('salidas_y').value]
        start = (self.pose_actual[0], self.pose_actual[1])
        mejor = None
        for i, (gx, gy) in enumerate(zip(xs, ys)):
            ruta = self.calcular_astar(start, (gx, gy))
            if not ruta:
                self.get_logger().warn(f'[SALIDA] Sin ruta a la salida {i + 1} ({gx:.2f}, {gy:.2f})')
                continue
            largo = sum(math.hypot(ruta[k + 1][0] - ruta[k][0], ruta[k + 1][1] - ruta[k][1])
                        for k in range(len(ruta) - 1))
            self.get_logger().info(f'[SALIDA] Salida {i + 1} ({gx:.2f}, {gy:.2f}): {largo:.2f} m')
            if mejor is None or largo < mejor[3]:
                mejor = (i + 1, (gx, gy), ruta, largo)
        return mejor

    def error_x_cb(self, msg):
        self.error_x_px = msg.data

    def tam_cb(self, msg):
        self.tam_px = msg.data

    def imu_cb(self, msg):
        now = self.get_clock().now()
        self.last_imu_time = now
        self.imu_recibida = True

        # CAMBIO: tiempo real entre lecturas. Usa la marca de tiempo del mensaje si el ESP32 la pone;
        # si no, la hora de llegada. Antes, si se perdían datos, el hueco se descartaba (dt=0.01)
        # y los grados girados durante el corte se perdían -> se pasaba en el giro.
        st = msg.header.stamp
        t = st.sec + st.nanosec * 1e-9 if st.sec > 0 else now.nanoseconds * 1e-9
        if self.t_imu_prev is None:
            dt = 0.01
        else:
            dt = t - self.t_imu_prev
            if dt <= 0.0:
                dt = 0.0
            elif dt > 0.25:   # Tu IMU publica a ~10 Hz (100 ms): solo avisa de cortes reales
                self.get_logger().warn(
                    f'Hueco de {dt * 1000:.0f} ms en /imu/data (se integra igual)', throttle_duration_sec=1.0)
                dt = min(dt, 1.5)
        self.t_imu_prev = t

        gz_raw = -msg.angular_velocity.z * (180.0 / math.pi)
        self.gz_raw_ultimo = gz_raw

        # CAMBIO: en las pausas (robot quieto) junta muestras para recalibrar el bias
        if self.state == PAUSA_TRAMO and self.ticks_pausa is not None:
            t_now = now.nanoseconds * 1e-9
            quieto = (self.ticksL, self.ticksR) == self.ticks_pausa
            espera = float(self.get_parameter('espera_bias_pausa_s').value)
            umbral = float(self.get_parameter('umbral_quieto_bias_dps').value)
            if quieto and (t_now - self.inicio_pausa) > espera and abs(gz_raw - self.gyro_bias) < umbral:
                self.bias_pausa.append(gz_raw)
            elif not quieto:
                self.bias_pausa = []
                self.ticks_pausa = (self.ticksL, self.ticksR)

        if self.state == CALIBRANDO_INICIO:
            self.bias_samples.append(gz_raw)
            if len(self.bias_samples) >= int(self.get_parameter('muestras_calibracion').value):
                m = sorted(self.bias_samples)
                self.gyro_bias = sum(m[len(m) // 10: len(m) - len(m) // 10]) / max(1, len(m) - 2 * (len(m) // 10))
                self.get_logger().info(f'[IMU] Bias inicial: {self.gyro_bias:+.3f} °/s ({len(m)} muestras)')
                self.yaw = 0.0
                self.heading_obj = 0.0
                prueba = str(self.get_parameter('secuencia_prueba').value).strip()
                if prueba:
                    pasos = self.parsear_secuencia(prueba)
                    if pasos is None:
                        self.get_logger().error(f'[PRUEBA] Secuencia con error: "{prueba}"')
                        self.state = MISION_COMPLETADA
                        return
                    self.pose_actual = [0.0, 0.0, 0.0]
                    self.comandos = pasos
                    self.secuencia_activa = True
                    self.ang_secuencia = 0.0
                    self.id_inicio_detectado = 0
                    self.get_logger().info(f'[PRUEBA] Sin tags, desde (0, 0, 0°): {prueba}')
                    self.evento('INICIO', id=0, prueba=prueba)
                    self.cargar_siguiente_comando()
                    return
                self.state = BUSCANDO_TAG_INICIAL
                self.get_logger().info('FASE 1: Avanzando recto y buscando AprilTag inicial (ID 1, 2, 3 o 4)...')
            return

        gz = (gz_raw - self.gyro_bias) * float(self.get_parameter('escala_gyro').value)
        if abs(gz) <= float(self.get_parameter('deadband_gyro').value):
            gz = 0.0
        # CAMBIO 2-dic: compensa que en las rectas se va ladeando a la DERECHA sin que la IMU lo note.
        # Positivo = la IMU "ve" un giro a la derecha y el control lo corrige hacia la izquierda.
        if self.state in (AVANZANDO_TRAMO, AVANZANDO_RFID) and not self.obstaculo_activo and not self.paro_activo:
            gz -= float(self.get_parameter('deriva_derecha_dps').value)
        # Trapecio: promedio de la lectura anterior y la actual (mejor estimación en huecos)
        if not self.giro_enc_activo:
            self.yaw += 0.5 * (gz + self.gz_prev) * dt
        self.yaw = self.normalizar_angulo(self.yaw)   # siempre entre -180° y 180°
        self.gz_prev = gz

    # =====================================================================
    # MAPA Y A*
    # =====================================================================
    def preparar_mapa(self):
        """CAMBIO: infla obstáculos con el radio del robot para que la ruta no roce paredes."""
        desconocido = bool(self.get_parameter('desconocido_es_obstaculo').value)
        occ = self.grid > 50
        if desconocido:
            occ = occ | (self.grid < 0)
        self.grid_raw = occ

        n = int(math.ceil(float(self.get_parameter('radio_robot').value) / self.resolucion))
        H, W = occ.shape
        infl = occ.copy()
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                if dr * dr + dc * dc > n * n:
                    continue
                infl[max(0, dr):H + min(0, dr), max(0, dc):W + min(0, dc)] |= \
                    occ[max(0, -dr):H + min(0, -dr), max(0, -dc):W + min(0, -dc)]
        self.grid_nav = infl
        self.get_logger().info(f'Obstáculos inflados {n} celdas ({n * self.resolucion:.2f} m).')

    def m_a_celda(self, x, y):
        c = int(round((x - self.origin_x) / self.resolucion))
        r = int(round((y - self.origin_y) / self.resolucion))
        c = max(0, min(self.width - 1, c))
        r = max(0, min(self.height - 1, r))
        return (r, c)

    def celda_a_m(self, r, c):
        x = self.origin_x + c * self.resolucion
        y = self.origin_y + r * self.resolucion
        return (x, y)

    def celda_libre_cercana(self, celda, bloqueado, radio_max_m=0.5):
        """CAMBIO: si la celda está ocupada (p. ej. pegada a la pared), busca la libre más cercana."""
        if not bloqueado[celda]:
            return celda
        max_pasos = int(radio_max_m / self.resolucion)
        visit = {celda}
        cola = deque([(celda, 0)])
        while cola:
            (r, c), d = cola.popleft()
            if d > max_pasos:
                break
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                v = (r + dr, c + dc)
                if v in visit or not (0 <= v[0] < self.height and 0 <= v[1] < self.width):
                    continue
                if not bloqueado[v]:
                    return v
                visit.add(v)
                cola.append((v, d + 1))
        return None

    def astar_en(self, start, goal, bloqueado):
        penal = float(self.get_parameter('penalizacion_giro').value)
        vecinos = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        open_set = []
        heapq.heappush(open_set, (0.0, start))
        came_from = {}
        g_score = {start: 0.0}
        cerrados = set()

        while open_set:
            _, actual = heapq.heappop(open_set)
            if actual in cerrados:
                continue
            cerrados.add(actual)

            if actual == goal:
                ruta = [actual]
                while actual in came_from:
                    actual = came_from[actual]
                    ruta.append(actual)
                ruta.reverse()
                return ruta

            padre = came_from.get(actual, None)
            dir_prev = (actual[0] - padre[0], actual[1] - padre[1]) if padre is not None else None

            for dr, dc in vecinos:
                nr, nc = actual[0] + dr, actual[1] + dc
                vecino = (nr, nc)
                if vecino in cerrados:
                    continue
                if 0 <= nr < self.height and 0 <= nc < self.width:
                    if bloqueado[nr, nc]:
                        continue
                    pg = penal if (dir_prev is not None and (dr, dc) != dir_prev) else 0.0
                    tentative_g = g_score[actual] + 1.0 + pg
                    if tentative_g < g_score.get(vecino, float('inf')):
                        came_from[vecino] = actual
                        g_score[vecino] = tentative_g
                        h = abs(nr - goal[0]) + abs(nc - goal[1])
                        heapq.heappush(open_set, (tentative_g + h, vecino))
        return []

    def calcular_astar(self, start_xy, goal_xy):
        # Intenta primero con obstáculos inflados; si no hay ruta, usa el mapa sin inflar
        for nombre, bloqueado in (('inflado', self.grid_nav), ('sin inflar', self.grid_raw)):
            # Alrededor del inicio y la llegada se quita el inflado (si no hay pared real),
            # así una estación pegada a la pared no genera micro-desvíos de 5 cm
            bloqueado = bloqueado.copy()
            n = int(math.ceil(float(self.get_parameter('radio_robot').value) / self.resolucion)) + 1
            for (r0, c0) in (self.m_a_celda(*start_xy), self.m_a_celda(*goal_xy)):
                r1, r2 = max(0, r0 - n), min(self.height, r0 + n + 1)
                c1, c2 = max(0, c0 - n), min(self.width, c0 + n + 1)
                bloqueado[r1:r2, c1:c2] &= self.grid_raw[r1:r2, c1:c2]
            start = self.celda_libre_cercana(self.m_a_celda(*start_xy), bloqueado)
            goal = self.celda_libre_cercana(self.m_a_celda(*goal_xy), bloqueado)
            if start is None or goal is None:
                self.get_logger().warn(f'[A*] Inicio o destino sin celda libre cercana (mapa {nombre}).')
                continue
            ruta = self.astar_en(start, goal, bloqueado)
            if ruta:
                if nombre != 'inflado':
                    self.get_logger().warn('[A*] Ruta encontrada solo SIN inflar: puede rozar paredes.')
                puntos = [self.celda_a_m(r, c) for (r, c) in ruta]
                # Empieza en la posición real del robot y termina en la llegada exacta
                if math.hypot(puntos[0][0] - start_xy[0], puntos[0][1] - start_xy[1]) > 0.03:
                    puntos.insert(0, tuple(start_xy))
                if math.hypot(puntos[-1][0] - goal_xy[0], puntos[-1][1] - goal_xy[1]) > 0.03:
                    puntos.append(tuple(goal_xy))
                return puntos
        self.get_logger().error(f'No se encontró ruta A* desde {start_xy} hasta {goal_xy}.')
        return []

    def publicar_path_foxglove(self, puntos_xy):
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in puntos_xy:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.path_pub.publish(path_msg)

    def normalizar_angulo(self, ang):
        while ang > 180.0:
            ang -= 360.0
        while ang < -180.0:
            ang += 360.0
        return ang

    def ruta_a_comandos(self, puntos_xy, yaw_inicial):
        if len(puntos_xy) < 2:
            return []

        # Quedarse solo con los puntos donde cambia la dirección
        waypoints = [puntos_xy[0]]
        for i in range(1, len(puntos_xy) - 1):
            a1 = math.atan2(puntos_xy[i][1] - puntos_xy[i-1][1], puntos_xy[i][0] - puntos_xy[i-1][0])
            a2 = math.atan2(puntos_xy[i+1][1] - puntos_xy[i][1], puntos_xy[i+1][0] - puntos_xy[i][0])
            if abs(self.normalizar_angulo(math.degrees(a2 - a1))) > 1.0:
                waypoints.append(puntos_xy[i])
        waypoints.append(puntos_xy[-1])

        cmds = []
        yaw_sim = yaw_inicial
        for i in range(len(waypoints) - 1):
            x1, y1 = waypoints[i]
            x2, y2 = waypoints[i+1]
            dist = math.hypot(x2 - x1, y2 - y1)
            if dist < float(self.get_parameter('tramo_minimo').value):
                continue
            ang_tramo = math.degrees(math.atan2(y2 - y1, x2 - x1))
            diff = self.normalizar_angulo(ang_tramo - yaw_sim)
            if abs(diff) > 5.0:
                cmds.append(('GIRAR', ang_tramo))
                yaw_sim = ang_tramo
            # CAMBIO: si el tramo anterior fue un AVANZAR en la misma dirección, se unen en uno solo
            # (evita detenerse a la mitad de un pasillo recto)
            if cmds and cmds[-1][0] == 'AVANZAR' and abs(self.normalizar_angulo(ang_tramo - cmds[-1][2])) <= 5.0:
                _, _, ang0, ax1, ay1, _, _ = cmds[-1]
                d_tot = math.hypot(x2 - ax1, y2 - ay1)
                cmds[-1] = ('AVANZAR', d_tot, math.degrees(math.atan2(y2 - ay1, x2 - ax1)), ax1, ay1, x2, y2)
                continue
            # CAMBIO: cada tramo guarda su ángulo, para que el PID mantenga el rumbo correcto
            cmds.append(('AVANZAR', dist, ang_tramo, x1, y1, x2, y2))

        return cmds

    def aplicar_extra_primer_tramo(self):
        if not self.es_destino_rfid():
            return          # Solo para las rutas hacia la estación RFID
        extras = list(self.get_parameter('extra_primer_tramo_m').value)
        idx = self.id_inicio_detectado - 1
        if not (0 <= idx < len(extras)) or abs(extras[idx]) < 1e-3:
            return
        e = float(extras[idx])
        primero = None
        for i, cmd in enumerate(self.comandos):
            if cmd[0] != 'AVANZAR':
                continue
            _, dist, ang, x1, y1, x2, y2 = cmd
            if primero is None:
                a = math.radians(ang)
                dx, dy = e * math.cos(a), e * math.sin(a)
                primero = (dx, dy)
                self.comandos[i] = ('AVANZAR', dist + e, ang, x1, y1, x2 + dx, y2 + dy)
                self.get_logger().info(
                    f'[A*] Primer tramo ajustado: {dist:.2f} m -> {dist + e:.2f} m '
                    f'(extra_primer_tramo_m ID {self.id_inicio_detectado})')
            else:
                # Los tramos siguientes se recorren igual, para que el seguimiento de línea
                # no lo regrese a la línea original
                dx, dy = primero
                self.comandos[i] = ('AVANZAR', dist, ang, x1 + dx, y1 + dy, x2 + dx, y2 + dy)

    def aplicar_ajuste_tramos(self):
        if self.es_destino_rfid():
            nombre = f'ajuste_tramos_id{self.id_inicio_detectado}'
        else:
            nombre = f'ajuste_tramos_id{self.id_inicio_detectado}_est{self.destino()}'
        if not self.has_parameter(nombre):
            return
        ajustes = [float(v) for v in self.get_parameter(nombre).value]
        ox, oy = 0.0, 0.0      # desplazamiento acumulado de la ruta
        k = 0                  # índice de tramo AVANZAR
        for i, cmd in enumerate(self.comandos):
            if cmd[0] != 'AVANZAR':
                continue
            _, dist, ang, x1, y1, x2, y2 = cmd
            d = ajustes[k] if k < len(ajustes) else 0.0
            a = math.radians(ang)
            nx1, ny1 = x1 + ox, y1 + oy
            ox += d * math.cos(a)
            oy += d * math.sin(a)
            self.comandos[i] = ('AVANZAR', max(0.0, dist + d), ang, nx1, ny1, x2 + ox, y2 + oy)
            if abs(d) > 1e-3:
                self.get_logger().info(
                    f'[A*] Tramo {k} ajustado: {dist:.2f} m -> {dist + d:.2f} m ({nombre})')
            k += 1

    def parsear_secuencia(self, texto):
        pasos = []
        for tok in texto.replace(' ', '').split(';'):
            if not tok:
                continue
            letra, num = tok[0].upper(), tok[1:]
            lento = 0.0
            if letra in ('A', 'X', 'Y') and 'L' in num.upper():
                num, num_l = num.upper().split('L', 1)
                try:
                    lento = float(num_l)
                except ValueError:
                    return None
            try:
                v = float(num)
            except ValueError:
                return None
            if letra == 'G':
                pasos.append(('GIRAR', v))
            elif letra == 'R':
                pasos.append(('RETRO', v))
            elif letra == 'A':
                pasos.append(('SEQ_A', v, lento))
            elif letra in ('X', 'Y'):
                pasos.append(('SEQ_' + letra, v, lento))
            else:
                return None
        return pasos

    def paso_a_avanzar(self, tipo, valor, lento=0.0):
        """Convierte A/X/Y en un AVANZAR con línea desde la pose actual en el ángulo vigente."""
        ang = self.ang_secuencia
        a = math.radians(ang)
        x1, y1 = self.pose_actual[0], self.pose_actual[1]
        if tipo == 'SEQ_A':
            d = valor
        elif tipo == 'SEQ_X':
            if abs(math.cos(a)) < 0.2:
                self.get_logger().error(f'[SECUENCIA] X{valor}: el AGV mira a {ang:.0f}°, no avanza en X.')
                return None
            d = (valor - x1) / math.cos(a)
        else:
            if abs(math.sin(a)) < 0.2:
                self.get_logger().error(f'[SECUENCIA] Y{valor}: el AGV mira a {ang:.0f}°, no avanza en Y.')
                return None
            d = (valor - y1) / math.sin(a)
        if d <= 0.0:
            self.get_logger().warn(f'[SECUENCIA] {tipo[-1]}{valor}: ya está ahí o detrás ({d * 100:.0f} cm); se omite.')
            return ('OMITIR',)
        return ('AVANZAR', d, ang, x1, y1, x1 + d * math.cos(a), y1 + d * math.sin(a), lento)

    def cargar_siguiente_comando(self):
        if not self.comandos and self.fase == 'SALIDA':
            self.publish_pwm(0, 0, forzar=True)
            self.state = SALIDA_COMPLETADA
            num, _ = self.salida_elegida
            gx, gy = self.goal_actual_xy
            self.get_logger().info(
                f'======================================================\n'
                f'  EN LA SALIDA {num} ({gx:.2f}, {gy:.2f})\n'
                f'  Odometría: ({self.pose_actual[0]:.2f}, {self.pose_actual[1]:.2f})\n'
                f'======================================================')
            self.en_salida_pub.publish(String(data=json.dumps(
                {'salida': num, 'x': round(gx, 2), 'y': round(gy, 2)})))
            self.evento('SALIDA', salida=num)
            return

        if not self.comandos and self.fase == 'GIRO_FINAL_EST':
            self.terminar_en_estacion()
            return

        if not self.comandos and self.fase == 'GIRO_ESTACION':
            # Terminó el giro de 180°: ahora a alinearse con el tag del RFID
            self.fase = 'ALINEANDO_RFID'
            self.state = ALINEANDO_RFID
            self.inicio_fase_time = self.get_clock().now().nanoseconds * 1e-9
            self.barrido = []
            self.get_logger().info(
                f'[RFID] Giro listo (yaw={self.yaw:.1f}°). Buscando y alineando con tag '
                f'{int(self.get_parameter("tag_rfid").value)}...')
            return

        if not self.comandos:
            self.publish_pwm(0, 0)
            if self.secuencia_activa:
                # En una secuencia la llegada es donde terminó (no hay coordenada objetivo)
                self.goal_actual_xy = (self.pose_actual[0], self.pose_actual[1])
            lx, ly = self.goal_actual_xy
            ex = self.pose_actual[0] - lx
            ey = self.pose_actual[1] - ly
            self.state = MISION_COMPLETADA
            self.get_logger().info(
                f'======================================================\n'
                f'  LLEGADA ALCANZADA EN ({lx:.2f}, {ly:.2f})!\n'
                f'  Odometría: ({self.pose_actual[0]:.2f}, {self.pose_actual[1]:.2f}) '
                f'-> error {math.hypot(ex, ey) * 100:.1f} cm\n'
                f'  Inicio desde ID {self.id_inicio_detectado} | Orientación actual: {self.yaw:.1f}°\n'
                f'  Listo para rutina personalizada.\n'
                f'======================================================'
            )
            self.pose_actual = [lx, ly, self.yaw]
            self.evento('LLEGADA', estacion=self.destino())

            # CAMBIO: otra estación -> giro final (queda mirando como al ver el tag) y fin
            if not self.es_destino_rfid():
                girar = bool(self.get_parameter('girar_al_llegar_estacion').value)
                if self.ruta_manual_activa:
                    girar = bool(self.get_parameter('girar_tras_ruta_manual').value)
                if self.secuencia_activa:
                    girar = False      # la secuencia ya trae sus propios giros
                if girar:
                    _, _, yaw_est = self.punto_estacion(self.destino())
                    self.fase = 'GIRO_FINAL_EST'
                    self.state = PAUSA_TRAMO
                    self.comandos = [('GIRAR', yaw_est)]
                    self.pausa_hasta = self.get_clock().now().nanoseconds * 1e-9 + 0.3
                    self.get_logger().info(f'[ESTACIÓN] Girando a {yaw_est:.0f}° (orientación del tag)...')
                else:
                    self.terminar_en_estacion()
                return

            # CAMBIO: fase de estacionamiento: giro a 180° y alineación con el tag del RFID
            if bool(self.get_parameter('estacionar_rfid').value):
                ang = float(self.get_parameter('angulo_estacion').value)
                self.fase = 'GIRO_ESTACION'
                self.state = PAUSA_TRAMO
                self.comandos = [('GIRAR', ang)]
                self.pausa_hasta = self.get_clock().now().nanoseconds * 1e-9 + 0.3
                self.get_logger().info(f'[RFID] FASE ESTACIONAMIENTO: girando a {ang:.0f}°...')
            return

        # CAMBIO: actualiza el bias del giroscopio con lo medido mientras estuvo quieto
        n_min = int(self.get_parameter('min_muestras_bias_pausa').value)
        if bool(self.get_parameter('recalibrar_bias_en_pausas').value) and len(self.bias_pausa) >= n_min:
            m = sorted(self.bias_pausa)
            nuevo = m[len(m) // 2]   # mediana: un empujón suelto no la mueve
            cambio = nuevo - self.gyro_bias
            if abs(cambio) < float(self.get_parameter('max_cambio_bias_dps').value):
                w = float(self.get_parameter('peso_bias_pausa').value)
                viejo = self.gyro_bias
                self.gyro_bias = (1.0 - w) * self.gyro_bias + w * nuevo
                self.get_logger().info(f'[IMU] Bias {viejo:+.3f} -> {self.gyro_bias:+.3f} °/s ({len(m)} muestras)')
            else:
                self.get_logger().warn(f'[IMU] Bias medido {nuevo:+.3f} °/s descartado '
                                       f'(cambio {cambio:+.3f} °/s; el AGV no estaba quieto)')
        self.bias_pausa = []
        self.ticks_pausa = None

        self.cmd_actual = self.comandos.pop(0)
        tipo = self.cmd_actual[0]

        # CAMBIO: pasos de secuencia programada
        if tipo in ('SEQ_A', 'SEQ_X', 'SEQ_Y'):
            cmd = self.paso_a_avanzar(tipo, self.cmd_actual[1], self.cmd_actual[2])
            if cmd is None:
                self.publish_pwm(0, 0, forzar=True)
                self.state = MISION_COMPLETADA
                return
            if cmd[0] == 'OMITIR':
                self.cargar_siguiente_comando()
                return
            self.cmd_actual = cmd
            tipo = 'AVANZAR'
        if tipo == 'GIRAR' and self.secuencia_activa:
            self.ang_secuencia = self.cmd_actual[1]
        if tipo == 'RETRO':
            self.inercia_recta = False
            self.retroL, self.retroR = self.ticksL, self.ticksR
            self.heading_obj = self.yaw
            self.state = RETRO_TRAMO
            self.get_logger().info(f'[SECUENCIA] Retrocediendo {self.cmd_actual[1] * 100:.0f} cm...')
            self.evento('AVANCE_INICIO', distancia=round(self.cmd_actual[1], 3), rumbo=round(self.yaw, 1),
                        direccion='ATRAS')
            return

        self.inercia_recta = False
        if tipo == 'GIRAR':
            self.heading_obj = self.cmd_actual[1]
            self.giroL = self.ticksL
            self.giroR = self.ticksR
            self.inicio_giro_time = self.get_clock().now().nanoseconds * 1e-9
            self.giro_quieto_desde = None
            self.dir_giro = 0
            self.giro_enc_activo = bool(self.get_parameter('giro_por_encoders').value)
            self.state = GIRANDO
            self.get_logger().info(f'[A*] Girando a {self.heading_obj:.1f}°...')
            dif = self.normalizar_angulo(self.heading_obj - self.yaw)
            self.evento('GIRO_INICIO', objetivo=round(self.heading_obj, 1), grados=round(abs(dif), 1),
                        direccion='IZQUIERDA' if dif > 0 else 'DERECHA')
        elif tipo == 'AVANZAR':
            self.heading_obj = self.cmd_actual[2]
            self.segL = self.ticksL
            self.segR = self.ticksR
            self.integral_err = 0.0
            self.last_err = 0.0
            self.inicio_tramo_time = self.get_clock().now().nanoseconds * 1e-9
            self.state = AVANZANDO_TRAMO
            extra = (f' (últimos {self.cmd_actual[7] * 100:.0f} cm muy lento)'
                     if len(self.cmd_actual) > 7 and self.cmd_actual[7] > 0 else '')
            self.get_logger().info(f'[A*] Avanzando {self.cmd_actual[1]:.2f} m a {self.heading_obj:.0f}°{extra}...')
            self.evento('AVANCE_INICIO', distancia=round(self.cmd_actual[1], 3), rumbo=round(self.heading_obj, 1),
                        direccion='ADELANTE', destino_x=round(self.cmd_actual[5], 3),
                        destino_y=round(self.cmd_actual[6], 3))

    def pivotar_a_angulo(self, objetivo, now_sec):
        """Giro fino sobre su eje hacia un ángulo (a pulsos). True si ya llegó (±2°)."""
        err = self.normalizar_angulo(objetivo - self.yaw)
        if abs(err) <= 2.0:
            self.publish_pwm(0, 0)
            return True
        on = float(self.get_parameter('pulso_on_s').value)
        off = float(self.get_parameter('pulso_off_s').value)
        if abs(err) < 10.0 and (now_sec % (on + off)) >= on:
            self.publish_pwm(0, 0)
            return False
        g = int(self.get_parameter('pwm_giro_tag').value)
        if err > 0:
            self.publish_pwm(g, -g)
        else:
            self.publish_pwm(-g, g)
        return False

    def centrar_con_tag(self, now_sec, pwm_acercar):
        """Alinea con el tag visible: gira sobre su eje para centrar y, si se ve chico,
        se acerca despacio corrigiendo. Misma lógica que con los tags de inicio."""
        tam_min = float(self.get_parameter('tamano_minimo_px').value)
        tol = float(self.get_parameter('tolerancia_centro_px').value)
        sentido = int(self.get_parameter('sentido_vision').value)
        err = sentido * self.error_x_px
        self.heading_obj = self.yaw
        self.integral_err = 0.0

        if self.tam_px >= tam_min or abs(err) > 3 * tol:
            # A la distancia, o muy descentrado: gira en su lugar
            if abs(err) <= tol:
                self.publish_pwm(0, 0)    # Quieto mientras apriltag_alineacion confirma
                return
            zona = float(self.get_parameter('zona_pulsos_px').value)
            if abs(err) < zona:
                on = float(self.get_parameter('pulso_on_s').value)
                off = float(self.get_parameter('pulso_off_s').value)
                if (now_sec % (on + off)) >= on:
                    self.publish_pwm(0, 0)
                    return
            g = int(self.get_parameter('pwm_giro_tag').value)
            g = g if err > 0 else -g
            self.publish_pwm(g, -g)
            return

        # Centrado pero lejos: se acerca despacio con corrección suave
        kp_vis = float(self.get_parameter('kp_vision').value)
        trim = int(max(min(kp_vis * err * 0.5, 15), -15))
        self.publish_pwm(max(56, pwm_acercar + trim), max(56, pwm_acercar - trim))

    # =====================================================================
    # 3-dic: OBSTÁCULOS CON EL LIDAR
    # =====================================================================
    # =====================================================================
    # 3-dic: ÓRDENES DESDE EL DASHBOARD
    # =====================================================================
    def puede_recibir_orden(self):
        if self.salida_tras_estacion_t is not None:
            return False                                  # está por salir de una estación
        if self.state in (ESPERANDO_ORDEN, SALIDA_COMPLETADA, MISION_COMPLETADA):
            return True
        return self.state == ESTACIONADO and self.fase != 'ESTACIONADO'   # se quedó parado por un error del RFID

    def orden_cb(self, msg):
        est = int(msg.data)
        if est not in (1, 2, 3, 4):
            return
        if not self.puede_recibir_orden():
            self.get_logger().warn(f'[ORDEN] Estación {est} RECHAZADA: el AGV está en una misión (estado {self.state}).')
            self.evento('ORDEN_RECHAZADA', estacion=est, motivo='AGV ocupado en una misión')
            return
        self.set_parameters([rclpy.parameter.Parameter('estacion_destino', value=est)])
        self.reiniciar_mision()
        self.state = CALIBRANDO_INICIO
        self.evento('ORDEN', estacion=est)
        self.get_logger().info(
            f'======================================================\n'
            f'  ORDEN DEL DASHBOARD: ESTACIÓN {est}\n'
            f'  Mantén el AGV quieto: calibrando IMU ~3 s y luego busca el tag de inicio.\n'
            f'======================================================')

    def reiniciar_mision(self):
        """Deja todo como al arrancar el nodo (sin tocar la IMU ni los encoders)."""
        self.fase = 'RUTA'
        self.comandos = []
        self.cmd_actual = None
        self.secuencia_activa = False
        self.ruta_manual_activa = False
        self.salida_elegida = None
        self.salida_tras_estacion_t = None
        self.obstaculo_activo = False
        self.libre_desde = None
        self.barrido = []
        self.inercia_recta = False
        self.giro_enc_activo = False
        self.integral_err = 0.0
        self.ultimo_tag_valido = -1
        self.estacionado_pub.publish(Bool(data=False))
        self.publish_pwm(0, 0, forzar=True)
        self.bias_samples = []
        self.paro_activo = False

    def control_cb(self, msg):
        cmd = msg.data.strip().upper()
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if cmd == 'PARO':
            if not self.paro_activo:
                self.paro_activo = True
                self.t_paro = now_sec
                self.publish_pwm(0, 0, forzar=True)
                self.get_logger().error('[PARO] ¡PARO DE EMERGENCIA! Motores en 0. (REANUDAR o CANCELAR desde el dashboard)')
                self.evento('PARO', estado=int(self.state))
            return
        if cmd == 'REANUDAR' and self.paro_activo:
            dur = now_sec - self.t_paro
            # corre los relojes para que los timeouts no cuenten el tiempo parado; la distancia del tramo
            # se sigue midiendo con el encoder, así que termina lo que le faltaba
            self.inicio_giro_time += dur
            self.inicio_fase_time += dur
            self.pausa_hasta += dur
            self.t_obst_inicio += dur
            if self.salida_tras_estacion_t is not None:
                self.salida_tras_estacion_t += dur
            self.inicio_tramo_time = now_sec      # arranque suave otra vez
            self.integral_err = 0.0
            self.giro_quieto_desde = None
            self.libre_desde = None
            self.paro_activo = False
            self.get_logger().info(f'[PARO] Reanudado después de {dur:.0f} s. Sigue donde iba.')
            self.evento('REANUDAR', parado_s=round(dur, 1))
            return
        if cmd in ('IGNORAR_OBST', 'DETECTAR_OBST'):
            self.ignorar_obst = (cmd == 'IGNORAR_OBST')
            if self.ignorar_obst:
                self.get_logger().warn('[OBSTÁCULO] Detección APAGADA desde el dashboard (no frena por el LiDAR).')
            else:
                self.get_logger().info('[OBSTÁCULO] Detección ENCENDIDA desde el dashboard.')
            self.evento('OBSTACULOS', deteccion=not self.ignorar_obst)
            return
        if cmd == 'CANCELAR':
            self.publish_pwm(0, 0, forzar=True)
            self.reiniciar_mision()
            self.state = ESPERANDO_ORDEN if bool(self.get_parameter('orden_remota').value) else MISION_COMPLETADA
            self.get_logger().warn('[PARO] Misión CANCELADA. Coloca el AGV en un tag y manda otra orden.')
            self.evento('CANCELADO')

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(r.size, dtype=np.float32) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, float(self.get_parameter('rango_min_lidar_m').value))) \
            & (r < msg.range_max)
        if not np.any(ok):
            self.frente_libre_m = float('inf')
            self.scan_t = self.get_clock().now().nanoseconds * 1e-9
            return
        r, ang = r[ok], ang[ok]
        th = ang + math.radians(float(self.get_parameter('lidar_offset_deg').value))
        x, y = r * np.cos(th), r * np.sin(th)
        medio = float(self.get_parameter('ancho_ventana_obstaculo_m').value) / 2.0
        frente = (x > 0.0) & (np.abs(y) < medio)
        a_frente = float(self.get_parameter('lidar_a_frente_m').value)
        self.frente_libre_m = float(np.min(x[frente]) - a_frente) if np.any(frente) else float('inf')
        k = int(np.argmin(r))
        self.diag_scan = (float(r[k]), math.degrees(float(ang[k])))
        self.scan_t = self.get_clock().now().nanoseconds * 1e-9

    def diagnostico_cb(self):
        if not bool(self.get_parameter('diagnostico_lidar').value):
            return
        if self.diag_scan is None:
            self.get_logger().warn('[LIDAR] No llega /scan. ¿Está corriendo el LiDAR (agv_bringup)?')
            return
        d, a = self.diag_scan
        fl = self.frente_libre_m
        self.get_logger().info(
            f'[LIDAR] Punto más cercano: {d * 100:.0f} cm a {a:.0f}° (ángulo del scan) | '
            f'frente libre: {"—" if fl == float("inf") else f"{fl * 100:.0f} cm"} '
            f'(lidar_offset_deg={float(self.get_parameter("lidar_offset_deg").value):.0f})')

    def revisar_obstaculo(self, restante, now_sec):
        """True = hay que quedarse quieto (obstáculo o esperando a que se despeje)."""
        if not bool(self.get_parameter('deteccion_obstaculos').value) or self.ignorar_obst:
            if self.obstaculo_activo:      # se apagó la detección estando frenado: sigue de inmediato
                self.obstaculo_activo = False
                self.libre_desde = None
                self.inicio_tramo_time = now_sec
                self.integral_err = 0.0
                self.get_logger().warn(f'[OBSTÁCULO] Ignorado desde el dashboard. Retomo: faltan {restante * 100:.0f} cm.')
                self.evento('OBSTACULO_LIBRE', falta_m=round(restante, 3),
                            espera_s=round(now_sec - self.t_obst_inicio, 1), ignorado=True)
            return False
        if now_sec - self.scan_t > float(self.get_parameter('timeout_scan_s').value):
            if bool(self.get_parameter('parar_sin_lidar').value):
                self.publish_pwm(0, 0)
                self.get_logger().error('[OBSTÁCULO] Sin /scan: AGV detenido (parar_sin_lidar).',
                                        throttle_duration_sec=2.0)
                return True
            self.get_logger().warn('[OBSTÁCULO] Sin /scan: avanzo SIN detección de obstáculos.',
                                   throttle_duration_sec=5.0)
            return False
        # Solo cuenta lo que está en lo que FALTA del tramo (+10 cm): la pared al final de un pasillo no lo frena
        lim = float(self.get_parameter('dist_reanudar_obstaculo_m' if self.obstaculo_activo
                                       else 'dist_frenado_obstaculo_m').value)
        alcance = min(lim, restante + 0.10)
        hay = self.frente_libre_m < alcance
        if hay:
            self.libre_desde = None
            self.publish_pwm(0, 0, forzar=not self.obstaculo_activo)
            if not self.obstaculo_activo:
                self.obstaculo_activo = True
                self.t_obst_inicio = now_sec
                self.integral_err = 0.0
                self.get_logger().warn(
                    f'[OBSTÁCULO] Algo a {self.frente_libre_m * 100:.0f} cm. FRENO. '
                    f'Faltan {restante * 100:.0f} cm de este tramo; los termino cuando se quite.')
                self.evento('OBSTACULO', distancia_cm=round(self.frente_libre_m * 100), falta_m=round(restante, 3))
            else:
                self.get_logger().info(
                    f'[OBSTÁCULO] Sigue ahí ({self.frente_libre_m * 100:.0f} cm). Esperando '
                    f'{now_sec - self.t_obst_inicio:.0f} s...', throttle_duration_sec=2.0)
            return True
        if self.obstaculo_activo:
            self.publish_pwm(0, 0)
            if self.libre_desde is None:
                self.libre_desde = now_sec
            if now_sec - self.libre_desde < float(self.get_parameter('tiempo_libre_reanudar_s').value):
                return True
            self.obstaculo_activo = False
            self.libre_desde = None
            self.inicio_tramo_time = now_sec   # arranque suave otra vez
            self.integral_err = 0.0
            self.get_logger().info(f'[OBSTÁCULO] Libre. Retomo: faltan {restante * 100:.0f} cm.')
            self.evento('OBSTACULO_LIBRE', falta_m=round(restante, 3), espera_s=round(now_sec - self.t_obst_inicio, 1))
        return False

    def evento(self, tipo, **datos):
        """Publica un evento JSON en /agv_evento con la pose actual (x, y en m; yaw en grados)."""
        d = {'evento': tipo, 't': round(self.get_clock().now().nanoseconds * 1e-9, 3),
             'x': round(float(self.pose_actual[0]), 3), 'y': round(float(self.pose_actual[1]), 3),
             'yaw': round(float(self.yaw), 1)}
        d.update(datos)
        self.evento_pub.publish(String(data=json.dumps(d)))

    def terminar_en_estacion(self):
        dest = self.destino()
        self.publish_pwm(0, 0, forzar=True)
        self.state = MISION_COMPLETADA
        self.fase = 'EN_ESTACION'
        self.get_logger().info(
            f'======================================================\n'
            f'  EN LA ESTACIÓN {dest}\n'
            f'  Pose odometría: ({self.pose_actual[0]:.2f}, {self.pose_actual[1]:.2f}) | yaw={self.yaw:.1f}°\n'
            f'  Listo para tu secuencia.\n'
            f'======================================================')
        self.en_estacion_pub.publish(String(data=json.dumps(
            {'estacion': dest, 'x': round(self.pose_actual[0], 2),
             'y': round(self.pose_actual[1], 2), 'yaw': round(self.yaw, 1)})))
        self.evento('FIN', estacion=dest)
        if not self.es_destino_rfid() and bool(self.get_parameter('salir_tras_estacion').value):
            espera = float(self.get_parameter('espera_en_estacion_s').value)
            self.salida_tras_estacion_t = self.get_clock().now().nanoseconds * 1e-9 + espera
            self.get_logger().info(f'[SALIDA] En {espera:.0f} s sale a la salida más cercana...')

    def iniciar_pausa(self, now_sec, duracion=None):
        if duracion is None:
            duracion = float(self.get_parameter('pausa_tramo_s').value)
        self.pausa_hasta = now_sec + duracion
        self.inicio_pausa = now_sec
        self.bias_pausa = []
        self.ticks_pausa = (self.ticksL, self.ticksR)
        self.state = PAUSA_TRAMO

    def publicar_pose_inicial_amcl(self, x, y, yaw_deg):
        if not bool(self.get_parameter('publicar_pose_inicial_amcl').value):
            return
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = float(x)
        m.pose.pose.position.y = float(y)
        m.pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
        m.pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.15 ** 2      # x: ±15 cm (las coordenadas de los tags no son exactas)
        cov[7] = 0.15 ** 2      # y
        cov[35] = math.radians(8.0) ** 2   # yaw: ±8°
        m.pose.covariance = cov
        self.initialpose_pub.publish(m)
        self.get_logger().info(f'[LIDAR] Pose inicial enviada a AMCL: ({x:.2f}, {y:.2f}, {yaw_deg:.0f}°)')

    def publish_pwm(self, pwmL, pwmR, forzar=False):
        # CAMBIO: antes se mandaban 100 mensajes/s al ESP32 aunque el valor no cambiara.
        # Eso satura micro-ROS y provoca cortes de /imu/data y /wheel_ticks.
        # Ahora solo se envía si cambia, o cada 0.1 s como "sigo vivo".
        par = (int(pwmL), int(pwmR))
        t = self.get_clock().now().nanoseconds * 1e-9
        if not forzar and par == self.pwm_enviado and (t - self.t_pwm_enviado) < 0.1:
            return
        msg = Int32MultiArray()
        msg.data = [par[0], par[1]]
        self.pwm_pub.publish(msg)
        self.pwm_enviado = par
        self.t_pwm_enviado = t

    def pid_recto(self, pwm_base, dt):
        kp = float(self.get_parameter('kp_yaw').value)
        ki = float(self.get_parameter('ki_yaw').value)
        kd = float(self.get_parameter('kd_yaw').value)
        i_max = float(self.get_parameter('i_max').value)

        err = self.normalizar_angulo(self.yaw - self.heading_obj)
        p_term = kp * err
        self.integral_err = max(min(self.integral_err + err * dt, i_max), -i_max)
        i_term = ki * self.integral_err
        # CAMBIO: derivada = velocidad angular medida (antes diferencia de errores, muy ruidosa)
        d_term = kd * self.gz_prev
        self.last_err = err

        trim = int(max(min(p_term + i_term + d_term, 30.0), -30.0))
        tf = int(self.get_parameter('trim_fijo').value)
        self.publish_pwm(pwm_base - trim + tf, pwm_base + trim - tf)

    # =====================================================================
    # CONTROL
    # =====================================================================
    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_control_time).nanoseconds * 1e-9
        self.last_control_time = now
        if dt <= 0.0 or dt > 0.1:
            dt = 0.01
        now_sec = now.nanoseconds * 1e-9

        # 3-dic: PARO DE EMERGENCIA: motores en 0 y nada avanza hasta REANUDAR o CANCELAR
        if self.paro_activo:
            self.publish_pwm(0, 0)
            self.get_logger().warn('[PARO] AGV detenido por paro de emergencia (dashboard).', throttle_duration_sec=3.0)
            return

        # 3-dic: salida automática después de una estación 1/3/4
        if self.salida_tras_estacion_t is not None and now_sec >= self.salida_tras_estacion_t:
            self.salida_tras_estacion_t = None
            self.fase = 'SALIDA'
            self.comandos = []
            self.secuencia_activa = False
            self.ruta_manual_activa = False
            self.state = PLANIFICANDO_ASTAR
            self.evento('SALIDA_INICIO', estacion=self.destino())
            self.get_logger().info('[SALIDA] Saliendo de la estación hacia la salida más cercana...')

        # 3-dic: avisa al dashboard que puede recibir una orden
        if bool(self.get_parameter('orden_remota').value) and self.puede_recibir_orden() \
                and now_sec - self.t_listo > 4.0:
            self.t_listo = now_sec
            self.evento('LISTO', deteccion_obstaculos=not self.ignorar_obst)

        if self.state in (CALIBRANDO_INICIO, MISION_COMPLETADA, ESTACIONADO, SALIDA_COMPLETADA, ESPERANDO_ORDEN):
            self.publish_pwm(0, 0)
            return

        # Watchdog IMU y Encoders
        if (not self.imu_recibida) or ((now - self.last_imu_time).nanoseconds * 1e-9 > 0.30):
            self.publish_pwm(0, 0)
            self.get_logger().error('Sin datos frescos de /imu/data!', throttle_duration_sec=2.0)
            return

        if (not self.ticks_recibidos) or ((now - self.last_ticks_time).nanoseconds * 1e-9 > 0.30):
            self.publish_pwm(0, 0)
            self.get_logger().error('Sin datos frescos de /wheel_ticks!', throttle_duration_sec=2.0)
            return

        pwm_busqueda = int(self.get_parameter('pwm_busqueda').value)
        pwm_recto = int(self.get_parameter('pwm_recto').value)

        # =====================================================================
        # ETAPA INICIAL: DETECCIÓN Y ALINEACIÓN CON TAG 1, 2, 3 O 4
        # =====================================================================
        if self.state == BUSCANDO_TAG_INICIAL:
            tags_validos = list(self.get_parameter('tags_inicio_validos').value)
            timeout_v = float(self.get_parameter('timeout_vision_s').value)
            vision_ok = (now_sec - self.last_vision_time) <= timeout_v
            tag_valido = (self.tag_id in tags_validos) and (self.tag_id in self.estaciones_tag)

            # 1) Confirmado (centrado + distancia durante varios frames) -> localizar
            if vision_ok and self.confirmado and tag_valido:
                self.publish_pwm(0, 0)
                self.id_inicio_detectado = self.tag_id
                x0, y0, yaw0 = self.estaciones_tag[self.tag_id]
                self.pose_actual = [x0, y0, yaw0]
                self.publicar_pose_inicial_amcl(x0, y0, yaw0)
                self.yaw = yaw0
                self.heading_obj = yaw0

                lx = float(self.get_parameter('llegada_x').value)
                ly = float(self.get_parameter('llegada_y').value)
                por_id = list(self.get_parameter('llegada_y_por_id').value)
                if 0 <= self.tag_id - 1 < len(por_id):
                    ly = float(por_id[self.tag_id - 1])
                por_id_x = list(self.get_parameter('llegada_x_por_id').value)
                if 0 <= self.tag_id - 1 < len(por_id_x):
                    lx = float(por_id_x[self.tag_id - 1])

                # CAMBIO: otra estación -> llegada 20 cm antes de la pose de su tag
                dest = self.destino()
                if not self.es_destino_rfid():
                    fija = [float(v) for v in self.get_parameter(f'llegada_fija_est{dest}').value]
                    seq = str(self.get_parameter(f'secuencia_id{self.tag_id}_est{dest}').value).strip()
                    if dest == self.tag_id and len(fija) < 2 and not seq:
                        self.publish_pwm(0, 0, forzar=True)
                        self.state = MISION_COMPLETADA
                        self.get_logger().info(
                            f'======================================================\n'
                            f'  YA ESTÁS EN LA ESTACIÓN {dest} (saliste del ID {self.tag_id}). No hay ruta.\n'
                            f'======================================================')
                        self.en_estacion_pub.publish(String(data=json.dumps(
                            {'estacion': dest, 'x': x0, 'y': y0, 'yaw': yaw0})))
                        return
                    lx, ly, _ = self.punto_estacion(dest)
                self.goal_actual_xy = (lx, ly)

                self.pausa_hasta = now_sec + 1.0
                self.state = PAUSA_LOCALIZACION
                self.evento('INICIO', id=int(self.tag_id), estacion=int(dest))
                self.get_logger().info(
                    f'Confirmado ID inicial {self.tag_id} en ({x0:.2f}, {y0:.2f}, {yaw0:.0f}°). '
                    f'Destino: ESTACIÓN {dest}. Planificando ruta A* hacia ({lx:.2f}, {ly:.2f})...'
                )
                return

            # 2) CAMBIO: ya está a la distancia -> no avanza, gira sobre su eje hasta centrar
            tam_min = float(self.get_parameter('tamano_minimo_px').value)
            if vision_ok and tag_valido and self.tam_px >= tam_min:
                tol = float(self.get_parameter('tolerancia_centro_px').value)
                sentido = int(self.get_parameter('sentido_vision').value)
                err = sentido * self.error_x_px
                self.heading_obj = self.yaw
                self.integral_err = 0.0
                self.last_err = 0.0

                if abs(err) <= tol:
                    self.publish_pwm(0, 0)   # Quieto mientras apriltag_alineacion confirma
                    return

                pwm_g = int(self.get_parameter('pwm_giro_tag').value)
                zona = float(self.get_parameter('zona_pulsos_px').value)
                if abs(err) < zona:
                    # Cerca del centro: pulsos cortos para no pasarse
                    on = float(self.get_parameter('pulso_on_s').value)
                    off = float(self.get_parameter('pulso_off_s').value)
                    if (now_sec % (on + off)) >= on:
                        self.publish_pwm(0, 0)
                        return
                g = pwm_g if err > 0 else -pwm_g
                # err > 0 (tag a la derecha) -> izquierda adelante, derecha atrás
                self.publish_pwm(g, -g)
                return

            # 3) Aproximación: avanza corrigiendo hacia el centro del tag
            viendo_tag = vision_ok and (tag_valido or ((now_sec - self.ultimo_tag_time) < 0.25))
            if viendo_tag:
                kp_vis = float(self.get_parameter('kp_vision').value)
                max_vis = int(self.get_parameter('trim_vision_max').value)
                sentido = int(self.get_parameter('sentido_vision').value)

                trim_vis = int(max(min(sentido * kp_vis * self.error_x_px, max_vis), -max_vis))
                self.heading_obj = self.yaw
                self.integral_err = 0.0
                self.last_err = 0.0

                # Baja un poco la velocidad mientras más separado esté, para que le dé tiempo de corregir
                red = float(self.get_parameter('reduccion_por_error').value)
                factor = max(0.6, 1.0 - red * abs(self.error_x_px) / 100.0)
                base = int(pwm_busqueda * factor)

                # La rueda exterior va a velocidad normal + corrección; la interior frena más.
                # Piso de 56 PWM para que ninguna rueda se clave al hacer la curva de centrado
                if trim_vis >= 0:   # Tag a la derecha -> gira a la derecha
                    pwmL = min(255, pwm_busqueda + trim_vis)
                    pwmR = max(56, base - trim_vis)
                else:               # Tag a la izquierda -> gira a la izquierda
                    pwmL = max(56, base + trim_vis)
                    pwmR = min(255, pwm_busqueda - trim_vis)
                self.publish_pwm(pwmL, pwmR)
                return

            # 4) Sin tag: recto con IMU
            self.pid_recto(pwm_busqueda, dt)
            return

        # =====================================================================
        # PAUSA Y PLANIFICACIÓN A* HACIA LA LLEGADA
        # =====================================================================
        if self.state == PAUSA_LOCALIZACION:
            self.publish_pwm(0, 0)
            if now_sec >= self.pausa_hasta:
                if self.grid is None:
                    self.get_logger().warn('Esperando /map para calcular A*...', throttle_duration_sec=2.0)
                    return
                self.state = PLANIFICANDO_ASTAR
            return

        if self.state == PLANIFICANDO_ASTAR:
            self.publish_pwm(0, 0)
            start_xy = (self.pose_actual[0], self.pose_actual[1])

            # CAMBIO: viaje a la salida más cercana (sin ajustes por ID)
            if self.fase == 'SALIDA':
                texto = self.salida_grabada()
                if texto:
                    pasos = self.parsear_secuencia(texto)
                    if pasos is None:
                        self.get_logger().error(f'[SALIDA] secuencia_salida_est{self.destino()} tiene un error: "{texto}". Uso A*.')
                    else:
                        num = int(self.get_parameter(f'salida_num_est{self.destino()}').value)
                        xs = [float(v) for v in self.get_parameter('salidas_x').value]
                        ys = [float(v) for v in self.get_parameter('salidas_y').value]
                        goal = (xs[num - 1], ys[num - 1]) if 1 <= num <= len(xs) else (self.pose_actual[0], self.pose_actual[1])
                        self.salida_elegida = (num, goal)
                        self.goal_actual_xy = goal
                        self.comandos = pasos
                        self.secuencia_activa = True
                        self.ang_secuencia = self.yaw
                        self.get_logger().info(f'[SALIDA] Salida GRABADA de la estación {self.destino()} '
                                               f'a la salida {num}: {texto}')
                        self.cargar_siguiente_comando()
                        return
                mejor = self.elegir_salida()
                if mejor is None:
                    self.get_logger().error('[SALIDA] No hay ruta a ninguna salida. AGV detenido.')
                    self.state = SALIDA_COMPLETADA
                    return
                num, goal, ruta_xy, largo = mejor
                self.salida_elegida = (num, goal)

                if bool(self.get_parameter('salida_fija').value) and self.es_destino_rfid():
                    # CAMBIO: maniobra fija: girar al ángulo y avanzar recto la distancia indicada
                    ang = float(self.get_parameter('salida_fija_angulo').value)
                    d = float(self.get_parameter('salida_fija_avance_m').value)
                    x1, y1 = start_xy
                    x2 = x1 + d * math.cos(math.radians(ang))
                    y2 = y1 + d * math.sin(math.radians(ang))
                    self.goal_actual_xy = (x2, y2)
                    self.comandos = [('GIRAR', ang), ('AVANZAR', d, ang, x1, y1, x2, y2)]
                    self.publicar_path_foxglove([start_xy, (x2, y2)])
                    self.get_logger().info(
                        f'[SALIDA] Salida más cercana: {num} ({largo:.2f} m por A*). '
                        f'Maniobra fija: girar a {ang:.0f}° y avanzar {d * 100:.0f} cm.')
                else:
                    self.goal_actual_xy = goal
                    self.publicar_path_foxglove(ruta_xy)
                    self.comandos = self.ruta_a_comandos(ruta_xy, self.yaw)
                    self.get_logger().info(
                        f'[SALIDA] Salida más cercana: {num} ({largo:.2f} m). Ruta: '
                        f'{[(c[0], round(c[1], 2)) for c in self.comandos]}')
                self.cargar_siguiente_comando()
                return

            # CAMBIO: secuencia programada para esta pareja origen -> estación (3-dic: también estación 2)
            if True:
                nombre = f'secuencia_id{self.id_inicio_detectado}_est{self.destino()}'
                texto = str(self.get_parameter(nombre).value).strip()
                if texto:
                    pasos = self.parsear_secuencia(texto)
                    if pasos is None:
                        self.get_logger().error(f'[SECUENCIA] {nombre} tiene un error: "{texto}". AGV detenido.')
                        self.state = MISION_COMPLETADA
                        return
                    self.comandos = pasos
                    self.secuencia_activa = True
                    self.ang_secuencia = self.pose_actual[2]
                    self.get_logger().info(f'[SECUENCIA] ID {self.id_inicio_detectado} -> estación '
                                           f'{self.destino()} ({nombre}): {texto}')
                    self.cargar_siguiente_comando()
                    return

            # CAMBIO: ruta manual para esta pareja origen -> estación (sin A*)
            if not self.es_destino_rfid():
                nombre = f'ruta_manual_id{self.id_inicio_detectado}_est{self.destino()}'
                pts = [float(v) for v in self.get_parameter(nombre).value]
                if len(pts) >= 2 and len(pts) % 2 == 0:
                    puntos = [start_xy] + [(pts[k], pts[k + 1]) for k in range(0, len(pts), 2)]
                    self.comandos = self.ruta_a_comandos(puntos, self.pose_actual[2])
                    self.aplicar_ajuste_tramos()
                    ult = [c for c in self.comandos if c[0] == 'AVANZAR']
                    if ult:
                        self.goal_actual_xy = (ult[-1][5], ult[-1][6])
                    self.ruta_manual_activa = True
                    self.publicar_path_foxglove(puntos)
                    self.get_logger().info(
                        f'[MANUAL] ID {self.id_inicio_detectado} -> estación {self.destino()} ({nombre}): '
                        f'{[(c[0], round(c[1], 2)) for c in self.comandos]}')
                    self.cargar_siguiente_comando()
                    return

            # CAMBIO: avance directo para este ID (sin A*)
            directos = [float(v) for v in self.get_parameter('avance_directo_m').value]
            idx = self.id_inicio_detectado - 1
            if self.es_destino_rfid() and 0 <= idx < len(directos) and directos[idx] > 0.0:
                d = directos[idx]
                ang = self.yaw                       # misma dirección en la que vio el tag
                a = math.radians(ang)
                x2 = start_xy[0] + d * math.cos(a)
                y2 = start_xy[1] + d * math.sin(a)
                self.goal_actual_xy = (x2, y2)
                self.comandos = [('AVANZAR', d, ang, start_xy[0], start_xy[1], x2, y2)]
                self.publicar_path_foxglove([start_xy, (x2, y2)])
                self.get_logger().info(
                    f'[DIRECTO] ID {self.id_inicio_detectado}: avanzando {d * 100:.1f} cm a {ang:.0f}° '
                    f'(sin A*) y luego estacionamiento RFID')
                self.cargar_siguiente_comando()
                return

            ruta_xy = self.calcular_astar(start_xy, self.goal_actual_xy)
            if not ruta_xy:
                self.state = MISION_COMPLETADA
                return

            self.publicar_path_foxglove(ruta_xy)
            self.comandos = self.ruta_a_comandos(ruta_xy, self.pose_actual[2])
            self.aplicar_extra_primer_tramo()
            self.aplicar_ajuste_tramos()
            # La llegada real es el final del último tramo ya ajustado (para que el log no marque error falso)
            ult = [c for c in self.comandos if c[0] == 'AVANZAR']
            if ult:
                self.goal_actual_xy = (ult[-1][5], ult[-1][6])
            self.get_logger().info(f'[A*] Ruta cargada hacia {self.goal_actual_xy}: {self.comandos}')
            self.cargar_siguiente_comando()
            return

        # =====================================================================
        # EJECUCIÓN DE TRAMOS A*
        # =====================================================================
        if self.state == PAUSA_TRAMO:
            self.publish_pwm(0, 0)
            if now_sec >= self.pausa_hasta:
                self.cargar_siguiente_comando()
            return

        if self.state == GIRANDO:
            err = self.normalizar_angulo(self.heading_obj - self.yaw)
            tol_giro = float(self.get_parameter('tol_giro').value)

            if (now_sec - self.inicio_giro_time) > 15.0:
                self.publish_pwm(0, 0)
                self.get_logger().warn('Timeout en giro.')
                self.giro_enc_activo = False
                self.iniciar_pausa(now_sec)
                return

            # CAMBIO: anticipa la inercia. Si gira a X °/s, en 'anticipo' segundos avanzará X*anticipo grados más.
            anticipo = abs(self.gz_prev) * float(self.get_parameter('anticipo_giro_s').value)
            if abs(err) > tol_giro + anticipo:
                self.giro_quieto_desde = None
                pwm_giro = int(self.get_parameter('pwm_giro').value)
                pwm_min = int(self.get_parameter('pwm_giro_fino').value)
                lento = float(self.get_parameter('giro_lento_deg').value)
                # CAMBIO: frenado gradual (antes eran escalones y pulsos al final)
                f = min(1.0, abs(err) / lento)
                pwm = int(pwm_min + (pwm_giro - pwm_min) * f)

                kp_bal = float(self.get_parameter('kp_bal').value)
                bal_max = int(self.get_parameter('bal_max').value)
                dL = abs(self.ticksL - self.giroL)
                dR = abs(self.ticksR - self.giroR)
                bal = int(max(min(kp_bal * (dR - dL), bal_max), -bal_max))

                pwmL = max(min(pwm + bal, 255), 54)
                pwmR = max(min(pwm - bal, 255), 54)

                if err > 0:
                    self.dir_giro = 1      # izquierda adelante -> el yaw sube
                    self.publish_pwm(pwmL, -pwmR)
                else:
                    self.dir_giro = -1
                    self.publish_pwm(-pwmL, pwmR)
            else:
                # CAMBIO: apaga motores y espera a que el robot DEJE DE GIRAR por inercia.
                # Solo termina si ya está quieto y dentro de tolerancia; si se pasó, lo corrige.
                self.publish_pwm(0, 0)
                if abs(self.gz_prev) > float(self.get_parameter('vel_quieto_dps').value):
                    self.giro_quieto_desde = None
                    return
                if self.giro_quieto_desde is None:
                    self.giro_quieto_desde = now_sec
                    return
                if (now_sec - self.giro_quieto_desde >= float(self.get_parameter('tiempo_asentar_s').value)
                        and abs(err) <= tol_giro):
                    self.get_logger().info(f'[A*] Giro terminado: yaw={self.yaw:.1f}° (objetivo {self.heading_obj:.1f}°)')
                    self.evento('GIRO_FIN', objetivo=round(self.heading_obj, 1))
                    self.giro_enc_activo = False
                    self.iniciar_pausa(now_sec, float(self.get_parameter('pausa_tras_giro_s').value))
            return

        if self.state == AVANZANDO_TRAMO:
            _, dist_obj, ang, x1, y1, x2, y2 = self.cmd_actual[:7]
            tramo_muy_lento = self.cmd_actual[7] if len(self.cmd_actual) > 7 else 0.0
            a = math.radians(ang)
            ux, uy = math.cos(a), math.sin(a)
            rx = self.pose_actual[0] - x1
            ry = self.pose_actual[1] - y1
            avance = rx * ux + ry * uy            # cuánto ha avanzado a lo largo de la línea
            e_lat = -rx * uy + ry * ux            # + = robot a la IZQUIERDA de la línea
            restante = dist_obj - avance

            if restante > 0.0:
                if self.revisar_obstaculo(restante, now_sec):
                    return
                # CAMBIO: seguimiento de línea. Si está desplazado, apunta de regreso a la línea.
                k = float(self.get_parameter('k_lateral').value)
                mx = float(self.get_parameter('max_corr_lateral_deg').value)
                corr = max(min(math.degrees(math.atan(k * e_lat)), mx), -mx)
                self.heading_obj = ang - corr

                dist_fren = float(self.get_parameter('dist_frenado').value)
                pwm_lento = int(self.get_parameter('pwm_lento').value)
                pwm_base = pwm_recto if restante > dist_fren else pwm_lento
                if tramo_muy_lento > 0.0 and restante <= tramo_muy_lento:
                    pwm_base = int(self.get_parameter('pwm_muy_lento').value)   # paso A...L...
                # CAMBIO: arranque suave (de pwm_lento a pwm_recto) para no dar tirón ni patinar
                rampa = float(self.get_parameter('rampa_pwm_s').value)
                pwm_base = int(min(pwm_base, pwm_lento + rampa * (now_sec - self.inicio_tramo_time)))
                self.pid_recto(pwm_base, dt)
                self.get_logger().info(
                    f'[RECTA] falta={restante * 100:.0f}cm lateral={e_lat * 100:+.1f}cm '
                    f'yaw={self.yaw:.1f}° obj={self.heading_obj:.1f}° gz={self.gz_prev:+.2f}°/s '
                    f'bias={self.gyro_bias:+.3f}', throttle_duration_sec=0.5)
            else:
                self.publish_pwm(0, 0)
                self.heading_obj = ang
                self.inercia_recta = True
                self.get_logger().info(
                    f'[A*] Tramo terminado. Error lateral {e_lat * 100:+.1f} cm, '
                    f'pose=({self.pose_actual[0]:.2f}, {self.pose_actual[1]:.2f})')
                self.evento('AVANCE_FIN', error_lateral_cm=round(e_lat * 100, 1))
                self.iniciar_pausa(now_sec)
            return

        # =====================================================================
        # CAMBIO: ESTACIONAMIENTO RFID - ALINEACIÓN CON TAG 200
        # =====================================================================
        if self.state == ALINEANDO_RFID:
            tag_rfid = int(self.get_parameter('tag_rfid').value)
            timeout_v = float(self.get_parameter('timeout_vision_s').value)
            vision_ok = (now_sec - self.last_vision_time) <= timeout_v
            t_fase = now_sec - self.inicio_fase_time

            if t_fase > float(self.get_parameter('timeout_rfid_s').value):
                self.publish_pwm(0, 0)
                self.state = ESTACIONADO
                self.get_logger().error(f'[RFID] No se pudo alinear con el tag {tag_rfid}. AGV detenido.')
                return

            # Confirmado (centrado + a la distancia, 5 frames) -> avance final
            if vision_ok and self.confirmado and self.tag_id == tag_rfid:
                self.publish_pwm(0, 0)
                self.yaw_rfid = self.yaw
                self.heading_obj = self.yaw
                self.integral_err = 0.0
                self.rfidL, self.rfidR = self.ticksL, self.ticksR
                self.inicio_tramo_time = now_sec
                self.state = AVANZANDO_RFID
                d_rfid = float(self.get_parameter('avance_rfid_m').value)   # 3-dic: evento para el dashboard
                a_rfid = math.radians(self.yaw)
                self.evento('AVANCE_INICIO', distancia=round(d_rfid, 3), rumbo=round(self.yaw, 1), direccion='ADELANTE',
                            destino_x=round(self.pose_actual[0] + d_rfid * math.cos(a_rfid), 3),
                            destino_y=round(self.pose_actual[1] + d_rfid * math.sin(a_rfid), 3), rfid=True)
                self.get_logger().info(
                    f'[RFID] Tag {tag_rfid} CONFIRMADO (yaw={self.yaw:.1f}°). '
                    f'Avanzando {self.get_parameter("avance_rfid_m").value * 100:.0f} cm...')
                return

            viendo = vision_ok and (self.tag_id == tag_rfid or (now_sec - self.ultimo_rfid_time) < 0.25)
            if viendo:
                self.barrido = []
                self.centrar_con_tag(now_sec, int(self.get_parameter('pwm_acercar_tag_rfid').value))
                return

            # No lo ve: espera 1 s (la cámara puede tardar) y luego barre ±25° buscándolo
            if t_fase < 1.0:
                self.publish_pwm(0, 0)
                return
            if not self.barrido:
                b = float(self.get_parameter('barrido_rfid_deg').value)
                ang0 = float(self.get_parameter('angulo_estacion').value)
                self.barrido = [ang0 + b, ang0 - b, ang0]
                self.get_logger().warn(f'[RFID] No veo el tag {tag_rfid}; buscando girando ±{b:.0f}°...')
            if self.pivotar_a_angulo(self.barrido[0], now_sec):
                self.barrido.pop(0)
                if not self.barrido:
                    self.publish_pwm(0, 0)
                    self.state = ESTACIONADO
                    self.get_logger().error(f'[RFID] Tag {tag_rfid} no encontrado. AGV detenido.')
            return

        # =====================================================================
        # CAMBIO: ESTACIONAMIENTO RFID - AVANCE FINAL (30 cm, últimos 10 muy lento)
        # =====================================================================
        if self.state == AVANZANDO_RFID:
            ticks_m = float(self.get_parameter('ticks_por_metro').value)
            recorrido = ((abs(self.ticksL - self.rfidL) + abs(self.ticksR - self.rfidR)) / 2.0) / ticks_m
            total = float(self.get_parameter('avance_rfid_m').value)
            restante = total - recorrido

            if restante > 0.0:
                self.heading_obj = self.yaw_rfid     # mantiene el rumbo con el que se alineó
                lento = float(self.get_parameter('tramo_lento_rfid_m').value)
                pwm_l = int(self.get_parameter('pwm_rfid_lento').value)
                pwm_n = int(self.get_parameter('pwm_rfid').value)
                if restante > lento:
                    rampa = float(self.get_parameter('rampa_pwm_s').value)
                    base = int(min(pwm_n, pwm_l + rampa * (now_sec - self.inicio_tramo_time)))
                else:
                    base = pwm_l
                self.pid_recto(base, dt)
                self.get_logger().info(f'[RFID] falta {restante * 100:.1f} cm (PWM {base})',
                                       throttle_duration_sec=1.0)
            else:
                self.publish_pwm(0, 0, forzar=True)
                self.state = ESTACIONADO
                self.fase = 'ESTACIONADO'
                self.estacionado_pub.publish(Bool(data=True))   # -> lector_rfid lee la tarjeta
                self.evento('AVANCE_FIN', error_lateral_cm=0.0, rfid=True)   # 3-dic: eventos para el dashboard
                self.evento('ESTACIONADO', estacion=self.destino())
                self.get_logger().info(
                    f'======================================================\n'
                    f'  ESTACIONADO EN EL LECTOR RFID\n'
                    f'  Avance final: {recorrido * 100:.1f} cm | yaw={self.yaw:.1f}°\n'
                    f'  Pose odometría: ({self.pose_actual[0]:.2f}, {self.pose_actual[1]:.2f})\n'
                    f'======================================================')
            return

        # =====================================================================
        # CAMBIO: SALIDA - retroceso corto para despegarse de la estación
        # =====================================================================
        if self.state == RETRO_TRAMO:
            ticks_m = float(self.get_parameter('ticks_por_metro').value)
            hecho = ((abs(self.ticksL - self.retroL) + abs(self.ticksR - self.retroR)) / 2.0) / ticks_m
            if hecho < self.cmd_actual[1]:
                p = int(self.get_parameter('pwm_retro_tramo').value)
                self.publish_pwm(-p, -p)
            else:
                self.publish_pwm(0, 0)
                self.get_logger().info(f'[SECUENCIA] Retroceso listo ({hecho * 100:.0f} cm).')
                self.iniciar_pausa(now_sec)
            return

        if self.state == RETROCEDIENDO:
            ticks_m = float(self.get_parameter('ticks_por_metro').value)
            hecho = ((abs(self.ticksL - self.retroL) + abs(self.ticksR - self.retroR)) / 2.0) / ticks_m
            if hecho < float(self.get_parameter('retroceso_salida_m').value):
                p = int(self.get_parameter('pwm_retroceso').value)
                self.publish_pwm(-p, -p)
            else:
                self.publish_pwm(0, 0)
                self.get_logger().info(
                    f'[SALIDA] Retroceso listo ({hecho * 100:.0f} cm). Buscando la salida más cercana...')
                self.evento('AVANCE_FIN', error_lateral_cm=0.0)
                self.state = PLANIFICANDO_ASTAR

def menu_estacion(node):
    """Pregunta a qué estación ir (si no se pasó -p estacion_destino:=N)."""
    if int(node.get_parameter('estacion_destino').value) in (1, 2, 3, 4):
        return True
    print('\n' + '=' * 50)
    print('   ¿A QUÉ ESTACIÓN VA EL AGV?')
    print('=' * 50)
    print('   1) Estación 1  (tag ID 1)')
    print('   2) Estación 2  (RFID: estaciona, lee tarjeta y espera al PLC)')
    print('   3) Estación 3  (tag ID 3)')
    print('   4) Estación 4  (tag ID 4)')
    print('   q) Salir')
    print('=' * 50)
    while True:
        try:
            op = input('Elige 1, 2, 3 o 4: ').strip().lower()
        except (EOFError, KeyboardInterrupt):
            return False
        if op == 'q':
            return False
        if op in ('1', '2', '3', '4'):
            node.set_parameters([rclpy.parameter.Parameter('estacion_destino', value=int(op))])
            print(f'\n-> Destino: ESTACIÓN {op}. Mantén el AGV quieto: calibrando IMU...\n')
            return True
        print('Opción no válida.')


def main(args=None):
    rclpy.init(args=args)
    node = NavegacionAStarNode()
    if bool(node.get_parameter('orden_remota').value) and not str(node.get_parameter('secuencia_prueba').value).strip():
        node.state = ESPERANDO_ORDEN
        print('\n' + '=' * 60)
        print('   ESPERANDO ORDEN DEL DASHBOARD (elige la estación ahí)')
        print('   Prueba sin dashboard:  ros2 topic pub --once /agv_orden std_msgs/msg/Int32 "{data: 2}"')
        print('=' * 60 + '\n')
    elif str(node.get_parameter('secuencia_prueba').value).strip():
        node.set_parameters([rclpy.parameter.Parameter('estacion_destino', value=1)])
        print('\n-> MODO PRUEBA (sin tags). Mantén el AGV quieto: calibrando IMU...\n')
    elif not menu_estacion(node):
        node.destroy_node()
        rclpy.shutdown()
        return
    # La calibración de la IMU arranca ahora (después del menú), con el AGV quieto
    node.bias_samples = []
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_pwm(0, 0, forzar=True)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
