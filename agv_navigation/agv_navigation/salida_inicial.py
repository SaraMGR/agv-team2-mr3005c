#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, Float32, Int32MultiArray
from sensor_msgs.msg import Imu
import math


class SalidaInicialNode(Node):
    def __init__(self):
        super().__init__('salida_inicial_node')

        # Parámetros calibrados de motores e IMU
        self.declare_parameter('pwm_recto', 75)
        self.declare_parameter('pwm_min_avance', 45)    # Avance mínimo mientras centra (evita zona muerta)
        self.declare_parameter('kp_yaw', 3.8)
        self.declare_parameter('ki_yaw', 0.35)
        self.declare_parameter('kd_yaw', 0.6)
        self.declare_parameter('i_max', 15.0)

        # Parámetros de centrado visual (cámara)
        self.declare_parameter('kp_vision', 0.45)
        self.declare_parameter('trim_vision_max', 35)
        self.declare_parameter('sentido_vision', 1)
        self.declare_parameter('error_x_reduccion_px', 300.0)  # Error con el que el avance baja al mínimo
        # CAMBIO: se agrega el ID 30 (el tag que ve la cámara)
        self.declare_parameter('tags_inicio_validos', [1, 2, 3, 4, 30])
        # CAMBIO: si no llegan datos de visión en este tiempo, se considera tag perdido
        self.declare_parameter('timeout_vision_s', 0.3)
        # CAMBIO: fase final de giro sobre su eje
        self.declare_parameter('tamano_minimo_px', 95.0)  # Igual que en apriltag_alineacion
        self.declare_parameter('tolerancia_centro_px', 12.0)  # Igual que en apriltag_alineacion
        self.declare_parameter('kp_giro', 0.5)
        self.declare_parameter('pwm_min_giro', 38)   # PWM mínimo para que las ruedas venzan la fricción
        self.declare_parameter('pwm_max_giro', 55)

        # Estado de visión
        self.confirmado = False
        self.tag_id = -1
        self.error_x_px = 0.0
        self.tam_px = 0.0
        self.mision_cumplida = False
        self.tag_inicio_detectado = None
        self.last_vision_time = None
        self.ids_ignorados = set()

        # Estado IMU
        self.yaw = 0.0
        self.heading_obj = 0.0
        self.gyro_bias = 0.0
        self.bias_samples = []
        self.calibrando_bias = True
        self.integral_err = 0.0
        self.last_err = 0.0
        self.last_imu_time = self.get_clock().now()
        self.last_control_time = self.get_clock().now()

        # Suscripciones
        self.create_subscription(Bool, '/apriltag_confirmado', self.confirmado_cb, 10)
        self.create_subscription(Int32, '/apriltag_id', self.id_cb, 10)
        self.create_subscription(Float32, '/apriltag_error_x', self.error_x_cb, 10)
        self.create_subscription(Float32, '/apriltag_tam_px', self.tam_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)

        # Publicador directo a ESP32-S3
        self.pwm_pub = self.create_publisher(Int32MultiArray, '/motors_pwm', 10)

        self.timer = self.create_timer(0.01, self.control_loop)
        self.get_logger().info(
            f'Tags válidos: {list(self.get_parameter("tags_inicio_validos").value)}')
        self.get_logger().info('Calibrando giroscopio 1 segundo (mantén el AGV quieto)...')

    # ---------------- Callbacks ----------------
    def confirmado_cb(self, msg):
        self.confirmado = msg.data

    def id_cb(self, msg):
        self.tag_id = msg.data
        self.last_vision_time = self.get_clock().now()
        # CAMBIO: avisa si ve un tag que no está en la lista (antes se ignoraba en silencio)
        validos = list(self.get_parameter('tags_inicio_validos').value)
        if msg.data >= 0 and msg.data not in validos and msg.data not in self.ids_ignorados:
            self.ids_ignorados.add(msg.data)
            self.get_logger().warn(
                f'Veo el tag ID {msg.data} pero NO está en tags_inicio_validos {validos}; se ignora.')

    def error_x_cb(self, msg):
        self.error_x_px = msg.data

    def tam_cb(self, msg):
        self.tam_px = msg.data

    def imu_cb(self, msg):
        now = self.get_clock().now()
        dt = (now - self.last_imu_time).nanoseconds * 1e-9
        self.last_imu_time = now
        if dt <= 0.0 or dt > 0.1:
            dt = 0.01

        gz_raw = -msg.angular_velocity.z * (180.0 / math.pi)

        if self.calibrando_bias:
            self.bias_samples.append(gz_raw)
            if len(self.bias_samples) >= 100:
                self.gyro_bias = sum(self.bias_samples) / len(self.bias_samples)
                self.calibrando_bias = False
                self.yaw = 0.0
                self.heading_obj = 0.0
                self.get_logger().info('Giroscopio calibrado. Buscando y centrando tag...')
            return

        gz = gz_raw - self.gyro_bias
        if abs(gz) > 0.15:
            self.yaw += gz * dt

    # ---------------- Utilidades ----------------
    def publish_pwm(self, pwmL, pwmR):
        msg = Int32MultiArray()
        msg.data = [int(pwmL), int(pwmR)]
        self.pwm_pub.publish(msg)

    def vision_vigente(self):
        """True si el último dato de visión es reciente."""
        if self.last_vision_time is None:
            return False
        timeout = self.get_parameter('timeout_vision_s').value
        edad = (self.get_clock().now() - self.last_vision_time).nanoseconds * 1e-9
        return edad <= timeout

    # ---------------- Control ----------------
    def control_loop(self):
        if self.calibrando_bias or self.mision_cumplida:
            self.publish_pwm(0, 0)
            return

        tags_validos = list(self.get_parameter('tags_inicio_validos').value)
        vision_ok = self.vision_vigente()

        # 1. Parada final al confirmar encuadre verde
        if vision_ok and self.confirmado and (self.tag_id in tags_validos):
            self.mision_cumplida = True
            self.tag_inicio_detectado = self.tag_id
            self.publish_pwm(0, 0)
            self.get_logger().info(
                f'======================================================\n'
                f'  CENTRADO Y CONFIRMADO! DETENIDO EN TAG {self.tag_inicio_detectado}\n'
                f'======================================================'
            )
            return

        now = self.get_clock().now()
        dt = (now - self.last_control_time).nanoseconds * 1e-9
        self.last_control_time = now
        if dt <= 0.0 or dt > 0.1:
            dt = 0.01

        pwm_recto = self.get_parameter('pwm_recto').value

        # 2. MODO SERVOING VISUAL: dirige el robot hacia el centro del tag
        # 2a. FASE FINAL: ya está a la distancia -> no avanza, gira sobre su eje hasta centrar
        if vision_ok and self.tag_id in tags_validos and \
                self.tam_px >= self.get_parameter('tamano_minimo_px').value:
            tol = self.get_parameter('tolerancia_centro_px').value
            sentido = self.get_parameter('sentido_vision').value
            err = sentido * self.error_x_px
            if abs(err) <= tol:
                # Centrado: quieto mientras apriltag_alineacion termina de confirmar
                self.publish_pwm(0, 0)
                return
            kp_g = self.get_parameter('kp_giro').value
            g_min = self.get_parameter('pwm_min_giro').value
            g_max = self.get_parameter('pwm_max_giro').value
            giro = min(max(abs(kp_g * err), g_min), g_max)
            giro = giro if err > 0 else -giro
            # err > 0 (tag a la derecha) -> rueda izquierda adelante, derecha atrás
            self.publish_pwm(giro, -giro)
            self.heading_obj = self.yaw
            self.integral_err = 0.0
            self.last_err = 0.0
            return

        # 2b. APROXIMACIÓN: avanza corrigiendo hacia el centro del tag
        if vision_ok and self.tag_id in tags_validos:
            kp_vis = self.get_parameter('kp_vision').value
            max_vis = self.get_parameter('trim_vision_max').value
            sentido = self.get_parameter('sentido_vision').value
            pwm_min = self.get_parameter('pwm_min_avance').value
            err_red = self.get_parameter('error_x_reduccion_px').value

            # CAMBIO: baja la velocidad de avance mientras más descentrado esté
            factor = max(0.0, 1.0 - abs(self.error_x_px) / err_red)
            avance = pwm_min + (pwm_recto - pwm_min) * factor

            trim_vis = int(max(min(sentido * kp_vis * self.error_x_px, max_vis), -max_vis))
            pwmL = int(avance + trim_vis)
            pwmR = int(avance - trim_vis)

            self.heading_obj = self.yaw
            self.integral_err = 0.0
            self.last_err = 0.0
            self.publish_pwm(pwmL, pwmR)
            return

        # 3. MODO BÚSQUEDA RECTA (IMU)
        kp = self.get_parameter('kp_yaw').value
        ki = self.get_parameter('ki_yaw').value
        kd = self.get_parameter('kd_yaw').value
        i_max = self.get_parameter('i_max').value

        err = self.yaw - self.heading_obj
        p_term = kp * err
        self.integral_err = max(min(self.integral_err + err * dt, i_max), -i_max)
        i_term = ki * self.integral_err
        d_term = kd * ((err - self.last_err) / dt)
        self.last_err = err

        trim = int(max(min(p_term + i_term + d_term, 30.0), -30.0))
        pwmL = int(pwm_recto - trim)
        pwmR = int(pwm_recto + trim)

        self.publish_pwm(pwmL, pwmR)


def main(args=None):
    rclpy.init(args=args)
    node = SalidaInicialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_pwm(0, 0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
