#!/usr/bin/env python3
"""
Odometría (encoders + IMU) y TF odom -> base_link para la localización con LiDAR (AMCL).

CAMBIOS respecto a la versión anterior:
  - ticks_por_metro calibrado (2340, antes 1985) y como parámetro.
  - La IMU (~10 Hz) se integra con el tiempo REAL entre lecturas (antes, si pasaban >0.1 s,
    usaba 0.01 s y se perdían grados) y con trapecio.
  - Deadband del giroscopio 0.03 °/s (antes 0.15).
  - Calibración del bias por tiempo (1 s), no por 100 muestras (a 10 Hz eran 10 s).
  - ÁNGULO CON LA CONVENCIÓN DE ROS (positivo = giro a la IZQUIERDA). La versión anterior lo tenía
    al revés (como navegacion_astar, que usa su propia convención) y el SLAM dibujaba el mapa en abanico.
  - Encoders SIN signo (cuentan siempre hacia arriba): el sentido de cada rueda se toma del PWM
    mandado en /motors_pwm. Antes, al girar en su lugar, sumaba avance falso (~30 cm por media vuelta).
    Si detecta que los encoders sí traen signo (algún tick negativo), usa los ticks tal cual.
Este nodo NO mueve el robot: solo publica /odom y el TF. navegacion_astar no lo usa.
"""
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTfNode(Node):
    def __init__(self):
        super().__init__('odom_tf_node')

        self.declare_parameter('ticks_por_metro', 2340.0)
        self.declare_parameter('deadband_gyro', 0.03)      # °/s
        self.declare_parameter('escala_gyro', 1.0)
        self.declare_parameter('tiempo_bias_s', 1.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publicar_tf', True)
        # +1 = convención ROS (giro a la izquierda = ángulo positivo). Si en la prueba de giro el /scan
        # gira al revés en Foxglove, cámbialo a -1.0.
        self.declare_parameter('signo_gyro', 1.0)
        # Encoders sin signo: usa el signo del PWM de cada rueda (auto: se apaga si llegan ticks negativos)
        self.declare_parameter('signo_por_pwm', True)
        self.sgnL = 1.0
        self.sgnR = 1.0
        self.enc_con_signo = False

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0          # rad
        self.bias = 0.0         # °/s
        self.muestras_imu = []
        self.t_inicio_bias = None
        self.imu_listo = False

        self.prevL = None
        self.prevR = None
        self.t_imu_prev = None
        self.gz_prev = 0.0      # °/s ya corregido
        self.t_odom = self.get_clock().now()
        self.vx = 0.0
        self.wz = 0.0

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.create_subscription(Int32MultiArray, '/wheel_ticks', self.ticks_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_subscription(Int32MultiArray, '/motors_pwm', self.pwm_cb, 10)
        self.create_timer(0.02, self.publicar_odom_tf)  # 50 Hz

        self.get_logger().info('Calibrando IMU 1 s para la odometría (no muevas el AGV)...')

    def imu_cb(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        gz_deg = float(self.get_parameter('signo_gyro').value) * msg.angular_velocity.z * (180.0 / math.pi)

        if not self.imu_listo:
            if self.t_inicio_bias is None:
                self.t_inicio_bias = now
            self.muestras_imu.append(gz_deg)
            if now - self.t_inicio_bias >= float(self.get_parameter('tiempo_bias_s').value) \
                    and len(self.muestras_imu) >= 5:
                self.bias = sum(self.muestras_imu) / len(self.muestras_imu)
                self.yaw = 0.0
                self.t_imu_prev = now
                self.imu_listo = True
                self.get_logger().info('Odometría y TF (odom -> base_link) activos!')
            return

        dt = now - self.t_imu_prev
        self.t_imu_prev = now
        if dt <= 0.0:
            return
        dt = min(dt, 1.5)

        gz = (gz_deg - self.bias) * float(self.get_parameter('escala_gyro').value)
        if abs(gz) <= float(self.get_parameter('deadband_gyro').value):
            gz = 0.0
        self.yaw += math.radians(0.5 * (gz + self.gz_prev)) * dt
        self.gz_prev = gz
        self.wz = math.radians(gz)
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

    def pwm_cb(self, msg):
        # Guarda el sentido de cada rueda; con PWM 0 conserva el último (sigue rodando por inercia)
        if len(msg.data) >= 2:
            if msg.data[0] != 0:
                self.sgnL = 1.0 if msg.data[0] > 0 else -1.0
            if msg.data[1] != 0:
                self.sgnR = 1.0 if msg.data[1] > 0 else -1.0

    def ticks_cb(self, msg):
        if len(msg.data) < 2 or not self.imu_listo:
            return
        now = self.get_clock().now()
        dt = (now - self.t_odom).nanoseconds * 1e-9
        self.t_odom = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.1

        tL, tR = msg.data[0], msg.data[1]
        if self.prevL is None:
            self.prevL, self.prevR = tL, tR
            return
        dL, dR = tL - self.prevL, tR - self.prevR
        self.prevL, self.prevR = tL, tR
        if abs(dL) > 3000 or abs(dR) > 3000:
            return   # salto raro (se reinició el ESP32): solo toma nueva referencia
        if (dL < 0 or dR < 0) and not self.enc_con_signo:
            self.enc_con_signo = True
            self.get_logger().info('Los encoders traen signo: uso los ticks tal cual.')
        if bool(self.get_parameter('signo_por_pwm').value) and not self.enc_con_signo:
            dL = abs(dL) * self.sgnL
            dR = abs(dR) * self.sgnR
        d_ticks = (dL + dR) / 2.0

        ds = d_ticks / float(self.get_parameter('ticks_por_metro').value)
        self.vx = ds / dt
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

    def publicar_odom_tf(self):
        if not self.imu_listo:
            return
        now = self.get_clock().now().to_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)
        odom_f = self.get_parameter('odom_frame').value
        base_f = self.get_parameter('base_frame').value

        if bool(self.get_parameter('publicar_tf').value):
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = odom_f
            t.child_frame_id = base_f
            t.transform.translation.x = float(self.x)
            t.transform.translation.y = float(self.y)
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = odom_f
        odom.child_frame_id = base_f
        odom.pose.pose.position.x = float(self.x)
        odom.pose.pose.position.y = float(self.y)
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(self.vx)
        odom.twist.twist.angular.z = float(self.wz)
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
