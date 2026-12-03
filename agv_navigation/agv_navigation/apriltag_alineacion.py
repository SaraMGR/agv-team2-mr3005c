#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Bool, Int32, Float32
from cv_bridge import CvBridge
import cv2
import numpy as np

class AprilTagAlineacionNode(Node):
    def __init__(self):
        super().__init__('apriltag_alineacion_node')

        # Parámetros ajustables en tiempo real
        self.declare_parameter('tamano_marco_px', 180)
        self.declare_parameter('tamano_minimo_px', 95)      # Tamaño mínimo para confirmar llegada
        self.declare_parameter('tolerancia_centro_px', 12)  # CAMBIO: antes 45, demasiado holgado
        self.declare_parameter('frames_confirmacion', 5)    # CAMBIO: frames seguidos para confirmar

        # Suscripción a la cámara Logitech C920
        self.create_subscription(Image, '/image_raw', self.image_cb, 10)

        # Publicadores de estado, error de centrado e imagen anotada
        self.confirmado_pub = self.create_publisher(Bool, '/apriltag_confirmado', 10)
        self.id_pub = self.create_publisher(Int32, '/apriltag_id', 10)
        self.error_x_pub = self.create_publisher(Float32, '/apriltag_error_x', 10)
        # CAMBIO: publica el tamaño del tag para que el control sepa cuándo ya llegó a la distancia
        self.tam_pub = self.create_publisher(Float32, '/apriltag_tam_px', 10)
        self.frames_ok = 0
        self.debug_img_pub = self.create_publisher(CompressedImage, '/apriltag_debug/compressed', 10)

        self.bridge = CvBridge()
        # CAMBIO: compatible con OpenCV < 4.7 y >= 4.7
        if hasattr(cv2.aruco, 'getPredefinedDictionary'):
            self.diccionario = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        else:
            self.diccionario = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.parametros = cv2.aruco.DetectorParameters_create()
        else:
            self.parametros = cv2.aruco.DetectorParameters()

        self.get_logger().info('Nodo de alineación AprilTag con control de centrado iniciado.')

    def image_cb(self, msg):
        marco_px = self.get_parameter('tamano_marco_px').value
        tam_min = self.get_parameter('tamano_minimo_px').value
        tol_centro = self.get_parameter('tolerancia_centro_px').value
        frames_conf = self.get_parameter('frames_confirmacion').value

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        alto, ancho, _ = frame.shape
        cx_img, cy_img = ancho // 2, alto // 2

        mitad = marco_px // 2
        x1, y1 = cx_img - mitad, cy_img - mitad
        x2, y2 = cx_img + mitad, cy_img + mitad

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.diccionario, parameters=self.parametros)

        confirmado = False
        tag_id_detectado = -1
        error_x_px = 0.0
        tam_tag_px = 0.0
        estado_texto = "ESPERANDO APRILTAG..."

        if ids is not None and len(ids) > 0:
            tag_id_detectado = int(ids[0][0])
            esquinas = corners[0][0].astype(int)

            cx_tag = int(np.mean(esquinas[:, 0]))
            cy_tag = int(np.mean(esquinas[:, 1]))

            ancho_sup = np.linalg.norm(esquinas[1] - esquinas[0])
            ancho_inf = np.linalg.norm(esquinas[2] - esquinas[3])
            tam_tag_px = (ancho_sup + ancho_inf) / 2.0

            cv2.polylines(frame, [esquinas], True, (255, 200, 0), 2)
            cv2.circle(frame, (cx_tag, cy_tag), 5, (255, 200, 0), -1)

            # Error con signo: + = tag a la derecha de la cruz, - = tag a la izquierda
            error_x_px = float(cx_tag - cx_img)

            # Línea visual del error entre la cruz y el centro del tag
            cv2.line(frame, (cx_img, cy_img), (cx_tag, cy_tag), (0, 255, 255), 2)

            # CAMBIO: solo se exige centrado horizontal; el AGV no puede corregir el error vertical
            # (depende de la altura de la cámara vs. la del tag)
            centrado = abs(error_x_px) <= tol_centro
            distancia_ok = (tam_tag_px >= tam_min)

            # CAMBIO: exige varios frames seguidos centrado y a distancia (evita confirmar de paso)
            if centrado and distancia_ok:
                self.frames_ok += 1
            else:
                self.frames_ok = 0

            if self.frames_ok >= frames_conf:
                confirmado = True
                estado_texto = f"CONFIRMADO! ID: {tag_id_detectado} ({int(tam_tag_px)}px)"
            elif centrado and distancia_ok:
                estado_texto = f"VERIFICANDO {self.frames_ok}/{frames_conf}"
            else:
                if not centrado:
                    estado_texto = f"CENTRANDO ID:{tag_id_detectado} (errX:{int(error_x_px)}px)"
                else:
                    estado_texto = f"ACERCAR TAG ({int(tam_tag_px)}/{tam_min}px)"
        else:
            self.frames_ok = 0

        color_marco = (0, 255, 0) if confirmado else (0, 0, 255)
        grosor = 4 if confirmado else 2

        cv2.rectangle(frame, (x1, y1), (x2, y2), color_marco, grosor)
        cv2.line(frame, (cx_img - 15, cy_img), (cx_img + 15, cy_img), color_marco, 2)
        cv2.line(frame, (cx_img, cy_img - 15), (cx_img, cy_img + 15), color_marco, 2)
        cv2.putText(frame, estado_texto, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color_marco, 2)

        bool_msg = Bool()
        bool_msg.data = confirmado
        self.confirmado_pub.publish(bool_msg)

        id_msg = Int32()
        id_msg.data = tag_id_detectado
        self.id_pub.publish(id_msg)

        err_msg = Float32()
        err_msg.data = error_x_px
        self.error_x_pub.publish(err_msg)

        tam_msg = Float32()
        tam_msg.data = float(tam_tag_px)
        self.tam_pub.publish(tam_msg)

        comp_msg = CompressedImage()
        comp_msg.header = msg.header
        comp_msg.format = "jpeg"
        comp_msg.data = np.array(cv2.imencode('.jpg', frame)[1]).tobytes()
        self.debug_img_pub.publish(comp_msg)

def main(args=None):
    rclpy.init(args=args)
    node = AprilTagAlineacionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
