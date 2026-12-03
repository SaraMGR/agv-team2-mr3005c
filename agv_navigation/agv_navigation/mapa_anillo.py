#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
import numpy as np

class MapaAnilloNode(Node):
    def __init__(self):
        super().__init__('mapa_anillo_node')
        # CAMBIO: TRANSIENT_LOCAL ("latched"). AMCL solo acepta el mapa así; los demás nodos lo siguen recibiendo igual.
        qos_mapa = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(OccupancyGrid, '/map', qos_mapa)

        # Túnel virtual alrededor del RFID (paredes que NO existen en el lab).
        # Solo sirve si algún día la meta del A* es el RFID y se quiere forzar la entrada por +X.
        self.declare_parameter('usar_tunel_rfid', False)
        # CAMBIO: borde derecho del recinto (antes fijo en 5.00). Más espacio en el pasillo derecho.
        self.declare_parameter('recinto_max_x', 5.00)
        # CAMBIO: borde superior del recinto (pasillo de arriba). Antes fijo en 5.30.
        self.declare_parameter('recinto_max_y', 5.30)
        # CAMBIO: esquina superior derecha más cerrada (ahí los IDs 3 y 4 se pasaban).
        # Todo X >= x_min con Y >= y_min queda ocupado. No toca el pasillo por donde sube el ID 1 (Y < 4.0).
        self.declare_parameter('cerrar_esquina_der', False)   # CAMBIO: desactivado (estorbaba las rutas desde el ID 2)
        self.declare_parameter('esquina_der_x_min', 4.70)
        self.declare_parameter('esquina_der_y_min', 4.00)   # Pared real del lab (5.20 hacía creer que había más espacio)

        # Origen desplazado para abarcar las 4 salidas exteriores
        self.resolucion = 0.05
        self.origin_x = -2.00
        self.origin_y = -2.50
        self.max_x = 5.50
        self.max_y = 7.00

        self.width = int(round((self.max_x - self.origin_x) / self.resolucion))   # 150 celdas
        self.height = int(round((self.max_y - self.origin_y) / self.resolucion))  # 190 celdas

        self.grid_msg = self.construir_occupancy_grid()
        self.create_timer(1.0, self.publicar_mapa)
        self.get_logger().info(
            f'Mapa ampliado con túnel RFID publicado ({self.width}x{self.height} celdas, '
            f'origen=({self.origin_x}, {self.origin_y})).'
        )

    def x_a_col(self, x):
        c = int(round((x - self.origin_x) / self.resolucion))
        return max(0, min(self.width, c))

    def y_a_fila(self, y):
        r = int(round((y - self.origin_y) / self.resolucion))
        return max(0, min(self.height, r))

    def construir_occupancy_grid(self):
        # Todo el exterior empieza ocupado (100) y vamos tallando las áreas transitables (0)
        matriz = np.full((self.height, self.width), 100, dtype=np.int8)

        # 1. Área total del recinto principal: X = [0.00, recinto_max_x], Y = [0.00, recinto_max_y]
        max_x = float(self.get_parameter('recinto_max_x').value)
        max_y = float(self.get_parameter('recinto_max_y').value)
        matriz[self.y_a_fila(0.00):self.y_a_fila(max_y) + 1,
               self.x_a_col(0.00):self.x_a_col(max_x) + 1] = 0

        # 2. Isla central (obstáculo): X = [0.50, 4.50], Y = [0.50, 4.80]
        matriz[self.y_a_fila(0.50):self.y_a_fila(4.80) + 1,
               self.x_a_col(0.50):self.x_a_col(4.50) + 1] = 100

        # 3. Bahía libre de 120x120 cm en esquina superior derecha conectada a pasillos:
        #    desde (3.30, 3.60) hasta (4.75, 5.05)
        matriz[self.y_a_fila(3.60):self.y_a_fila(5.05) + 1,
               self.x_a_col(3.30):self.x_a_col(4.75) + 1] = 0

        # 3b. Túnel / embudo virtual alrededor del RFID (3.90, 3.90) para forzar entrada frontal (180°):
        #     Corredor interno libre: X = [3.85, 4.25], Y = [3.70, 4.10] (abierto solo hacia +X)
        #     Pared trasera (izquierda del RFID): X = [3.70, 3.80], Y = [3.55, 4.25]
        #     CAMBIO: desactivado por defecto (en el lab la bahía está libre)
        if self.get_parameter('usar_tunel_rfid').value:
            matriz[self.y_a_fila(3.55):self.y_a_fila(4.25) + 1,
                   self.x_a_col(3.70):self.x_a_col(3.80) + 1] = 100
            #     Pared superior del túnel: X = [3.70, 4.25], Y = [4.15, 4.25]
            matriz[self.y_a_fila(4.15):self.y_a_fila(4.25) + 1,
                   self.x_a_col(3.70):self.x_a_col(4.25) + 1] = 100
            #     Pared inferior del túnel: X = [3.70, 4.25], Y = [3.55, 3.65]
            matriz[self.y_a_fila(3.55):self.y_a_fila(3.65) + 1,
                   self.x_a_col(3.70):self.x_a_col(4.25) + 1] = 100

        # 3c. CAMBIO: cerrar la esquina superior derecha
        if self.get_parameter('cerrar_esquina_der').value:
            ex = float(self.get_parameter('esquina_der_x_min').value)
            ey = float(self.get_parameter('esquina_der_y_min').value)
            matriz[self.y_a_fila(ey):self.y_a_fila(max_y) + 1,
                   self.x_a_col(ex):self.x_a_col(max_x) + 1] = 100

        # 4. Corredor Salida 1 -> (4.50, -2.00) (ancho 0.50 m: X = [4.25, 4.75], Y = [-2.20, 0.25])
        matriz[self.y_a_fila(-2.20):self.y_a_fila(0.25) + 1,
               self.x_a_col(4.25):self.x_a_col(4.75) + 1] = 0

        # 5. Corredor Salida 2 -> (4.35, 5.65) (ancho 0.50 m: X = [4.10, 4.60], Y = [5.05, 5.85])
        matriz[self.y_a_fila(5.05):self.y_a_fila(5.85) + 1,
               self.x_a_col(4.10):self.x_a_col(4.60) + 1] = 0

        # 6. Corredor Salida 3 -> (0.70, 6.60) (ancho 0.50 m: X = [0.45, 0.95], Y = [5.05, 6.80])
        matriz[self.y_a_fila(5.05):self.y_a_fila(6.80) + 1,
               self.x_a_col(0.45):self.x_a_col(0.95) + 1] = 0

        # 7. Corredor Salida 4 -> (-1.60, 2.50) (ancho 0.50 m: X = [-1.80, 0.25], Y = [2.25, 2.75])
        matriz[self.y_a_fila(2.25):self.y_a_fila(2.75) + 1,
               self.x_a_col(-1.80):self.x_a_col(0.25) + 1] = 0

        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = self.resolucion
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = matriz.flatten().tolist()
        return msg

    def publicar_mapa(self):
        self.grid_msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.grid_msg)

def main(args=None):
    rclpy.init(args=args)
    node = MapaAnilloNode()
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
