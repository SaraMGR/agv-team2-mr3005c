#!/usr/bin/env python3
"""
CÁMARA EN EL NAVEGADOR (3-dic)

Toma la imagen de la alineación que ya publica apriltag_alineacion
(/apriltag_debug/compressed: recuadro del tag, centro y estado dibujados) y la sirve
como video MJPEG por HTTP, para verla en el dashboard o en cualquier navegador:

  http://<IP de la Rubik Pi>:8081/stream.mjpg     video
  http://<IP de la Rubik Pi>:8081/snapshot.jpg    última foto
  http://<IP de la Rubik Pi>:8081/                página simple de prueba

Uso:  ros2 run agv_navigation camara_web
      ros2 run agv_navigation camara_web --ros-args -p puerto:=8081 -p fps_max:=10.0

La laptop tiene que estar en la misma red que el AGV (la misma con la que entras por MobaXterm).
"""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class CamaraWeb(Node):
    def __init__(self):
        super().__init__('camara_web')
        self.declare_parameter('topico', '/apriltag_debug/compressed')
        self.declare_parameter('puerto', 8081)
        self.declare_parameter('fps_max', 10.0)
        self.frame = None
        self.t_frame = 0.0
        self.cond = threading.Condition()
        topico = str(self.get_parameter('topico').value)
        self.create_subscription(CompressedImage, topico, self.img_cb, qos_profile_sensor_data)
        puerto = int(self.get_parameter('puerto').value)
        nodo = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def cabeceras(self, tipo):
                self.send_response(200)
                self.send_header('Content-Type', tipo)
                self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
                self.send_header('Access-Control-Allow-Origin', '*')
                self.end_headers()

            def do_GET(self):
                ruta = self.path.split('?')[0]
                if ruta in ('/stream.mjpg', '/stream'):
                    self.cabeceras('multipart/x-mixed-replace; boundary=frame')
                    periodo = 1.0 / max(1.0, float(nodo.get_parameter('fps_max').value))
                    ultimo = None
                    try:
                        while rclpy.ok():
                            with nodo.cond:
                                nodo.cond.wait(timeout=1.0)
                                f = nodo.frame
                            if f is None or f is ultimo:
                                continue
                            ultimo = f
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(f)).encode() + b'\r\n\r\n' + f + b'\r\n')
                            time.sleep(periodo)
                    except (BrokenPipeError, ConnectionResetError):
                        return
                elif ruta in ('/snapshot.jpg', '/snapshot'):
                    f = nodo.frame
                    if f is None:
                        self.send_error(503, 'Sin imagen todavia')
                        return
                    self.cabeceras('image/jpeg')
                    self.wfile.write(f)
                elif ruta == '/':
                    self.cabeceras('text/html; charset=utf-8')
                    self.wfile.write(b'<html><body style="margin:0;background:#111;display:grid;place-items:center;height:100vh">'
                                     b'<img src="/stream.mjpg" style="max-width:100%;max-height:100vh"></body></html>')
                else:
                    self.send_error(404)

        self.srv = ThreadingHTTPServer(('0.0.0.0', puerto), Handler)
        self.srv.daemon_threads = True
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.get_logger().info(f'Cámara web en http://<IP del AGV>:{puerto}/stream.mjpg  (fuente {topico})')

    def img_cb(self, msg):
        with self.cond:
            self.frame = bytes(msg.data)
            self.t_frame = time.time()
            self.cond.notify_all()


def main(args=None):
    rclpy.init(args=args)
    n = CamaraWeb()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.srv.shutdown()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
