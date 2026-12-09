#!/usr/bin/env python3
"""Tablero web de la patrulla (http://<ip>:8080): servidor HTTP y puente con ROS, sin internet.

Rutas y qué manda cada una: colmi_tablero/README.md.
"""
import json
import math
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from colmi_patrulla.rutas import Grafo

ORDENES = ('iniciar', 'detener', 'base', 'descartar', 'tomar_control', 'devolver_control')   # las del coordinador
V_MAX, W_MAX = 0.25, 1.0      # tope del control manual (m/s, rad/s)
HOMBRE_MUERTO = 0.5           # s sin comandos de la página -> alto


class Tablero(Node):

    def __init__(self):
        super().__init__('tablero_web')
        p = self.declare_parameter
        self.robots = list(p('robots', ['robot1', 'robot2']).value)
        self.grafo = Grafo(p('rutas', '').value)
        # plano del mundo (muros, pisos, muebles) para dibujar el mapa como planta, si el yaml lo trae
        self.plano = None
        if self.grafo.g.get('plano'):
            with open(os.path.join(os.path.dirname(self.grafo.archivo), self.grafo.g['plano'])) as f:
                self.plano = json.load(f)
        self.puerto = p('puerto', 8080).value
        self.host = p('host', '0.0.0.0').value
        self.fps = p('fps_video', 10.0).value
        self.calidad = p('calidad_jpeg', 70).value
        self.dir_fotos = os.path.expanduser(p('dir_fotos', '~/.ros/colmi_tablero/fotos').value)
        self.dir_web = p('dir_web', os.path.join(get_package_share_directory('colmi_tablero'), 'web')).value

        self.lock = threading.Lock()
        self.cambio = threading.Condition(self.lock)
        self.estado_json = '{}'
        self.seleccionado = self.robots[0]    # el que se maneja: el del ultimo "tomar control"
        self.camara = self.robots[0]          # el del video: se elige con un clic o al tomar el control
        self.t_mando, self.mando_activo = 0.0, False
        self.fuente = 'debug'                 # imagen con detecciones; la cruda si el detector no publica
        self.sub_cam = None
        self.topico_cam = None
        self.ultimo_img = None
        self.t_img = 0.0
        self.jpeg, self.n_jpeg, self.t_jpeg = None, 0, 0.0
        self.clientes_video = 0

        self.pub_orden = self.create_publisher(String, '/tablero/orden', 10)
        self.pub_manual = {r: self.create_publisher(Twist, f'/{r}/cmd_vel_manual', 10) for r in self.robots}
        self.create_timer(0.1, self.vigilar_mando)
        self.create_subscription(String, '/tablero/estado', self.on_estado, 10)
        self.create_timer(1.0 / self.fps, self.codificar)
        self.create_timer(0.25, self.elegir_topico_camara)   # (de)suscribir SOLO desde el hilo de ROS
        self.elegir_topico_camara()
        self.mapa_json = json.dumps(self.mapa())

    # ------------------------------------------------------------------ ROS
    def on_estado(self, m):
        with self.cambio:
            self.estado_json = m.data
            self.cambio.notify_all()

    def elegir_topico_camara(self):
        r = self.camara
        debug = f'/{r}/vision/yolo_debug'
        topico = debug if self.fuente == 'debug' and self.count_publishers(debug) > 0 else f'/{r}/camera/image_raw'
        if topico == self.topico_cam:
            return
        if self.sub_cam is not None:
            self.destroy_subscription(self.sub_cam)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)   # BEST_EFFORT pierde cuadros de 900 KB
        self.sub_cam = self.create_subscription(Image, topico, self.on_img, qos)
        self.topico_cam = topico
        self.ultimo_img, self.t_img = None, 0.0     # todavia no hay imagen de esta camara
        self.get_logger().info(f'Video en vivo: {topico}')

    def on_img(self, m):
        self.ultimo_img = m
        self.t_img = time.monotonic()

    def codificar(self):
        """Comprime a JPEG el ultimo cuadro del robot, solo si alguien esta viendo el video."""
        m, self.ultimo_img = self.ultimo_img, None
        if m is None or self.clientes_video == 0:
            return
        try:
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(
                m.height, m.width, 3)
            if m.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(self.calidad)])
        except (ValueError, cv2.error):
            return
        if ok:
            with self.cambio:
                self.jpeg, self.n_jpeg, self.t_jpeg = buf.tobytes(), self.n_jpeg + 1, time.monotonic()
                self.cambio.notify_all()

    def estado(self):
        with self.lock:
            try:
                return json.loads(self.estado_json)
            except ValueError:
                return {}

    def orden(self, o):
        if o['tipo'] == 'tomar_control':
            for r in self.robots:                 # un solo robot a la vez: el otro vuelve a automatico
                if r != o['robot'] and (self.estado().get('robots') or {}).get(r, {}).get('manual'):
                    self.pub_orden.publish(String(data=json.dumps({'tipo': 'devolver_control', 'robot': r})))
            self.alto()
            self.seleccionado = self.camara = o['robot']      # el timer cambia la camara a la de este robot
        elif o['tipo'] == 'devolver_control' and o['robot'] == self.seleccionado:
            self.alto()
        self.pub_orden.publish(String(data=json.dumps(o)))

    # ------------------------------------------------------------------ mando manual
    def con_control(self):
        """El robot elegido, si el coordinador dice que esta en manual."""
        r = (self.estado().get('robots') or {}).get(self.seleccionado, {})
        return self.seleccionado if r.get('manual') else None

    def mando(self, v, w):
        r = self.con_control()
        if r is None:
            return False
        t = Twist()
        t.linear.x = max(-V_MAX, min(V_MAX, v))
        t.angular.z = max(-W_MAX, min(W_MAX, w))
        self.pub_manual[r].publish(t)
        self.t_mando, self.mando_activo = time.monotonic(), bool(v or w)
        return True

    def alto(self):
        self.pub_manual[self.seleccionado].publish(Twist())
        self.mando_activo = False

    def vigilar_mando(self):
        """Hombre muerto: si la pagina deja de mandar (se cerro o perdio la conexion), alto."""
        if self.mando_activo and time.monotonic() - self.t_mando > HOMBRE_MUERTO:
            self.alto()

    # ------------------------------------------------------------------ mapa estatico
    def mapa(self):
        g = self.grafo.g
        p = g['pasillo_principal']
        return {
            'robots': self.robots,
            'principal': {'x0': p['x_ini'], 'x1': p['x_fin'], 'y_eje': p['y_eje'], 'ancho': p['ancho_vehicular'],
                          'tramos': p['tramos']},
            'carriles': g['carriles'], 'cruces': g['cruces'], 'secundarios': g['secundarios'], 'base': g['base'],
            'lineas': g.get('lineas_guia', []), 'validez_s': g.get('validez_revision_s', 60),
            'plano': self.plano,
        }

    def info(self):
        return {'seleccionado': self.seleccionado, 'camara': self.camara, 'mando_activo': self.mando_activo,
                'fuente': self.fuente,
                'topico_video': self.topico_cam,
                'video_vivo': time.monotonic() - self.t_img < 2.0}


class Manejador(BaseHTTPRequestHandler):
    """Un metodo por ruta HTTP. `nodo` (el Tablero) lo pone crear_handler()."""
    protocol_version = 'HTTP/1.1'
    nodo = None

    def log_message(self, *a):
        pass

    def enviar(self, codigo, cuerpo, tipo='application/json'):
        if isinstance(cuerpo, str):
            cuerpo = cuerpo.encode()
        self.send_response(codigo)
        self.send_header('Content-Type', tipo)
        self.send_header('Content-Length', str(len(cuerpo)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(cuerpo)

    def no_existe(self):
        self.enviar(404, '{"error": "no existe"}')

    # ------------------------------------------------------------------ GET
    def do_GET(self):
        ruta = self.path.split('?', 1)[0]
        if ruta in ('/', '/index.html'):
            self.archivo_web('index.html')
        elif ruta in ('/tablero.js', '/tablero.css', '/comun.js'):
            self.archivo_web(ruta[1:])
        elif ruta == '/mapa':
            self.enviar(200, self.nodo.mapa_json)
        elif ruta == '/eventos':
            self.sse()
        elif ruta == '/video':
            self.video()
        elif ruta.startswith('/fotos/'):
            self.foto(ruta[len('/fotos/'):])
        else:
            self.no_existe()

    def archivo_web(self, nombre):
        tipos = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8',
                 '.css': 'text/css; charset=utf-8'}
        archivo = os.path.join(self.nodo.dir_web, nombre)
        if not os.path.isfile(archivo):         # falta compilar (colcon build)
            self.no_existe()
            return
        with open(archivo, 'rb') as f:
            self.enviar(200, f.read(), tipos[os.path.splitext(nombre)[1]])

    def foto(self, nombre):
        archivo = os.path.join(self.nodo.dir_fotos, nombre)
        if not re.fullmatch(r'[\w.-]+\.jpg', nombre) or not os.path.isfile(archivo):
            self.no_existe()
            return
        with open(archivo, 'rb') as f:
            self.enviar(200, f.read(), 'image/jpeg')

    def sse(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'keep-alive')
        self.end_headers()
        nodo, ultimo = self.nodo, None
        try:
            while rclpy.ok():
                with nodo.cambio:
                    nodo.cambio.wait(timeout=1.0)
                    estado = nodo.estado_json
                carga = f'{{"tablero": {estado}, "web": {json.dumps(nodo.info())}}}'
                if carga != ultimo:
                    self.wfile.write(f'data: {carga}\n\n'.encode())
                    self.wfile.flush()
                    ultimo = carga
                time.sleep(0.25)            # maximo 4 actualizaciones por segundo a cada navegador
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def video(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=cuadro')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        nodo = self.nodo
        nodo.clientes_video += 1
        visto = -1
        try:
            while rclpy.ok():
                with nodo.cambio:
                    nodo.cambio.wait_for(lambda: nodo.n_jpeg != visto, timeout=2.0)
                    jpeg, visto, t_jpeg = nodo.jpeg, nodo.n_jpeg, nodo.t_jpeg
                # solo se codifica mientras alguien ve el video: un cuadro guardado puede ser de hace minutos
                # (al abrir la pagina se veia una persona ya quitada). Nunca mandar uno viejo.
                if jpeg is None or time.monotonic() - t_jpeg > 1.0:
                    continue
                self.wfile.write(b'--cuadro\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                                 str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            nodo.clientes_video -= 1

    # ------------------------------------------------------------------ POST: los botones de la pagina
    def do_POST(self):
        try:
            n = int(self.headers.get('Content-Length', 0))
            datos = json.loads(self.rfile.read(n) or b'{}')
        except (ValueError, TypeError):
            self.enviar(400, '{"error": "JSON invalido"}')
            return
        if self.path == '/api/mando':
            self.api_mando(datos)
            return
        validar = {'/api/orden': self.api_orden, '/api/camara': self.api_camara}.get(self.path)
        if validar is None:
            self.no_existe()
            return
        error = validar(datos)
        if error:
            self.enviar(400, json.dumps({'error': error}))
        else:
            self.enviar(200, json.dumps(self.nodo.info()))

    def api_orden(self, datos):
        """Solo las ordenes que atiende el coordinador; lo demas se rechaza aqui en vez de perderse en silencio."""
        if not isinstance(datos, dict) or datos.get('tipo') not in ORDENES:
            return f'tipo debe ser uno de {", ".join(ORDENES)}'
        # el coordinador compara el id con un numero: "3" (texto) no descartaria nada
        if datos['tipo'] == 'descartar' and (not isinstance(datos.get('id'), int) or isinstance(datos['id'], bool)):
            return 'descartar necesita el id de la alerta como numero'
        if datos['tipo'] in ('tomar_control', 'devolver_control') and datos.get('robot') not in self.nodo.robots:
            return f'{datos["tipo"]} necesita robot: {", ".join(self.nodo.robots)}'
        self.nodo.orden(datos)

    def api_camara(self, datos):
        """De que robot es el video. No toma el control ni le manda nada al robot."""
        if not isinstance(datos, dict) or datos.get('robot') not in self.nodo.robots:
            return f'camara necesita robot: {", ".join(self.nodo.robots)}'
        self.nodo.camara = datos['robot']         # el timer cambia el topico

    def api_mando(self, datos):
        """Velocidad del teclado: solo llega al robot si su control esta tomado."""
        try:
            v, w = float(datos['v']), float(datos['w'])
            if not (math.isfinite(v) and math.isfinite(w)):
                raise ValueError
        except (KeyError, TypeError, ValueError):
            self.enviar(400, '{"error": "mando necesita v y w numericos"}')
            return
        if not self.nodo.mando(v, w):
            self.enviar(409, '{"error": "primero toma el control de un robot"}')
            return
        self.enviar(200, json.dumps(self.nodo.info()))


def crear_handler(nodo):
    """Clase manejadora del servidor HTTP con el nodo ya puesto."""
    return type('Manejador', (Manejador,), {'nodo': nodo})


def main(args=None):
    rclpy.init(args=args)
    nodo = Tablero()
    servidor = ThreadingHTTPServer((nodo.host, nodo.puerto), crear_handler(nodo))
    servidor.daemon_threads = True
    threading.Thread(target=servidor.serve_forever, daemon=True).start()
    nodo.get_logger().info(f'Tablero web en http://{nodo.host}:{nodo.puerto}  (robots {nodo.robots})')
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():                      # con Ctrl+C rclpy ya cerro el contexto: ahi frena el navegador
            for pub in nodo.pub_manual.values():
                pub.publish(Twist())
        servidor.shutdown()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
