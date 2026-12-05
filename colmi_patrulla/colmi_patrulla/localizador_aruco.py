#!/usr/bin/env python3
"""Localizador con ArUco y línea guía (en el namespace del robot): publica la TF world -> <robot>/odom.

Cómo y por qué (solo posición con el yaw de la odometría): colmi_patrulla/README.md ("Por qué así").
"""
import json
import math

import cv2
import numpy as np
import rclpy
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from colmi_patrulla.lineas import linea_cercana, medir_linea
from colmi_patrulla.rutas import Grafo


def matriz(x, y, z, R):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = (x, y, z)
    return T


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def de_tf(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    tr = t.transform.translation
    return matriz(tr.x, tr.y, tr.z, R)


def plano(T):
    """(x, y, yaw) de una matriz 4x4."""
    return T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])


def esquinas_en_mundo(arucos, lado):
    """Esquinas de cada marcador en el MUNDO, en el orden de OpenCV (sup-izq, sup-der, inf-der, inf-izq vistas de
    frente). La cara mira hacia +X del modelo girado yaw; su "derecha" vista de frente es +Y del modelo."""
    h = lado / 2
    esquinas = {}
    for i, a in arucos.items():
        yw = float(a['yaw'])
        c = np.array([float(a['x']), float(a['y']), float(a['z'])]) + 0.006 * np.array([math.cos(yw), math.sin(yw), 0])
        der, arr = np.array([-math.sin(yw), math.cos(yw), 0.0]), np.array([0.0, 0.0, 1.0])
        esquinas[i] = np.array([c - h * der + h * arr, c + h * der + h * arr,
                                c + h * der - h * arr, c - h * der - h * arr])
    return esquinas


def detector_aruco():
    """Función imagen_gris -> (esquinas, ids, rechazados) con el diccionario 4x4_50 (OpenCV nuevo o viejo)."""
    dic = cv2.aruco.DICT_4X4_50
    nuevo = hasattr(cv2.aruco, 'ArucoDetector')
    prm = cv2.aruco.DetectorParameters() if nuevo else cv2.aruco.DetectorParameters_create()
    prm.minMarkerDistanceRate = 0.02
    prm.adaptiveThreshConstant = 4
    prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if nuevo:
        detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(dic), prm)
        return detector.detectMarkers
    d = cv2.aruco.Dictionary_get(dic)
    return lambda g: cv2.aruco.detectMarkers(g, d, parameters=prm)


class Localizador(Node):

    def __init__(self):
        super().__init__('localizador_aruco')
        p = self.declare_parameter
        ns = self.get_namespace().strip('/')
        self.robot = p('robot', ns or '').value
        pre = f'{self.robot}/' if self.robot else ''
        self.marco_odom, self.marco_base = pre + 'odom', pre + 'base_footprint'
        self.marco_cam = pre + 'camera_lens_link'
        self.grafo = Grafo(p('rutas', '').value)
        self.x, self.y, self.yaw = p('x', 0.0).value, p('y', 0.0).value, p('yaw', 0.0).value
        self.alfa = p('alfa', 0.3).value
        self.dist_max = p('distancia_max_m', 4.0).value
        self.rms_max = p('rms_max_px', 1.5).value
        self.salto_max = p('salto_max_m', 2.0).value
        self.hz = p('hz_max', 5.0).value
        self.alfa_linea = p('alfa_linea', 0.3).value
        self.usar_lineas = p('usar_lineas', True).value
        self.n_lineas = 0
        cv2.setNumThreads(1)

        self.esquinas_w = esquinas_en_mundo(self.grafo.arucos, self.grafo.aruco_lado)
        self.detectar = detector_aruco()

        self.K = np.array([[320 / math.tan(1.229 / 2), 0, 320], [0, 320 / math.tan(1.229 / 2), 240], [0, 0, 1]])
        self.dist = np.zeros(5)
        self.bridge = CvBridge()
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.tf_pub = tf2_ros.TransformBroadcaster(self)
        self.pub_estado = self.create_publisher(String, 'localizacion/estado', 10)
        self.ultimo = None
        self.n_correcciones = 0
        self.ultima = {}
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', lambda m: setattr(self, 'ultimo', m),
                                 QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                            reliability=ReliabilityPolicy.BEST_EFFORT
                                            if p('camara_best_effort', False).value else ReliabilityPolicy.RELIABLE))
        self.create_timer(1.0 / self.hz, self.procesar)
        self.create_timer(0.05, self.publicar_tf)
        self.get_logger().info(f'Localizador ArUco ({self.robot or "sin ns"}): {len(self.esquinas_w)} marcadores '
                               'conocidos, '
                               f'pose inicial ({self.x:.2f}, {self.y:.2f}, {self.yaw:.2f})')

    def on_info(self, m):
        if m.k[0] > 0:
            self.K = np.array(m.k, float).reshape(3, 3)

    def publicar_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'world', self.marco_odom
        t.transform.translation.x, t.transform.translation.y = float(self.x), float(self.y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.tf_pub.sendTransform(t)

    def proyectar(self, esq, x, y, yaw, cam):
        """Pixeles de las esquinas `esq` (mundo) vistas por la camara del robot en (x, y, yaw).
        cam = (adelante, izquierda, alto) de la lente respecto a base_footprint; camara horizontal."""
        c, s = math.cos(yaw), math.sin(yaw)
        o = np.array([x + c * cam[0] - s * cam[1], y + s * cam[0] + c * cam[1], cam[2]])
        d = esq - o
        fwd, izq = d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c
        px = np.column_stack([self.K[0, 2] - self.K[0, 0] * izq / fwd, self.K[1, 2] - self.K[1, 1] * d[:, 2] / fwd])
        return px, fwd

    def estimar_xy(self, obs, esq, x0, y0, yaw, cam):
        """Gauss-Newton sobre (x, y) con yaw fijo. Devuelve (x, y, rms_px) o None."""
        q = np.array([x0, y0], float)
        for _ in range(25):
            p, fwd = self.proyectar(esq, q[0], q[1], yaw, cam)
            if (fwd <= 0.1).any():
                return None
            r = (p - obs).ravel()
            J = np.zeros((8, 2))
            for k in range(2):
                dq = np.zeros(2)
                dq[k] = 1e-4
                J[:, k] = ((self.proyectar(esq, *(q + dq), yaw, cam)[0] - obs).ravel() - r) / 1e-4
            paso = np.linalg.lstsq(J, -r, rcond=None)[0]
            q += np.clip(paso, -0.5, 0.5)
            if np.abs(paso).max() < 1e-5:
                break
        p, _ = self.proyectar(esq, q[0], q[1], yaw, cam)
        return q[0], q[1], float(np.sqrt(((p - obs) ** 2).mean()))

    def corregir_con_linea(self, bgr, T_odom_base, cam):
        T_w_odom = matriz(self.x, self.y, 0.0, rot_z(self.yaw))
        bx, by, byaw = plano(T_w_odom @ T_odom_base)
        c = linea_cercana(self.grafo.lineas, bx, by, byaw)
        if c is None:
            return
        L, theta, a_esp, b_esp, n, p0 = c
        r = medir_linea(bgr, L['color'], self.K, h_cam=cam[2], x_cam=cam[0], a_esperada=a_esp, b_esperada=b_esp)
        if r is None:
            return
        a, b, _ = r
        # rumbo real: la linea va a atan(b) del frente del robot -> yaw_real = theta - atan(b)
        dyaw = math.atan2(math.sin(theta - math.atan(b) - byaw), math.cos(theta - math.atan(b) - byaw))
        if abs(dyaw) > math.radians(10):
            return                                                   # medicion rara: mejor no tocar
        # 1) yaw: girar world->odom un poco ALREDEDOR del robot (asi su posicion estimada no salta)
        g = self.alfa_linea * dyaw
        cg, sg = math.cos(g), math.sin(g)
        tx, ty = self.x - bx, self.y - by
        self.x, self.y = bx + cg * tx - sg * ty, by + sg * tx + cg * ty
        self.yaw += g
        # 2) lateral: distancia firmada real a la linea = -a*cos(atan b); la creida = (p - p0) . n
        s_real = -a * math.cos(math.atan(b))
        s_cree = float(np.dot(np.array([bx, by]) - p0, n))
        ds = self.alfa_linea * (s_real - s_cree)
        self.x += ds * n[0]
        self.y += ds * n[1]
        self.n_lineas += 1
        if self.n_lineas % 25 == 1:
            self.pub_estado.publish(String(data=json.dumps(
                {'linea': L['color'], 'dyaw_deg': round(math.degrees(dyaw), 2), 'dlat_m': round(s_real - s_cree, 3),
                 'n_lineas': self.n_lineas})))

    def procesar(self):
        msg, self.ultimo = self.ultimo, None
        if msg is None:
            return
        try:
            T_odom_base = de_tf(self.buf.lookup_transform(self.marco_odom, self.marco_base, Time()))
            T_base_link = de_tf(self.buf.lookup_transform(self.marco_base, self.marco_cam, Time()))
        except tf2_ros.TransformException:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        cam = tuple(T_base_link[:3, 3])
        if self.usar_lineas:
            self.corregir_con_linea(bgr, T_odom_base, cam)
        gris = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        esquinas, ids, _ = self.detectar(gris)
        if ids is None:
            return
        # pose actual del robot en el mundo (semilla) = world->odom (estimado) * odom->base (odometria)
        T_w_odom = matriz(self.x, self.y, 0.0, rot_z(self.yaw))
        bx, by, byaw = plano(T_w_odom @ T_odom_base)
        medidas = []
        for c, i in zip(esquinas, ids.ravel()):
            i = int(i)
            if i not in self.esquinas_w:
                continue
            esq = self.esquinas_w[i]
            dist = float(np.linalg.norm(esq.mean(axis=0)[:2] - np.array([bx, by])))
            if dist > self.dist_max:
                continue
            r = self.estimar_xy(c[0].astype(float), esq, bx, by, byaw, cam)
            if r is None or r[2] > self.rms_max:
                continue
            medidas.append((dist, i, r[0], r[1], r[2]))
        if not medidas:
            return
        dist, i, mx, my, rms = min(medidas)                          # el marcador mas cercano (mas preciso)
        # medicion de world->odom: la traslacion que lleva la base de odometria a (mx, my), con el yaw actual
        ox, oy = T_odom_base[0, 3], T_odom_base[1, 3]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        tx, ty = mx - (c * ox - s * oy), my - (s * ox + c * oy)
        salto = math.hypot(tx - self.x, ty - self.y)
        if salto > self.salto_max:
            self.get_logger().warn(f'ArUco {i}: correccion de {salto:.2f} m descartada (> {self.salto_max} m)')
            return
        self.x += self.alfa * (tx - self.x)
        self.y += self.alfa * (ty - self.y)
        self.n_correcciones += 1
        self.ultima = {'id': i, 'distancia_m': round(dist, 2), 'salto_m': round(salto, 3), 'rms_px': round(rms, 2),
                       'n': self.n_correcciones,
                       'odom_en_world': [round(self.x, 3), round(self.y, 3), round(self.yaw, 4)]}
        self.pub_estado.publish(String(data=json.dumps(self.ultima)))


def main(args=None):
    rclpy.init(args=args)
    n = Localizador()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
