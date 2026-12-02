#!/usr/bin/env python3
"""Detector de objetos con YOLO (ONNX): publica vision/objetos (JSON) y vision/yolo_debug.

Distancia por el pie, tipo movil/fijo y confirmación: colmi_vision/README.md.
"""
import json
import math
import os
import time

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from colmi_vision.clases import tipo as tipo_de
from colmi_vision.yolo_onnx import YoloOnnx


def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    return inter / float(aw * ah + bw * bh - inter + 1e-9)


class DetectorYolo(Node):

    def __init__(self):
        super().__init__('detector_yolo')
        p = self.declare_parameter
        modelo = p('modelo', '').value
        entorno = p('entorno', 'laboratorio').value or 'laboratorio'   # laboratorio (MVP) | coco (robot real)
        imgsz = p('imgsz', 320).value
        dir_modelos = os.path.join(get_package_share_directory('colmi_vision'), 'modelos')
        if not modelo:
            modelo = os.path.join(dir_modelos, 'yolo11n_coco_416.onnx' if entorno == 'coco'
                                  else f'yolo11n_{entorno}_v2_{imgsz}.onnx')
        self.conf_confirmar = p('conf_confirmar', 0.70).value
        self.px_pie = p('px_pie', 1.5).value                # error tipico (px) del borde inferior de la caja YOLO
        self.previos = []                                   # (clase, bbox) del cuadro anterior
        self.conf = p('conf', 0.40).value
        self.iou = p('iou', 0.45).value
        clases = [c.strip() for c in p('clases', '').value.split(',') if c.strip()]   # vacio = todas
        self.hz_max = p('hz_max', 10.0).value
        hilos = p('hilos', 2).value                                                    # hilos de onnxruntime
        self.altura_cam = p('altura_camara_m', 0.155).value                            # URDF: 0.03+0.033+0.092
        self.inclinacion = p('inclinacion_camara_rad', 0.0).value
        self.medio_ancho_camino = p('medio_ancho_camino', 0.25).value
        self.distancia_alerta = p('distancia_alerta', 1.0).value
        self.publicar_debug = p('publicar_debug', True).value
        self.camara_qos = p('camara_qos', 'auto').value
        cv2.setNumThreads(p('hilos_opencv', 1).value)       # por qué 1: colmi_vision/README.md (Rendimiento)

        if not os.path.isfile(modelo):
            raise FileNotFoundError(f'no existe el modelo {modelo} (entorno={entorno!r}, imgsz={imgsz}); '
                                    f'disponibles: {sorted(os.listdir(dir_modelos))}')
        self.yolo = YoloOnnx(modelo, hilos=hilos, motor=p('motor', 'auto').value)
        self.ids_clases = None
        if clases:
            desconocidas = [c for c in clases if c not in self.yolo.nombres]
            if desconocidas:
                self.get_logger().warn(f'Clases que el modelo no conoce (se ignoran): {desconocidas}')
            self.ids_clases = [self.yolo.nombres.index(c) for c in clases if c in self.yolo.nombres]

        # Intrinsecos de respaldo (C920 simulada 640x480, HFOV 1.229); se reemplazan con camera_info
        self.fx = self.fy = 320.0 / math.tan(1.229 / 2)
        self.cx, self.cy = 320.0, 240.0
        self.bridge = CvBridge()
        self.ultimo = None
        self.procesados = 0
        self.t_inferencia = 0.0
        self.t_reporte = time.monotonic()

        if self.camara_qos == 'auto':
            self.timer_qos = self.create_timer(0.5, self.elegir_qos)
        else:
            self.suscribir_imagen(self.camara_qos == 'reliable')
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.pub_obj = self.create_publisher(String, 'vision/objetos', 10)
        self.pub_debug = self.create_publisher(Image, 'vision/yolo_debug', 2)
        self.create_timer(1.0 / self.hz_max, self.procesar)
        self.get_logger().info(
            f'YOLO listo: {os.path.basename(modelo)} motor={self.yolo.motor} imgsz={self.yolo.imgsz} '
            f'clases={len(self.yolo.nombres)} hz_max={self.hz_max} hilos={hilos}')

    # ---------------------------------------------------------------- camara
    def elegir_qos(self):
        pubs = self.get_publishers_info_by_topic(self.resolve_topic_name('camera/image_raw'))
        if not pubs:
            return
        self.timer_qos.cancel()
        self.suscribir_imagen(all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in pubs))

    def suscribir_imagen(self, confiable):
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE if confiable else ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos)
        self.get_logger().info(f'Imagen con QoS {"RELIABLE" if confiable else "BEST_EFFORT"} (depth 1)')

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.fx, self.fy = float(msg.k[0]), float(msg.k[4])
            self.cx, self.cy = float(msg.k[2]), float(msg.k[5])

    def on_image(self, msg):
        self.ultimo = msg            # solo se guarda; se procesa en el timer

    # ------------------------------------------------------------- geometria
    def distancia_pie(self, v_pie, alto_img):
        """Distancia (m) al punto del piso que se ve en la fila v_pie. None si esta en/sobre el horizonte."""
        a = math.atan2(v_pie - self.cy, self.fy) + self.inclinacion
        return self.altura_cam / math.tan(a) if a > 0.003 else None

    # ------------------------------------------------------------------ loop
    def procesar(self):
        msg, self.ultimo = self.ultimo, None
        if msg is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        alto, ancho = bgr.shape[:2]
        t0 = time.perf_counter()
        crudas = self.yolo.inferir(bgr, conf=self.conf, iou=self.iou, clases=self.ids_clases)
        self.t_inferencia += time.perf_counter() - t0
        objetos = []
        actuales = []
        for nombre, conf, x, y, w, h in crudas:
            tipo = tipo_de(nombre)
            confirmada = conf >= self.conf_confirmar or any(
                c == nombre and iou(b, (x, y, w, h)) > 0.3 for c, b in self.previos)
            actuales.append((nombre, (x, y, w, h)))
            pie_visible = y + h < alto - 2
            d = self.distancia_pie(y + h if pie_visible else alto - 1, alto)
            u = x + w / 2.0
            lat = d * (self.cx - u) / self.fx if d is not None else None
            # en el camino: alguna parte de la caja dentro del ancho del robot (no solo el centro)
            if d is not None:
                lat_izq = d * (self.cx - x) / self.fx
                lat_der = d * (self.cx - (x + w)) / self.fx
                en_camino = lat_der < self.medio_ancho_camino and lat_izq > -self.medio_ancho_camino
            else:
                en_camino = False
            en_camino = en_camino and tipo == 'movil'          # racks/maquinas/mesas: los ven los TOF, no frenan aqui
            ancho_m = d * w / self.fx if d is not None else None
            # incertidumbre: d = h*fy/(v-cy) -> un error de `px_pie` pixeles en el borde inferior cambia d en
            # d^2 * px / (h*fy). A 9 m con 1.5 px son ~1.6 m (medido 2026-11-18: barril en x=11 reportado en 12.8)
            err_m = (d * d * self.px_pie / (self.altura_cam * self.fy)) if d is not None and pie_visible else None
            objetos.append({
                'clase': nombre, 'tipo': tipo, 'conf': round(conf, 2), 'confirmada': bool(confirmada),
                'bbox': [x, y, w, h],
                'distancia_m': round(d, 2) if d is not None else None,
                'lateral_m': round(lat, 2) if lat is not None else None,
                'ancho_m': round(ancho_m, 2) if ancho_m is not None else None,
                'dist_error_m': round(err_m, 2) if err_m is not None else None,
                'pie_visible': pie_visible, 'en_camino': bool(en_camino),
                'alerta': bool(confirmada and en_camino and d is not None and d < self.distancia_alerta),
            })
        self.previos = actuales
        self.pub_obj.publish(String(data=json.dumps(objetos)))
        if self.publicar_debug:
            out = self.bridge.cv2_to_imgmsg(self.dibujar(bgr, objetos), encoding='bgr8')
            out.header = msg.header
            self.pub_debug.publish(out)
        self.procesados += 1
        ahora = time.monotonic()
        if ahora - self.t_reporte >= 10.0:
            self.get_logger().info(
                f'{self.procesados / (ahora - self.t_reporte):.1f} cuadros/s, '
                f'inferencia {1000 * self.t_inferencia / max(1, self.procesados):.1f} ms/cuadro')
            self.procesados, self.t_inferencia, self.t_reporte = 0, 0.0, ahora

    def dibujar(self, bgr, objetos):
        for o in objetos:
            x, y, w, h = o['bbox']
            col = (0, 0, 255) if o['alerta'] else (0, 200, 255) if o['en_camino'] else (0, 220, 0)
            cv2.rectangle(bgr, (x, y), (x + w, y + h), col, 3 if o['alerta'] else 2)
            d = o['distancia_m']
            dist = '?' if d is None else (f'<{d:.1f}m' if not o['pie_visible'] else f'{d:.1f}m')
            texto = f"{o['clase']} {o['conf']:.2f} {dist}"
            ty = max(14, y - 5)
            cv2.putText(bgr, texto, (x, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
            cv2.putText(bgr, texto, (x, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        return bgr


def main(args=None):
    rclpy.init(args=args)
    nodo = DetectorYolo()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
