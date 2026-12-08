#!/usr/bin/env python3
"""Recorre un tramo corto, registra objetos confirmados y frena con el TOF frontal."""
import json
import math
import os
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Range
from std_msgs.msg import String

from colmi_demo.logica import DistanciaRecorrida, RegistroDemo, objeto_registrable, tof_valido


class DemoSalon(Node):
    def __init__(self):
        super().__init__('demo_salon')
        p = self.declare_parameter
        self.meta = p('distancia_meta_m', 3.5).value
        self.velocidad = p('velocidad_m_s', 0.12).value
        self.velocidad_estimada = p('velocidad_estimada_m_s', 0.0).value or self.velocidad
        self.usar_odometria = p('usar_odometria', True).value
        self.paro_tof = p('distancia_paro_m', 0.50).value
        self.caducidad_tof = p('caducidad_tof_s', 0.50).value
        self.espera_inicial = p('espera_inicial_s', 2.0).value
        self.tiempo_maximo = p('tiempo_maximo_s', 180.0).value
        self.clases = tuple(c.strip() for c in p('clases', '').value.split(',') if c.strip())
        self.solo_en_camino = p('solo_en_camino', True).value
        self.cerrar_al_terminar = p('cerrar_al_terminar', False).value
        directorio = p('directorio_salida', '').value or os.path.join(Path.home(), '.ros', 'colmi_demo')
        self.validar_parametros()

        self.robot = self.get_namespace().strip('/') or 'robot1'
        self.registro = RegistroDemo(directorio, self.robot)
        self.bridge = CvBridge()
        self.recorrido = DistanciaRecorrida()
        self.pose = None
        self.ultimo_tof = None
        self.distancia_tof = None
        self.estado = 'esperando'
        self.listo_desde = None
        self.movimiento_desde = None
        self.motivo_fin = None
        self.objetos_pendientes = []
        self.clases_registradas = set()
        self.ultima_imagen = None
        self.intentos_foto = 0
        self.total_objetos = 0

        self.pub_velocidad = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.recibir_odometria, 10)
        self.create_subscription(Range, 'tof/frente', self.recibir_tof, qos_profile_sensor_data)
        self.create_subscription(String, 'vision/objetos', self.recibir_objetos, 10)
        self.create_subscription(Image, 'vision/yolo_debug', self.recibir_imagen, 2)
        frecuencia = p('frecuencia_hz', 20.0).value
        if not math.isfinite(frecuencia) or frecuencia <= 0:
            raise ValueError('frecuencia_hz debe ser finita y positiva')
        self.timer = self.create_timer(1.0 / frecuencia, self.ciclo)
        self.registro.agregar(self.evento('configuracion', {
            'distancia_meta_m': self.meta,
            'velocidad_m_s': self.velocidad,
            'distancia_paro_m': self.paro_tof,
            'usa_odometria': self.usar_odometria,
            'distancia_es_estimada': not self.usar_odometria,
        }))
        self.get_logger().info(f'Demo del salon lista; registros en {self.registro.directorio}')

    def validar_parametros(self):
        valores = (self.meta, self.velocidad, self.velocidad_estimada, self.paro_tof,
                   self.caducidad_tof, self.tiempo_maximo)
        if not all(math.isfinite(v) for v in valores):
            raise ValueError('Las distancias, velocidades y caducidades deben ser finitas')
        if not 0 < self.meta <= 4.0:
            raise ValueError('distancia_meta_m debe ser mayor que 0 y no mayor que 4 m')
        if not 0 < self.velocidad <= 0.20 or not 0 < self.velocidad_estimada <= 0.20:
            raise ValueError('Las velocidades de esta demo deben estar entre 0 y 0.20 m/s')
        if not 0.20 <= self.paro_tof <= 1.0:
            raise ValueError('distancia_paro_m debe estar entre 0.20 y 1.0 m')
        if self.caducidad_tof <= 0 or self.espera_inicial < 0 or self.tiempo_maximo <= 0:
            raise ValueError('Las esperas y caducidades deben ser positivas')

    def ahora_ns(self):
        return self.get_clock().now().nanoseconds

    def evento(self, tipo, datos=None):
        evento = {
            'tipo': tipo,
            'robot': self.robot,
            'estado': self.estado,
            'distancia_recorrida_m': round(self.distancia_actual(), 3),
            'distancia_es_estimada': not self.usar_odometria,
            'tof_frente_m': (round(self.distancia_tof, 3)
                             if self.distancia_tof is not None and math.isfinite(self.distancia_tof) else None),
            'pose_odom': {'x': round(self.pose[0], 3), 'y': round(self.pose[1], 3)} if self.pose else None,
        }
        if datos:
            evento.update(datos)
        return evento

    def distancia_actual(self):
        if self.usar_odometria or self.movimiento_desde is None:
            return self.recorrido.metros
        transcurrido = max(0.0, (self.ahora_ns() - self.movimiento_desde) / 1e9)
        return min(self.meta, transcurrido * self.velocidad_estimada)

    def recibir_odometria(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.usar_odometria:
            self.recorrido.actualizar(*self.pose)

    def recibir_tof(self, msg):
        self.distancia_tof = msg.range if tof_valido(msg.range, msg.min_range, msg.max_range) else math.nan
        self.ultimo_tof = self.ahora_ns()

    def recibir_objetos(self, msg):
        try:
            objetos = json.loads(msg.data)
            if not isinstance(objetos, list):
                raise ValueError('la lista de objetos no es una lista')
        except (ValueError, TypeError) as error:
            self.get_logger().warning(f'Deteccion ignorada: {error}')
            return
        for objeto in objetos:
            if not objeto_registrable(objeto, self.clases, self.solo_en_camino):
                continue
            clase = objeto['clase']
            if clase in self.clases_registradas:
                continue
            self.clases_registradas.add(clase)
            self.objetos_pendientes.append(self.evento('objeto', {
                'objeto': objeto,
                'foto': None,
            }))

    def recibir_imagen(self, msg):
        self.ultima_imagen = msg

    def tof_reciente(self):
        return (self.ultimo_tof is not None and self.distancia_tof is not None
                and not math.isnan(self.distancia_tof))

    def tof_disponible(self):
        if not self.tof_reciente():
            return False
        edad = (self.ahora_ns() - self.ultimo_tof) / 1e9
        return 0 <= edad <= self.caducidad_tof

    def registrar_pendientes(self):
        if not self.objetos_pendientes:
            return
        if self.ultima_imagen is None and self.intentos_foto < 40:
            self.intentos_foto += 1
            return
        pendientes, self.objetos_pendientes = self.objetos_pendientes, []
        for evento in pendientes:
            if self.ultima_imagen is not None:
                self.total_objetos += 1
                nombre = f'objeto_{self.total_objetos:02d}_{evento["objeto"]["clase"]}.jpg'
                try:
                    imagen = self.bridge.imgmsg_to_cv2(self.ultima_imagen, desired_encoding='bgr8')
                    if not cv2.imwrite(str(self.registro.directorio / nombre), imagen):
                        raise OSError('OpenCV no pudo escribir el JPEG')
                    evento['foto'] = nombre
                except (OSError, cv2.error) as error:
                    self.get_logger().warning(f'No se pudo guardar la foto: {error}')
            self.registro.agregar(evento)
            self.get_logger().info(f'Objeto registrado: {evento["objeto"]["clase"]}; foto={evento["foto"]}')
        self.intentos_foto = 0

    def publicar(self, velocidad):
        msg = Twist()
        msg.linear.x = velocidad
        self.pub_velocidad.publish(msg)

    def terminar(self, exito, motivo):
        if self.estado == 'terminado':
            return
        self.publicar(0.0)
        if exito and not self.clases_registradas:
            motivo = 'sin_objetos_registrados'
        exito = exito and bool(self.clases_registradas)
        self.motivo_fin = motivo
        self.estado = 'terminado'
        self.registrar_pendientes()
        self.registro.agregar(self.evento('fin', {'exito': exito, 'motivo': motivo}))
        resultado = {
            'demo_salon': 'PASS' if exito else 'FAIL',
            'motivo': motivo,
            'robot': self.robot,
            'distancia_recorrida_m': round(self.distancia_actual(), 3),
            'distancia_es_estimada': not self.usar_odometria,
            'distancia_meta_m': self.meta,
            'objetos_registrados': len(self.clases_registradas),
            'eventos': 'eventos.jsonl',
        }
        self.registro.terminar(resultado)
        self.get_logger().info(f'Demo {resultado["demo_salon"]}: {motivo}; '
                               f'distancia={resultado["distancia_recorrida_m"]:.2f} m; '
                               f'objetos={resultado["objetos_registrados"]}')
        if self.cerrar_al_terminar:
            self.timer_salida = self.create_timer(1.0, self.solicitar_cierre)

    def solicitar_cierre(self):
        self.timer_salida.cancel()
        self.publicar(0.0)
        rclpy.shutdown()

    def ciclo(self):
        self.registrar_pendientes()
        if self.estado == 'terminado':
            self.publicar(0.0)
            return
        if not self.tof_disponible():
            self.publicar(0.0)
            if self.movimiento_desde is not None:
                self.terminar(False, 'tof_ausente_invalido_o_desactualizado')
            return
        if self.usar_odometria and self.pose is None:
            self.publicar(0.0)
            return

        ahora = self.ahora_ns()
        if self.listo_desde is None:
            self.listo_desde = ahora
            self.get_logger().info('TOF y odometria listos; esperando para iniciar')
        if (ahora - self.listo_desde) / 1e9 < self.espera_inicial:
            self.publicar(0.0)
            return
        if self.movimiento_desde is None:
            self.movimiento_desde = ahora
            self.recorrido.reiniciar(self.pose)
            self.estado = 'avanzando'
            self.registro.agregar(self.evento('inicio_recorrido'))

        if math.isfinite(self.distancia_tof) and self.distancia_tof <= self.paro_tof:
            self.terminar(True, 'objeto_frente_tof')
            return
        if self.distancia_actual() >= self.meta:
            self.terminar(True, 'distancia_meta')
            return
        if (ahora - self.movimiento_desde) / 1e9 > self.tiempo_maximo:
            self.terminar(False, 'tiempo_maximo')
            return
        self.publicar(self.velocidad)

    def detener(self):
        if self.estado != 'terminado':
            self.terminar(False, 'interrumpido')
        if rclpy.ok():
            self.publicar(0.0)


def main(args=None):
    rclpy.init(args=args)
    nodo = None
    try:
        nodo = DemoSalon()
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if nodo is not None:
            nodo.detener()
            nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
