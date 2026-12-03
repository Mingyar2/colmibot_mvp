#!/usr/bin/env python3
"""Coordinador de la patrulla de 2 COLMIBOT (una instancia, fuera de los namespaces)."""
import json
import math
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from colmi_patrulla.rutas import Grafo, MARGEN_FONDO


class Coordinador(Node):

    def __init__(self, **kwargs):
        super().__init__('coordinador', **kwargs)
        self.leer_parametros()
        self.crear_tablero()
        self.conectar()
        self.evento(f'Coordinador listo: roles {self.roles}, revision valida {self.validez:.0f} s, '
                    f'{len(self.celdas)} celdas de {self.celda_m} m en el principal; secundarios {self.orden_secs}'
                    + (f'; principal hasta x={self.principal_hasta:.0f} m (DEMO)' if self.principal_hasta else ''))

    def leer_parametros(self):
        p = self.declare_parameter
        self.grafo = Grafo(p('rutas', '').value)
        self.robots = list(p('robots', ['robot1', 'robot2']).value)
        self.validez = p('validez_revision_s', self.grafo.validez).value
        self.celda_m = p('celda_m', 2.0).value
        self.alcance = p('alcance_vista_m', 10.0).value
        self.adelante_m = p('revisa_adelante_m', 2.0).value
        self.observar_s = p('observar_s', 3.0).value
        self.dist_robot = p('dist_robot_m', 1.8).value
        self.fondo_aviso = p('fondo_aviso_m', 3.0).value
        self.auto_reanudar = p('auto_reanudar_s', 3.0).value
        self.detenido_s = p('detenido_s', 2.0).value
        self.paso_min = p('paso_min_m', 0.45).value
        self.dir_fotos = os.path.expanduser(p('dir_fotos', '~/.ros/colmi_tablero/fotos').value)
        os.makedirs(self.dir_fotos, exist_ok=True)
        self.roles = {r: int(self.grafo.roles.get(r, 2 if i else 1)) for i, r in enumerate(self.robots)}

    def crear_tablero(self):
        """Estado que se publica en /tablero/estado: celdas, secundarios, alertas y robots."""
        p = self.declare_parameter
        g = self.grafo
        n = int(math.ceil((g.x_fin + MARGEN_FONDO - g.x_ini) / self.celda_m))
        self.celdas = [{'x0': round(g.x_ini + i * self.celda_m, 2), 'x1': round(g.x_ini + (i + 1) * self.celda_m, 2),
                        'estado': 'desconocido', 't': None, 'por': None} for i in range(n)]
        self.secs = {s: {'estado': 'desconocido', 't': None, 'por': None, 'nota': ''} for s in g.secundarios}
        lista = [x.strip() for x in str(p('secundarios', '').value).split(',') if x.strip() in g.secundarios]
        self.principal_hasta = float(p('principal_hasta', 0.0).value) or None
        self.orden_secs = sorted(lista or g.secundarios, key=lambda s: (float(g.secundarios[s]['x']), s))
        self.alertas = []
        self.eventos = []
        self.n_alerta = 0
        self.activa = False
        self.r = {r: {'nav': {}, 't_nav': 0.0, 'guardian': '', 't_guardian_libre': None, 't_detenido': None,
                      'det': [], 't_det': 0.0, 'obj': [], 't_obj': 0.0,
                      'tarea': 'inactivo', 'sec': None, 'espera_ack': False, 'alerta': None,
                      'esperando_desde': None, 'sentido_barrido': 1, 'ultimo_sec': None,
                      'pasos': None, 'trazo': []} for r in self.robots}

    def conectar(self):
        """Tópicos de cada robot y del tablero; el plan de patrulla llega en M7."""
        for r in self.robots:
            self.create_subscription(String, f'/{r}/nav/estado', lambda m, r=r: self.on_nav(r, m), 10)
            self.create_subscription(String, f'/{r}/guardian/estado', lambda m, r=r: self.on_guardian(r, m), 10)
            self.create_subscription(String, f'/{r}/vision/detecciones', lambda m, r=r: self.on_det(r, m), 10)
            self.create_subscription(String, f'/{r}/vision/objetos', lambda m, r=r: self.on_obj(r, m), 10)
        self.pub_orden = {r: self.create_publisher(String, f'/{r}/nav/orden', 10) for r in self.robots}
        self.pub_estado = self.create_publisher(String, '/tablero/estado', 10)
        self.create_timer(0.5, self.publicar)

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def evento(self, texto, nivel='info'):
        self.eventos.append({'t': round(self.ahora(), 1), 'hora': time.strftime('%H:%M:%S'), 'texto': texto,
                             'nivel': nivel})
        del self.eventos[:-60]
        (self.get_logger().warn if nivel != 'info' else self.get_logger().info)(texto)

    def ordenar(self, r, **o):
        self.pub_orden[r].publish(String(data=json.dumps(o)))
        if o['tipo'] not in ('pausa', 'reanudar'):
            self.r[r]['espera_ack'] = self.ahora()

    def pose(self, r):
        n = self.r[r]['nav']
        if 'x' not in n or self.ahora() - self.r[r]['t_nav'] > 3.0:
            return None
        return n['x'], n['y'], n['yaw']

    def poses(self):
        return {r: self.pose(r) for r in self.robots}

    def on_nav(self, r, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        self.r[r]['nav'], self.r[r]['t_nav'] = e, self.ahora()
        if e.get('estado') in ('navegando', 'sin_avance', 'pausa', 'observando'):
            self.r[r]['espera_ack'] = False

    def on_guardian(self, r, m):
        rr = self.r[r]
        rr['guardian'] = m.data
        t = self.ahora()
        rr['t_guardian_libre'] = (rr['t_guardian_libre'] or t) if m.data.startswith('LIBRE') else None
        rr['t_detenido'] = (rr['t_detenido'] or t) if m.data.startswith('DETENIDO') else None

    def on_det(self, r, m):
        try:
            self.r[r]['det'], self.r[r]['t_det'] = json.loads(m.data), self.ahora()
        except ValueError:
            pass

    def on_obj(self, r, m):
        try:
            self.r[r]['obj'], self.r[r]['t_obj'] = json.loads(m.data), self.ahora()
        except ValueError:
            pass

    def publicar(self):
        t = self.ahora()

        def edad(x):
            return None if x is None else round(t - x, 1)

        robots = {}
        for r in self.robots:
            rr = self.r[r]
            n = rr['nav']
            robots[r] = {'rol': self.roles[r], 'papel': 'principal' if self.roles[r] == 1 else 'secundarios',
                         'tarea': rr['tarea'], 'sec': rr['sec'],
                         'nav': n.get('estado'), 'orden': n.get('orden'),
                         'x': n.get('x'), 'y': n.get('y'), 'yaw': n.get('yaw'),
                         'vivo': self.pose(r) is not None, 'guardian': rr['guardian']}
        estado = {
            't': round(t, 1), 'activa': self.activa, 'validez_s': self.validez, 'robots': robots,
            'celdas': [{'x0': c['x0'], 'x1': c['x1'], 'estado': c['estado'], 'edad': edad(c['t']), 'por': c['por']}
                       for c in self.celdas],
            'secundarios': {s: {'estado': v['estado'], 'edad': edad(v['t']), 'por': v['por'], 'nota': v['nota']}
                            for s, v in self.secs.items()},
            'alertas': [dict(a, edad=edad(a['t'])) for a in self.alertas[::-1]],
            'eventos': self.eventos[::-1][:30],
        }
        self.pub_estado.publish(String(data=json.dumps(estado)))


def main(args=None):
    rclpy.init(args=args)
    n = Coordinador()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
