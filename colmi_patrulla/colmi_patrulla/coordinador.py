#!/usr/bin/env python3
"""Coordinador de la patrulla de 2 COLMIBOT (una instancia, fuera de los namespaces)."""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from colmi_patrulla.rutas import Grafo, MARGEN_FONDO

QUIETO = ('alerta', 'manual')


def indice_celda(x, x_ini, celda_m, n):
    return max(0, min(n - 1, int((x - x_ini) // celda_m)))


def siguiente_en_barrido(orden, ultimo, sentido):
    if ultimo not in orden:
        return orden[0], sentido
    i = orden.index(ultimo) + sentido
    if not 0 <= i < len(orden):
        sentido = -sentido
        i = orden.index(ultimo) + sentido
    return orden[max(0, min(len(orden) - 1, i))], sentido


def revisar_camino(celdas, x_ini, celda_m, x, xs, alcance, validez, ahora, permite_paso):
    n = len(celdas)
    lo, hi = sorted((x, xs))
    camino = celdas[indice_celda(lo, x_ini, celda_m, n):indice_celda(hi, x_ini, celda_m, n) + 1]
    obstruidas = [c for c in camino if c['estado'] == 'obstruido' and not permite_paso(c)]
    if obstruidas:
        return 'obstruido', obstruidas
    sentido = 1.0 if xs >= x else -1.0
    a, b = (x, min(x + alcance, xs)) if sentido > 0 else (max(x - alcance, xs), x)
    vistas = celdas[indice_celda(a, x_ini, celda_m, n):indice_celda(b, x_ini, celda_m, n) + 1]
    vencidas = [c for c in vistas if c['t'] is None or ahora - c['t'] > validez]
    if vencidas and abs(xs - x) > 0.5:
        return 'vencido', vencidas, sentido
    return 'libre', vistas


def en_principal(grafo, y):
    return grafo.carril['oeste'] - 1.6 <= y <= grafo.carril['este'] + 1.0


def secundario_de(grafo, x, y):
    for sid, secundario in grafo.secundarios.items():
        ye, yf = float(secundario['y_entrada']), float(secundario['y_fin'])
        if abs(x - float(secundario['x'])) <= float(secundario['ancho']) / 2 + 0.3 \
                and min(ye, yf) - 0.3 <= y <= max(ye, yf):
            return sid
    return None


def donde(grafo, x, y):
    sid = secundario_de(grafo, x, y)
    if sid:
        secundario = grafo.secundarios[sid]
        metros = abs(y - float(secundario['y_entrada']))
        fondo = abs(float(secundario['y_fin']) - float(secundario['y_entrada']))
        return {'pasillo': sid, 'tramo': sid, 'x': round(x, 2), 'y': round(y, 2),
                'texto': f'pasillo secundario {sid}, a {metros:.1f} m de la entrada (de {fondo:.0f} m), '
                         f'cruce {secundario["cruce"]}'}
    tramo = grafo.tramo_de(x)
    cruce = min(grafo.cruces.values(), key=lambda c: abs(float(c['x']) - x))
    dx = x - float(cruce['x'])
    lado = 'este' if dx >= 0 else 'oeste'
    carril = 'carril este (hacia el fondo)' if y > grafo.carril['oeste'] / 2 + grafo.carril['este'] / 2 \
        else 'carril oeste (de regreso)'
    if x < grafo.x_puerta:
        return {'pasillo': 'base', 'tramo': tramo, 'x': round(x, 2), 'y': round(y, 2),
                'texto': f'zona de base / entrada del principal ({tramo})'}
    return {'pasillo': 'principal', 'tramo': tramo, 'x': round(x, 2), 'y': round(y, 2),
            'texto': f'pasillo principal, tramo {tramo}, {carril}, a {abs(dx):.1f} m al {lado} del cruce '
                     f'{cruce["id"]}'}


def paso_libre(grafo, x, y, ancho, paso_min):
    sid = secundario_de(grafo, x, y)
    if sid:
        secundario = grafo.secundarios[sid]
        eje, ancho_pasillo, pos = float(secundario['x']), float(secundario['ancho']), x
    elif en_principal(grafo, y):
        principal = grafo.g['pasillo_principal']
        eje = float(principal['y_eje'])
        ancho_pasillo, pos = float(principal.get('ancho_vehicular', 4.4)), y
    else:
        return None
    if not isinstance(ancho, (int, float)) or not math.isfinite(ancho) or ancho <= 0:
        return {'ancho_pasillo_m': ancho_pasillo, 'ocupa_m': None, 'paso_m': None, 'cabe': None,
                'texto': f'pasillo de {ancho_pasillo:.1f} m; ancho del objeto desconocido (solo lo vio el TOF)'}
    ancho = max(0.1, float(ancho))
    izq = (pos - ancho / 2) - (eje - ancho_pasillo / 2)
    der = (eje + ancho_pasillo / 2) - (pos + ancho / 2)
    paso = max(0.0, izq, der)
    cabe = paso >= paso_min
    return {'ancho_pasillo_m': ancho_pasillo, 'ocupa_m': round(ancho, 2), 'paso_m': round(paso, 2), 'cabe': cabe,
            'texto': f'ocupa ~{ancho:.1f} m de {ancho_pasillo:.1f} m; queda paso de {paso:.1f} m '
                     f'({"un robot SI cabe" if cabe else "NO cabe un robot: pasillo BLOQUEADO"})'}


def paso_junto(pose, lugar):
    return pose is not None and abs(pose[0] - lugar['x']) <= 0.5 + float(lugar.get('error_m') or 0.0)


def deja_paso(celda, alertas):
    alerta = next((a for a in alertas if a['id'] == celda.get('alerta') and a['estado'] != 'resuelta'), None)
    return bool(alerta and alerta['tipo'] == 'obstruccion_vista'
                and (alerta['donde'].get('paso') or {}).get('cabe'))


def otro_enfrente(robot, x, y, yaw, poses, dist_max):
    for otro, pose in poses.items():
        if otro == robot or pose is None:
            continue
        distancia = math.hypot(pose[0] - x, pose[1] - y)
        direccion = math.atan2(pose[1] - y, pose[0] - x)
        delta = math.atan2(math.sin(direccion - yaw), math.cos(direccion - yaw))
        if distancia < dist_max and abs(delta) < math.radians(60):
            return otro
    return None


def cerca_de_otro(robot, x, y, poses, radio=1.0):
    return any(r != robot and p and math.hypot(p[0] - x, p[1] - y) < radio
               for r, p in poses.items())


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
                      'verif': None, 'esperando_desde': None, 'sentido_barrido': 1, 'ultimo_sec': None,
                      'pasos': None, 'trazo': []} for r in self.robots}

    def conectar(self):
        """Tópicos de cada robot, órdenes del tablero y ciclo del plan de patrulla."""
        for r in self.robots:
            self.create_subscription(String, f'/{r}/nav/estado', lambda m, r=r: self.on_nav(r, m), 10)
            self.create_subscription(String, f'/{r}/guardian/estado', lambda m, r=r: self.on_guardian(r, m), 10)
            self.create_subscription(String, f'/{r}/vision/detecciones', lambda m, r=r: self.on_det(r, m), 10)
            self.create_subscription(String, f'/{r}/vision/objetos', lambda m, r=r: self.on_obj(r, m), 10)
        self.pub_orden = {r: self.create_publisher(String, f'/{r}/nav/orden', 10) for r in self.robots}
        self.pub_estado = self.create_publisher(String, '/tablero/estado', 10)
        self.create_subscription(String, '/tablero/orden', self.on_orden_tablero, 10)
        self.fotos_pendientes = {}
        self.create_timer(0.25, self.ciclo)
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
        if o['tipo'] not in ('pausa', 'reanudar', 'mirar', 'fin_mirar'):
            self.r[r]['espera_ack'] = self.ahora()

    def pose(self, r):
        n = self.r[r]['nav']
        if 'x' not in n or self.ahora() - self.r[r]['t_nav'] > 3.0:
            return None
        return n['x'], n['y'], n['yaw']

    def poses(self):
        return {r: self.pose(r) for r in self.robots}

    def idx_celda(self, x):
        return indice_celda(x, self.grafo.x_ini, self.celda_m, len(self.celdas))

    def marcar(self, x0, x1, estado, robot):
        t = self.ahora()
        for i in range(self.idx_celda(min(x0, x1)), self.idx_celda(max(x0, x1)) + 1):
            celda = self.celdas[i]
            alerta = next((a for a in self.alertas if a['id'] == celda.get('alerta')
                           and a['estado'] != 'resuelta'), None)
            if estado == 'libre' and celda['estado'] == 'obstruido' and alerta:
                if alerta['tipo'] == 'obstruccion':
                    continue
                if not self.paso_junto(robot, alerta):
                    continue
                self.resolver(alerta, f'{robot} paso por ahi y ya no hay nada')
            celda.update(estado=estado, t=t, por=robot)
            if estado == 'libre':
                celda.pop('alerta', None)

    def paso_junto(self, r, alerta):
        return paso_junto(self.pose(r), alerta['donde'])

    def permite_paso(self, celda):
        return deja_paso(celda, self.alertas)

    def otro_cerca(self, r, x, y, yaw):
        return otro_enfrente(r, x, y, yaw, self.poses(), self.dist_robot)

    def cerca_de_otro(self, r, x, y):
        return cerca_de_otro(r, x, y, self.poses())

    def que_ve(self, r, solo_camino=True, alcance=None):
        p = self.pose(r)
        if p is None:
            return []
        x, y, yaw = p
        t = self.ahora()
        fuentes = []
        if t - self.r[r]['t_det'] < 1.0:
            fuentes += [(f"{d.get('forma', '?')} {d.get('color', '')}".strip(), d)
                        for d in self.r[r]['det'] if isinstance(d, dict) and d.get('confirmada') is True]
        if t - self.r[r]['t_obj'] < 1.0:
            for d in self.r[r]['obj']:
                if not isinstance(d, dict) or d.get('clase') in (None, 'robot') \
                        or d.get('tipo', 'movil') != 'movil' or d.get('confirmada', True) is not True:
                    continue
                conf = d.get('conf', 0)
                conf = 100 * conf if isinstance(conf, (int, float)) and math.isfinite(conf) else 0
                fuentes.append((f"{d['clase']} (YOLO {conf:.0f}%)", d))
        cosas = []
        for que, d in fuentes:
            dist = d.get('distancia_m')
            lat = d.get('lateral_m') or 0.0
            if not isinstance(dist, (int, float)) or not math.isfinite(dist) or dist < 0:
                continue
            if not isinstance(lat, (int, float)) or not math.isfinite(lat):
                continue
            if alcance is not None and dist > alcance:
                continue
            if solo_camino and d.get('en_camino') is not True:
                continue
            xw = x + dist * math.cos(yaw) - lat * math.sin(yaw)
            yw = y + dist * math.sin(yaw) + lat * math.cos(yaw)
            if self.cerca_de_otro(r, xw, yw):
                continue
            cosas.append((que, float(dist), xw, yw, d.get('ancho_m'), d.get('dist_error_m')))
        return sorted(cosas, key=lambda c: c[1])

    def on_nav(self, r, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(e, dict):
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
            detecciones = json.loads(m.data)
        except ValueError:
            return
        if isinstance(detecciones, list):
            self.r[r]['det'], self.r[r]['t_det'] = detecciones, self.ahora()

    def on_obj(self, r, m):
        try:
            objetos = json.loads(m.data)
        except ValueError:
            return
        if isinstance(objetos, list):
            self.r[r]['obj'], self.r[r]['t_obj'] = objetos, self.ahora()

    def on_orden_tablero(self, m):
        try:
            orden = json.loads(m.data)
            tipo = orden['tipo']
        except (ValueError, KeyError, TypeError):
            return
        if tipo in ('iniciar', 'detener', 'base'):
            getattr(self, 'orden_' + tipo)()
        elif tipo == 'descartar':
            self.orden_descartar(orden)
        elif tipo in ('tomar_control', 'devolver_control') and orden.get('robot') in self.robots:
            getattr(self, 'orden_' + tipo)(orden['robot'])

    def orden_tomar_control(self, r):
        """El operador maneja el robot desde el tablero: el navegador deja su ruta y reenvia cmd_vel_manual."""
        rr = self.r[r]
        if rr['tarea'] == 'manual':
            return
        self.cancelar_verificacion(r)
        self.ordenar(r, tipo='manual')
        rr['tarea_previa'], rr['tarea'] = rr['tarea'], 'manual'
        self.evento(f'{r}: control MANUAL desde el tablero')

    def orden_devolver_control(self, r):
        rr = self.r[r]
        if rr['tarea'] != 'manual':
            return
        previa = rr.get('tarea_previa', 'inactivo')
        if previa != 'inactivo' and self.fuera_de_pasillos(r):
            self.evento(f'{r} sigue en MANUAL: esta fuera de los pasillos, llevalo a uno para devolver el control',
                        'alerta')
            return
        rr.pop('tarea_previa', None)
        alerta = self.alerta_de(r)
        if alerta:
            self.resolver(alerta, 'el operador devolvio el control')
        if self.activa and previa != 'esperando_paso':
            # la ruta se calcula otra vez desde donde quedo: la de antes empieza donde se tomo el control
            rr['tarea'] = 'mision' if rr['sec'] or self.roles[r] == 1 else 'arrancar'
            if self.roles[r] == 1:
                self.ordenar(r, tipo='principal', **({'hasta': self.principal_hasta} if self.principal_hasta else {}))
            elif rr['sec']:
                rr.pop('sec_fin_forzado', None)
                self.ordenar(r, tipo='secundario', id=rr['sec'])
        else:
            rr['tarea'] = previa if previa in ('base', 'esperando_paso') else 'inactivo'
            if previa == 'base':
                self.ordenar(r, tipo='base')
        self.ordenar(r, tipo='reanudar')
        self.ordenar(r, tipo='automatico')          # al final: que no alcance a seguir la ruta vieja
        rr['t_detenido'] = None
        self.evento(f'{r}: vuelve a AUTOMATICO ({rr["tarea"]})')

    def fuera_de_pasillos(self, r):
        p = self.pose(r)
        return p is not None and self.grafo.lugar(p[0], p[1]) is None

    def orden_iniciar(self):
        self.activa = True
        for r in self.robots:
            if self.r[r]['tarea'] in ('inactivo', 'base'):
                self.r[r]['tarea'] = 'arrancar'
        self.evento('Patrulla INICIADA')

    def orden_detener(self):
        self.parar(a_la_base=False)

    def orden_base(self):
        self.parar(a_la_base=True)

    def parar(self, a_la_base):
        self.activa = False
        for r in self.robots:
            self.cancelar_verificacion(r)
            rr = self.r[r]
            if rr['tarea'] == 'manual':                    # detener o ir a la base tambien quita el control manual
                self.ordenar(r, tipo='automatico')
                rr.pop('tarea_previa', None)
            perdido = a_la_base and self.fuera_de_pasillos(r)
            if perdido:
                self.evento(f'{r} no va a la base: esta fuera de los pasillos, toma el control y llevalo',
                            'alerta')
            ir_a_base = a_la_base and not perdido
            rr['tarea'], rr['sec'], rr['pasos'] = ('base' if ir_a_base else 'inactivo'), None, None
            self.ordenar(r, tipo='reanudar')
            self.ordenar(r, tipo='base' if ir_a_base else 'detener')
        self.evento('Patrulla DETENIDA' + (': regresan a la base' if a_la_base else ''))

    def orden_descartar(self, orden):
        for alerta in self.alertas:
            if alerta['id'] == orden.get('id') and alerta['estado'] != 'resuelta':
                self.resolver(alerta, 'descartada en el tablero')
                robot = alerta['robot']
                if alerta['tipo'] == 'obstruccion' and self.r[robot]['tarea'] == 'alerta':
                    self.ordenar(robot, tipo='reanudar')
                    self.r[robot]['tarea'] = self.r[robot].pop('tarea_previa', 'mision')
                return

    def ciclo(self):
        t = self.ahora()
        for r in self.robots:
            p = self.pose(r)
            if p is not None:
                self.revisar_al_pasar(r, p)
                self.vigilar_obstruccion(r, p, t)
        if not self.activa:
            return
        for r in self.robots:
            if self.pose(r) is None:
                continue
            rr = self.r[r]
            if rr['verif']:
                self.seguir_verificacion(r, t)
            if rr['tarea'] in QUIETO:
                continue
            if rr['espera_ack'] and t - rr['espera_ack'] < 5.0:
                continue
            rr['espera_ack'] = False
            if self.roles[r] == 1:
                self.plan_principal(r)
            else:
                self.plan_secundarios(r, t)

    def revisar_al_pasar(self, r, p):
        x, y, yaw = p
        rr = self.r[r]
        if not en_principal(self.grafo, y) or rr['guardian'].startswith(('DETENIDO', 'SIN')):
            return
        if self.que_ve(r, alcance=self.adelante_m):
            return
        direccion = math.cos(yaw)
        if abs(direccion) > 0.7:
            self.marcar(x - 0.5 * direccion, x + self.adelante_m * direccion, 'libre', r)
        else:
            self.marcar(x, x, 'libre', r)

    def vigilar_obstruccion(self, r, p, t):
        rr = self.r[r]
        nav = rr['nav']
        if rr['tarea'] in QUIETO or nav.get('manual') or nav.get('pausa'):
            return
        if nav.get('estado') not in ('navegando', 'sin_avance'):
            rr['esperando_desde'] = None
            return
        bloqueado = nav.get('estado') == 'sin_avance' or (
            rr['t_detenido'] is not None and t - rr['t_detenido'] > self.detenido_s)
        if not bloqueado:
            rr['esperando_desde'] = None
            return
        x, y, yaw = p
        otro = self.otro_cerca(r, x, y, yaw)
        if otro:
            if rr['esperando_desde'] is None:
                rr['esperando_desde'] = t
                self.evento(f'{r} espera: {otro} esta enfrente')
            elif t - rr['esperando_desde'] > 30:
                rr['esperando_desde'] = t
                self.evento(f'{r} lleva 30 s esperando a {otro} (posible atasco: tomar control)', 'alerta')
            return
        _visto, que, xw, yw, ancho, err = self.que_lo_frena(r, x, y, yaw)
        if self.al_fondo(r, x, y, yaw, que, xw, yw, ancho, err):
            return
        self.ordenar(r, tipo='pausa')
        self.cancelar_verificacion(r)
        rr['alerta'] = self.nueva_alerta(r, 'obstruccion', que, xw, yw, rr['guardian'], ancho, err)
        rr['tarea_previa'] = rr['tarea']
        rr['tarea'] = 'alerta'

    def que_lo_frena(self, r, x, y, yaw):
        vistos = self.que_ve(r, alcance=2.5)
        if vistos:
            que, _dist, xw, yw, ancho, err = vistos[0]
            return True, que, xw, yw, ancho, err
        estado = self.r[r]['guardian']
        que = 'objeto sin identificar (lo frenan los TOF)' if 'TOF' in estado else 'objeto sin identificar'
        distancia = 0.3
        if 'a ' in estado and ' m' in estado:
            try:
                distancia = float(estado.rsplit('a ', 1)[1].split(' m')[0])
            except ValueError:
                pass
        return False, que, x + (distancia + 0.1) * math.cos(yaw), y + (distancia + 0.1) * math.sin(yaw), None, None

    def al_fondo(self, r, x, y, yaw, que, xw, yw, ancho, err):
        rr = self.r[r]
        sid = secundario_de(self.grafo, x, y)
        if not sid or rr['sec'] != sid:
            return False
        secundario = self.grafo.secundarios[sid]
        yf, ye = float(secundario['y_fin']), float(secundario['y_entrada'])
        signo = 1.0 if yf > ye else -1.0
        hacia_fondo = math.sin(yaw) * signo > 0.5
        if rr.get('sec_fin_forzado') == sid and hacia_fondo:
            return True
        if not (hacia_fondo and abs((yf - signo * MARGEN_FONDO) - y) < self.fondo_aviso):
            return False
        self.nueva_alerta(r, 'aviso', que, xw, yw,
                          'al fondo del pasillo: solo se avisa, el robot regresa', ancho, err)
        self.secs[sid].update(estado='libre', t=self.ahora(), por=r, nota=f'obstruccion al fondo: {que}')
        carril = self.grafo.carril_hacia(x, x + 1)
        puntos = [[float(secundario['x']), ye + signo * 0.5], [float(secundario['x']), carril]]
        self.ordenar(r, tipo='puntos', puntos=puntos)
        rr['tarea'], rr['sec_fin_forzado'] = 'mision', sid
        return True

    def plan_principal(self, r):
        rr = self.r[r]
        estado = rr['nav'].get('estado')
        if rr['tarea'] == 'arrancar' or (rr['tarea'] == 'mision' and estado in ('llego', 'libre')):
            self.ordenar(r, tipo='principal', **({'hasta': self.principal_hasta} if self.principal_hasta else {}))
            if rr['tarea'] == 'mision':
                self.evento(f'{r} termino una vuelta al principal; empieza otra')
            rr['tarea'] = 'mision'

    def plan_secundarios(self, r, t):
        rr = self.r[r]
        estado = rr['nav'].get('estado')
        if rr['tarea'] == 'mision' and rr['sec'] and estado in ('llego', 'libre'):
            self.terminar_secundario(r, rr['sec'])
            rr['tarea'] = 'elegir'
        if rr['tarea'] in ('arrancar', 'elegir', 'esperando_paso'):
            self.elegir_secundario(r, t)

    def terminar_secundario(self, r, sid):
        if self.r[r].pop('sec_fin_forzado', None) != sid:
            self.secs[sid].update(estado='libre', t=self.ahora(), por=r, nota='')
        self.evento(f'{r} termino {sid} y regreso al principal')
        self.r[r]['ultimo_sec'], self.r[r]['sec'] = sid, None

    def siguiente_secundario(self, r):
        if not self.orden_secs:
            return None
        rr = self.r[r]
        sid, rr['sentido_barrido'] = siguiente_en_barrido(
            self.orden_secs, rr['ultimo_sec'], rr['sentido_barrido'])
        return sid

    def elegir_secundario(self, r, t):
        rr = self.r[r]
        x, _y, _yaw = self.pose(r)
        sid = self.siguiente_secundario(r)
        if sid is None:
            rr['tarea'] = 'esperando_paso'
            return
        xs = float(self.grafo.secundarios[sid]['x'])
        resultado = revisar_camino(self.celdas, self.grafo.x_ini, self.celda_m, x, xs, self.alcance,
                                   self.validez, self.ahora(), self.permite_paso)
        if resultado[0] == 'obstruido':
            obstruidas = resultado[1]
            if rr['tarea'] != 'esperando_paso':
                self.evento(f'{r} no puede ir a {sid}: obstruccion en '
                            f'x={obstruidas[0]["x0"]:.0f}-{obstruidas[0]["x1"]:.0f} m', 'alerta')
                rr['ultimo_sec'], rr['tarea'] = sid, 'esperando_paso'
            return
        if resultado[0] == 'vencido':
            vencidas, sentido = resultado[1], resultado[2]
            if rr['tarea'] != 'esperando_paso':
                rr['tarea'] = 'esperando_paso'
                edad = max((self.ahora() - c['t']) if c['t'] else float('inf') for c in vencidas)
                self.evento(f'{r} quiere ir a {sid}: revision del camino ' +
                            ('sin datos' if edad == float('inf') else f'de hace {edad:.0f} s (vencida)') +
                            ' -> que la verifique el robot mas cercano')
            if not any(self.r[q]['verif'] for q in self.robots):
                self.pedir_verificacion(r, (vencidas[0]['x0'] + vencidas[-1]['x1']) / 2, sentido)
            return
        rr['sec'], rr['tarea'] = sid, 'mision'
        self.secs[sid]['estado'] = 'en_revision'
        self.ordenar(r, tipo='secundario', id=sid)
        self.evento(f'{r} va a {sid}: camino libre y revision vigente')

    def pedir_verificacion(self, solicitante, x_objetivo, sentido):
        mejor = None
        for r in self.robots:
            p = self.pose(r)
            rr = self.r[r]
            if p is None or not en_principal(self.grafo, p[1]) or rr['tarea'] in QUIETO:
                continue
            if self.roles[r] == 2 and r != solicitante and rr['sec']:
                continue
            distancia = abs(p[0] - x_objetivo)
            if mejor is None or distancia < mejor[0]:
                mejor = distancia, r, p
        if mejor is None:
            return
        _distancia, r, p = mejor
        yaw = 0.0 if x_objetivo >= p[0] else math.pi
        self.r[r]['verif'] = {'para': solicitante, 'yaw': yaw, 't0': self.ahora(), 't_obs': None}
        self.ordenar(r, tipo='mirar', yaw=yaw)
        self.evento(f'{r} voltea a revisar el principal hacia el {"este" if yaw == 0 else "oeste"} '
                    f'(para {solicitante})')

    def seguir_verificacion(self, r, t):
        verif = self.r[r]['verif']
        estado = self.r[r]['nav'].get('estado')
        if t - verif['t0'] > 25:
            self.evento(f'{r}: la verificacion no termino en 25 s; se cancela', 'alerta')
            self.cancelar_verificacion(r)
            return
        if estado != 'observando':
            return
        if verif['t_obs'] is None:
            verif['t_obs'] = t
            return
        if t - verif['t_obs'] < self.observar_s:
            return
        x, _y, _yaw = self.pose(r)
        vistos = [c for c in self.que_ve(r, solo_camino=False, alcance=self.alcance)
                  if en_principal(self.grafo, c[3])]
        sentido = 1.0 if verif['yaw'] == 0.0 else -1.0
        if vistos:
            que, _dist, xw, yw, ancho, err = vistos[0]
            err = err or 0.0
            self.marcar(x, xw - sentido * (0.5 + err), 'libre', r)
            self.nueva_alerta(r, 'obstruccion_vista', que, xw, yw,
                              f'visto por {r} al revisar el principal', ancho, err)
        else:
            tof_libre = not self.r[r]['guardian'].startswith(('DETENIDO', 'REDUCIENDO'))
            hasta = x + sentido * (self.alcance if tof_libre else 0.5)
            self.marcar(x, hasta, 'libre', r)
            self.evento(f'{r} reviso el principal de x={min(x, hasta):.0f} a {max(x, hasta):.0f} m: LIBRE')
        self.cancelar_verificacion(r)

    def cancelar_verificacion(self, r):
        if self.r[r]['verif']:
            self.r[r]['verif'] = None
            self.ordenar(r, tipo='fin_mirar')

    def alerta_de(self, r):
        return next((a for a in self.alertas if a['robot'] == r and a['estado'] != 'resuelta'
                     and a['tipo'] == 'obstruccion'), None)

    def nueva_alerta(self, r, tipo, que, xw, yw, detalle='', ancho=None, err=None):
        if tipo == 'obstruccion_vista':
            clase = que.split(' (')[0]
            alerta = next((a for a in self.alertas if a['tipo'] == tipo and a['estado'] != 'resuelta'
                           and a['que'].split(' (')[0] == clase
                           and math.hypot(a['donde']['x'] - xw, a['donde']['y'] - yw) < 1.0), None)
            if alerta:
                alerta['t'] = round(self.ahora(), 1)
                for celda in self.celdas:
                    if celda.get('alerta') == alerta['id']:
                        celda.update(t=self.ahora(), por=r)
                return alerta
        self.n_alerta += 1
        lugar = donde(self.grafo, xw, yw)
        err = float(err or 0.0) if isinstance(err, (int, float)) and math.isfinite(err) else 0.0
        if err >= 0.3:
            lugar['error_m'] = round(err, 1)
            lugar['texto'] += f' (posicion +- {err:.1f} m: visto de lejos)'
        paso = paso_libre(self.grafo, xw, yw, ancho, self.paso_min)
        if paso:
            lugar['paso'] = paso
            lugar['texto'] += f'. {paso["texto"]}'
        alerta = {'id': self.n_alerta, 'robot': r, 'tipo': tipo, 'que': que, 'donde': lugar, 'detalle': detalle,
                  't': round(self.ahora(), 1), 'hora': time.strftime('%H:%M:%S'), 'foto': None, 'estado': 'activa'}
        self.alertas.append(alerta)
        del self.alertas[:-30]
        if lugar['pasillo'] in self.secs:
            secundario = self.secs[lugar['pasillo']]
            secundario.update(estado='obstruido' if tipo == 'obstruccion' else secundario['estado'],
                              nota=f'{que} ({alerta["hora"]})')
        else:
            for i in range(self.idx_celda(xw - err), self.idx_celda(xw + err) + 1):
                self.celdas[i].update(estado='obstruido', t=self.ahora(), por=r, alerta=alerta['id'])
        verbo = {'obstruccion': 'OBSTRUCCION, robot detenido', 'obstruccion_vista': 'OBSTRUCCION VISTA',
                 'aviso': 'AVISO'}.get(tipo, tipo.upper())
        self.evento(f'{verbo} [{r}]: {que} - {lugar["texto"]} ({xw:.1f}, {yw:.1f})', 'alerta')
        self.tomar_foto(r, alerta)
        return alerta

    def resolver(self, alerta, como):
        alerta['estado'], alerta['resuelta'] = 'resuelta', como
        for celda in self.celdas:
            if celda.get('alerta') == alerta['id']:
                celda.update(estado='desconocido', t=None)
                celda.pop('alerta', None)
        secundario = self.secs.get(alerta['donde']['pasillo'])
        if secundario and secundario['estado'] == 'obstruido':
            secundario['estado'] = 'desconocido'
        self.evento(f'Alerta {alerta["id"]} ({alerta["robot"]}: {alerta["que"]}) resuelta: {como}')

    def tomar_foto(self, r, alerta):
        topico = next((t for t in (f'/{r}/vision/yolo_debug', f'/{r}/vision/debug_image')
                       if self.count_publishers(t) > 0), f'/{r}/camera/image_raw')
        if r in self.fotos_pendientes:
            self.destroy_subscription(self.fotos_pendientes.pop(r)[0])
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        sub = self.create_subscription(Image, topico, lambda m, r=r: self.on_foto(r, m), qos)
        self.fotos_pendientes[r] = (sub, alerta)

    def on_foto(self, r, m):
        if r not in self.fotos_pendientes:
            return
        sub, alerta = self.fotos_pendientes.pop(r)
        self.destroy_subscription(sub)
        try:
            imagen = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(
                m.height, m.width, 3)
            if m.encoding == 'rgb8':
                imagen = cv2.cvtColor(imagen, cv2.COLOR_RGB2BGR)
            imagen = imagen.copy()
            texto = f"{alerta['hora']} {r}: {alerta['que']}"
            cv2.rectangle(imagen, (0, imagen.shape[0] - 28), (imagen.shape[1], imagen.shape[0]), (0, 0, 0), -1)
            cv2.putText(imagen, texto, (8, imagen.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            nombre = f"alerta_{alerta['id']:03d}_{r}_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
            if cv2.imwrite(os.path.join(self.dir_fotos, nombre), imagen):
                alerta['foto'] = nombre
        except (ValueError, cv2.error) as e:
            self.get_logger().warn(f'no se pudo guardar la foto de {r}: {e}')

    def reanudar_si_despejado(self):
        t = self.ahora()
        for r in self.robots:
            rr = self.r[r]
            if rr['tarea'] != 'alerta':
                continue
            if rr['t_guardian_libre'] is not None and t - rr['t_guardian_libre'] > self.auto_reanudar:
                alerta = self.alerta_de(r)
                if alerta:
                    self.resolver(alerta, f'el camino se despejo ({self.auto_reanudar:.0f} s libre)')
                self.ordenar(r, tipo='reanudar')
                rr['tarea'] = rr.pop('tarea_previa', 'mision')
                if rr['tarea'] in QUIETO:
                    rr['tarea'] = 'mision'
                rr['t_detenido'] = None

    def publicar(self):
        self.reanudar_si_despejado()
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
                         'vivo': self.pose(r) is not None, 'guardian': rr['guardian'],
                         'verificando': bool(rr['verif']), 'manual': rr['tarea'] == 'manual'}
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
