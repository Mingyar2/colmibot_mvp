"""M8: obstrucciones, contrato del tablero, fotos, descarte y reanudación."""
import json
import math
import os
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import String

from colmi_patrulla.coordinador import Coordinador

RUTAS = os.path.join(os.path.dirname(__file__), '..', '..', 'colmi_sim', 'worlds', 'laboratorio_rutas.yaml')


def esperar(executor, condicion, timeout=5.0):
    limite = time.monotonic() + timeout
    while time.monotonic() < limite and not condicion():
        executor.spin_once(timeout_sec=0.05)
    assert condicion()


@pytest.fixture
def entorno(tmp_path):
    rclpy.init()
    parametros = [Parameter('rutas', value=os.path.abspath(RUTAS)),
                  Parameter('dir_fotos', value=str(tmp_path))]
    coordinador = Coordinador(parameter_overrides=parametros)
    falsos = Node('robots_falsos_m8')
    ordenes = {'robot1': [], 'robot2': []}
    estados = []
    for robot in ordenes:
        falsos.create_subscription(String, f'/{robot}/nav/orden',
                                   lambda m, r=robot: ordenes[r].append(json.loads(m.data)), 10)
    falsos.create_subscription(String, '/tablero/estado', lambda m: estados.append(json.loads(m.data)), 10)
    nav = {r: falsos.create_publisher(String, f'/{r}/nav/estado', 10) for r in ordenes}
    guardian = {r: falsos.create_publisher(String, f'/{r}/guardian/estado', 10) for r in ordenes}
    objetos = {r: falsos.create_publisher(String, f'/{r}/vision/objetos', 10) for r in ordenes}
    camara = falsos.create_publisher(Image, '/robot1/camera/image_raw', 10)
    tablero = falsos.create_publisher(String, '/tablero/orden', 10)
    executor = SingleThreadedExecutor()
    executor.add_node(coordinador)
    executor.add_node(falsos)
    datos = SimpleNamespace(coordinador=coordinador, falsos=falsos, ordenes=ordenes, estados=estados,
                            nav=nav, guardian=guardian, objetos=objetos, camara=camara, tablero=tablero,
                            executor=executor, dir_fotos=tmp_path)
    try:
        esperar(executor, lambda: all(p.get_subscription_count() for p in nav.values())
                and tablero.get_subscription_count())
        yield datos
    finally:
        executor.remove_node(coordinador)
        executor.remove_node(falsos)
        coordinador.destroy_node()
        falsos.destroy_node()
        rclpy.try_shutdown()


def publicar_nav(e, robot, estado='navegando', x=4.0, y=1.455, yaw=0.0):
    mensaje = {'estado': estado, 'orden': 'principal', 'x': x, 'y': y, 'yaw': yaw}
    e.nav[robot].publish(String(data=json.dumps(mensaje)))


def provocar_obstruccion(e):
    coordinador = e.coordinador
    coordinador.r['robot1']['tarea'] = 'mision'
    publicar_nav(e, 'robot1')
    e.guardian['robot1'].publish(String(data='DETENIDO: TOF frente a 0.40 m'))
    objetos = [{'clase': 'silla', 'conf': 0.91, 'confirmada': True, 'en_camino': True,
                'distancia_m': 0.8, 'lateral_m': 0.0, 'ancho_m': 0.5, 'dist_error_m': 0.1}]
    e.objetos['robot1'].publish(String(data=json.dumps(objetos)))
    esperar(e.executor, lambda: coordinador.pose('robot1') is not None
            and coordinador.r['robot1']['t_detenido'] is not None and coordinador.r['robot1']['obj'])
    coordinador.r['robot1']['t_detenido'] -= coordinador.detenido_s + 0.1
    esperar(e.executor, lambda: bool(coordinador.alertas))
    alerta = coordinador.alertas[-1]
    esperar(e.executor, lambda: any(o.get('tipo') == 'pausa' for o in e.ordenes['robot1']))
    return alerta


def test_contrato_de_alerta_y_descarte_desde_tablero(entorno):
    e = entorno
    alerta = provocar_obstruccion(e)
    assert alerta['tipo'] == 'obstruccion'
    assert alerta['robot'] == 'robot1'
    assert alerta['estado'] == 'activa'
    assert alerta['foto'] is None
    assert alerta['id'] == 1 and alerta['hora']
    assert alerta['que'].startswith('silla')
    assert alerta['donde']['texto']
    assert alerta['donde']['pasillo'] == 'principal'
    assert e.coordinador.r['robot1']['tarea'] == 'alerta'
    assert any(c.get('alerta') == alerta['id'] and c['estado'] == 'obstruido'
               for c in e.coordinador.celdas)
    esperar(e.executor, lambda: any(a['id'] == alerta['id'] and a['edad'] is not None
                                    for estado in e.estados for a in estado['alertas']))

    e.tablero.publish(String(data=json.dumps({'tipo': 'descartar', 'id': alerta['id']})))
    esperar(e.executor, lambda: alerta['estado'] == 'resuelta'
            and any(o.get('tipo') == 'reanudar' for o in e.ordenes['robot1']))
    assert alerta['resuelta'] == 'descartada en el tablero'
    assert e.coordinador.r['robot1']['tarea'] == 'mision'
    assert all(c.get('alerta') != alerta['id'] for c in e.coordinador.celdas)


def test_reanuda_solo_despues_de_tres_segundos_libres(entorno):
    e = entorno
    alerta = provocar_obstruccion(e)
    e.guardian['robot1'].publish(String(data='LIBRE'))
    esperar(e.executor, lambda: e.coordinador.r['robot1']['t_guardian_libre'] is not None)
    assert alerta['estado'] == 'activa'
    e.coordinador.r['robot1']['t_guardian_libre'] -= e.coordinador.auto_reanudar + 0.1
    esperar(e.executor, lambda: alerta['estado'] == 'resuelta')
    assert '3 s libre' in alerta['resuelta']
    assert e.coordinador.r['robot1']['tarea'] == 'mision'
    esperar(e.executor, lambda: any(o.get('tipo') == 'reanudar' for o in e.ordenes['robot1']))


def test_otro_robot_enfrente_no_genera_obstruccion(entorno):
    e = entorno
    publicar_nav(e, 'robot1', 'sin_avance', x=4.0)
    publicar_nav(e, 'robot2', 'libre', x=4.8)
    e.guardian['robot1'].publish(String(data='DETENIDO'))
    esperar(e.executor, lambda: e.coordinador.r['robot1']['esperando_desde'] is not None)
    assert e.coordinador.alertas == []
    assert not any(o.get('tipo') == 'pausa' for o in e.ordenes['robot1'])


def test_alerta_guarda_un_cuadro_jpeg(entorno):
    e = entorno
    alerta = provocar_obstruccion(e)
    esperar(e.executor, lambda: e.camara.get_subscription_count() > 0)
    imagen = Image()
    imagen.height, imagen.width = 40, 80
    imagen.encoding = 'rgb8'
    imagen.step = imagen.width * 3
    imagen.data = np.zeros((imagen.height, imagen.width, 3), dtype=np.uint8).tobytes()
    e.camara.publish(imagen)
    esperar(e.executor, lambda: alerta['foto'] is not None)
    archivo = os.path.join(str(e.dir_fotos), alerta['foto'])
    assert os.path.isfile(archivo)
    guardada = cv2.imread(archivo)
    assert guardada is not None and guardada.shape == (40, 80, 3)
    assert e.coordinador.fotos_pendientes == {}


def test_obstaculo_al_fondo_del_secundario_es_aviso_y_regresa(entorno):
    e = entorno
    e.coordinador.r['robot2'].update(tarea='mision', sec='S1')
    publicar_nav(e, 'robot2', 'sin_avance', x=9.31, y=28.5, yaw=math.pi / 2)
    e.guardian['robot2'].publish(String(data='DETENIDO: TOF frente a 0.30 m'))
    esperar(e.executor, lambda: bool(e.coordinador.alertas))
    alerta = e.coordinador.alertas[-1]
    assert alerta['tipo'] == 'aviso'
    assert alerta['donde']['pasillo'] == 'S1'
    assert e.coordinador.secs['S1']['estado'] == 'libre'
    assert 'obstruccion al fondo' in e.coordinador.secs['S1']['nota']
    assert e.coordinador.r['robot2']['tarea'] == 'mision'
    esperar(e.executor, lambda: any(o.get('tipo') == 'puntos' for o in e.ordenes['robot2']))
    assert not any(o.get('tipo') == 'pausa' for o in e.ordenes['robot2'])


def test_tomar_y_devolver_control_desde_tablero(entorno):
    """El tablero toma el control de robot2 (navegador en manual) y lo devuelve; detener también lo quita."""
    e = entorno
    c = e.coordinador
    c.activa = True
    c.r['robot2']['tarea'], c.r['robot2']['sec'] = 'mision', 'S1'
    e.tablero.publish(String(data=json.dumps({'tipo': 'tomar_control', 'robot': 'robot2'})))
    esperar(e.executor, lambda: any(o.get('tipo') == 'manual' for o in e.ordenes['robot2']))
    assert c.r['robot2']['tarea'] == 'manual'
    esperar(e.executor, lambda: any(est['robots']['robot2'].get('manual') for est in e.estados))
    assert not any(o.get('tipo') == 'manual' for o in e.ordenes['robot1'])

    e.tablero.publish(String(data=json.dumps({'tipo': 'devolver_control', 'robot': 'robot2'})))
    esperar(e.executor, lambda: any(o.get('tipo') == 'automatico' for o in e.ordenes['robot2']))
    assert c.r['robot2']['tarea'] == 'mision'

    e.tablero.publish(String(data=json.dumps({'tipo': 'tomar_control', 'robot': 'robot2'})))
    esperar(e.executor, lambda: c.r['robot2']['tarea'] == 'manual')
    e.ordenes['robot2'].clear()
    e.tablero.publish(String(data=json.dumps({'tipo': 'detener'})))
    esperar(e.executor, lambda: any(o.get('tipo') == 'automatico' for o in e.ordenes['robot2']))
    assert c.r['robot2']['tarea'] == 'inactivo' and 'tarea_previa' not in c.r['robot2']


def test_robot_desconocido_no_cambia_nada(entorno):
    e = entorno
    e.tablero.publish(String(data=json.dumps({'tipo': 'tomar_control', 'robot': 'robot9'})))
    e.tablero.publish(String(data=json.dumps({'tipo': 'tomar_control'})))
    for _ in range(10):
        e.executor.spin_once(timeout_sec=0.05)
    assert all(rr['tarea'] != 'manual' for rr in e.coordinador.r.values())


def test_devolver_control_calcula_la_ruta_otra_vez(entorno):
    """Dentro de un pasillo se replanea antes de volver a automático; fuera de los pasillos sigue en manual."""
    e = entorno
    c = e.coordinador
    c.activa = True
    c.r['robot1']['tarea'], c.r['robot1']['tarea_previa'] = 'manual', 'mision'
    publicar_nav(e, 'robot1', 'manual', x=14.0, y=22.0)           # en un salón
    esperar(e.executor, lambda: c.pose('robot1') is not None)
    c.orden_devolver_control('robot1')
    assert c.r['robot1']['tarea'] == 'manual'
    publicar_nav(e, 'robot1', 'manual', x=9.31, y=-2.5)           # en S3
    esperar(e.executor, lambda: c.pose('robot1')[1] == -2.5)
    e.ordenes['robot1'].clear()
    c.orden_devolver_control('robot1')
    esperar(e.executor, lambda: len(e.ordenes['robot1']) >= 3)
    assert [o['tipo'] for o in e.ordenes['robot1']] == ['principal', 'reanudar', 'automatico']
    assert c.r['robot1']['tarea'] == 'mision'


def test_desde_un_secundario_la_ruta_sale_por_su_eje(entorno):
    g = entorno.coordinador.grafo
    assert g.ruta('principal', 'robot1', 9.8, -2.5)[0][:2] == [(9.31, -2.5), (9.31, g.carril['este'])]
    assert g.ruta('base', 'robot1', 9.31, 12.0)[0][0] == (9.31, g.carril['oeste'])
    assert g.en_pasillo(0.0, -1.07) and g.en_pasillo(5.0, 1.3) and g.en_pasillo(9.31, 12.0)
    assert not g.en_pasillo(14.0, 22.0)
