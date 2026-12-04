"""M7: órdenes del tablero, vueltas, secundarios y verificación del camino."""
import json
import os
import time
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from colmi_patrulla.coordinador import Coordinador, revisar_camino, siguiente_en_barrido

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
    falsos = Node('robots_falsos_m7')
    ordenes = {'robot1': [], 'robot2': []}
    estados = []
    for robot in ordenes:
        falsos.create_subscription(String, f'/{robot}/nav/orden',
                                   lambda m, r=robot: ordenes[r].append(json.loads(m.data)), 10)
    falsos.create_subscription(String, '/tablero/estado', lambda m: estados.append(json.loads(m.data)), 10)
    nav = {r: falsos.create_publisher(String, f'/{r}/nav/estado', 10) for r in ordenes}
    guardian = {r: falsos.create_publisher(String, f'/{r}/guardian/estado', 10) for r in ordenes}
    tablero = falsos.create_publisher(String, '/tablero/orden', 10)
    executor = SingleThreadedExecutor()
    executor.add_node(coordinador)
    executor.add_node(falsos)
    datos = SimpleNamespace(coordinador=coordinador, falsos=falsos, ordenes=ordenes, estados=estados,
                            nav=nav, guardian=guardian, tablero=tablero, executor=executor)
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


def publicar_nav(e, robot, estado='libre', x=None, y=None):
    if x is None:
        x, y = (0.0, 0.0) if robot == 'robot1' else (0.0, -1.069)
    mensaje = {'estado': estado, 'orden': None, 'x': x, 'y': y, 'yaw': 0.0}
    e.nav[robot].publish(String(data=json.dumps(mensaje)))


def preparar_robots(e):
    for robot in e.nav:
        publicar_nav(e, robot)
        e.guardian[robot].publish(String(data='LIBRE'))
    esperar(e.executor, lambda: all(e.coordinador.pose(r) is not None for r in e.nav))


def test_barrido_de_ida_y_vuelta():
    orden = ['S1', 'S3']
    ultimo, sentido = None, 1
    recorridos = []
    for _ in range(4):
        ultimo, sentido = siguiente_en_barrido(orden, ultimo, sentido)
        recorridos.append((ultimo, sentido))
    assert recorridos == [('S1', 1), ('S3', 1), ('S1', -1), ('S3', 1)]


def test_revision_del_camino_prioriza_obstruccion_y_detecta_vencimiento():
    celdas = [{'x0': i * 2, 'x1': i * 2 + 2, 'estado': 'libre', 't': 100.0} for i in range(6)]
    libre = revisar_camino(celdas, 0, 2, 0, 9, 10, 60, 110, lambda c: False)
    assert libre[0] == 'libre'
    vencido = revisar_camino(celdas, 0, 2, 0, 9, 10, 60, 170, lambda c: False)
    assert vencido[0] == 'vencido' and vencido[2] == 1.0
    celdas[2]['estado'] = 'obstruido'
    obstruido = revisar_camino(celdas, 0, 2, 0, 9, 10, 60, 170, lambda c: False)
    assert obstruido[0] == 'obstruido' and obstruido[1] == [celdas[2]]


def test_tablero_inicia_repite_principal_y_detiene(entorno):
    e = entorno
    preparar_robots(e)
    e.tablero.publish(String(data='{"tipo": "iniciar"}'))
    esperar(e.executor, lambda: any(o.get('tipo') == 'principal' for o in e.ordenes['robot1']))
    assert e.coordinador.activa is True
    assert e.coordinador.r['robot1']['tarea'] == 'mision'

    publicar_nav(e, 'robot1', 'navegando')
    esperar(e.executor, lambda: not e.coordinador.r['robot1']['espera_ack'])
    publicar_nav(e, 'robot1', 'llego')
    esperar(e.executor, lambda: sum(o.get('tipo') == 'principal' for o in e.ordenes['robot1']) >= 2)

    e.tablero.publish(String(data='{"tipo": "detener"}'))
    esperar(e.executor, lambda: all(any(o.get('tipo') == 'detener' for o in ordenes)
                                    for ordenes in e.ordenes.values()))
    assert e.coordinador.activa is False
    assert all(e.coordinador.r[r]['tarea'] == 'inactivo' for r in e.nav)


def test_robot2_alterna_secundarios_y_regresa_a_base(entorno):
    e = entorno
    preparar_robots(e)
    for celda in e.coordinador.celdas:
        celda.update(estado='libre', t=e.coordinador.ahora(), por='robot1')
    e.tablero.publish(String(data='{"tipo": "iniciar"}'))
    esperar(e.executor, lambda: any(o.get('tipo') == 'secundario' and o.get('id') == 'S1'
                                    for o in e.ordenes['robot2']))
    assert e.coordinador.secs['S1']['estado'] == 'en_revision'

    publicar_nav(e, 'robot2', 'navegando', x=9.31, y=1.455)
    esperar(e.executor, lambda: not e.coordinador.r['robot2']['espera_ack'])
    publicar_nav(e, 'robot2', 'llego', x=9.31, y=1.455)
    esperar(e.executor, lambda: any(o.get('tipo') == 'secundario' and o.get('id') == 'S3'
                                    for o in e.ordenes['robot2']))
    assert e.coordinador.secs['S1']['estado'] == 'libre'
    assert e.coordinador.secs['S3']['estado'] == 'en_revision'

    e.tablero.publish(String(data='{"tipo": "base"}'))
    esperar(e.executor, lambda: all(any(o.get('tipo') == 'base' for o in ordenes)
                                    for ordenes in e.ordenes.values()))
    assert e.coordinador.activa is False
    assert all(e.coordinador.r[r]['tarea'] == 'base' and e.coordinador.r[r]['sec'] is None for r in e.nav)


def test_verificacion_desbloquea_camino_desconocido(entorno):
    e = entorno
    preparar_robots(e)
    e.tablero.publish(String(data='{"tipo": "iniciar"}'))
    esperar(e.executor, lambda: any(o.get('tipo') == 'mirar' for o in e.ordenes['robot1']))
    assert e.coordinador.r['robot1']['verif'] is not None

    publicar_nav(e, 'robot1', 'observando')
    esperar(e.executor, lambda: e.coordinador.r['robot1']['verif']['t_obs'] is not None)
    e.coordinador.r['robot1']['verif']['t_obs'] -= e.coordinador.observar_s + 0.1
    esperar(e.executor, lambda: any(o.get('tipo') == 'fin_mirar' for o in e.ordenes['robot1']))
    assert e.coordinador.r['robot1']['verif'] is None
    assert any(c['estado'] == 'libre' for c in e.coordinador.celdas)
    esperar(e.executor, lambda: any(o.get('tipo') == 'secundario' for o in e.ordenes['robot2']))
