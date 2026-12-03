"""M6: el coordinador recibe estados de robots falsos y publica el estado del tablero."""
import json
import os
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from colmi_patrulla.coordinador import Coordinador

RUTAS = os.path.join(os.path.dirname(__file__), '..', '..', 'colmi_sim', 'worlds', 'laboratorio_rutas.yaml')


def esperar(executor, condicion, timeout=5.0):
    limite = time.monotonic() + timeout
    while time.monotonic() < limite and not condicion():
        executor.spin_once(timeout_sec=0.05)
    assert condicion()


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_robots_falsos_alimentan_el_tablero(ros, tmp_path):
    parametros = [Parameter('rutas', value=os.path.abspath(RUTAS)),
                  Parameter('dir_fotos', value=str(tmp_path))]
    coordinador = Coordinador(parameter_overrides=parametros)
    falsos = Node('robots_falsos_m6')
    estados = []
    ordenes = []
    falsos.create_subscription(String, '/tablero/estado', lambda m: estados.append(json.loads(m.data)), 10)
    falsos.create_subscription(String, '/robot1/nav/orden', lambda m: ordenes.append(json.loads(m.data)), 10)
    pubs = {r: {'nav': falsos.create_publisher(String, f'/{r}/nav/estado', 10),
                'guardian': falsos.create_publisher(String, f'/{r}/guardian/estado', 10),
                'det': falsos.create_publisher(String, f'/{r}/vision/detecciones', 10),
                'obj': falsos.create_publisher(String, f'/{r}/vision/objetos', 10)}
            for r in ('robot1', 'robot2')}
    executor = SingleThreadedExecutor()
    executor.add_node(coordinador)
    executor.add_node(falsos)
    try:
        esperar(executor, lambda: all(p['nav'].get_subscription_count() for p in pubs.values()))
        nav = {'robot1': {'estado': 'navegando', 'orden': 'principal', 'x': 1.5, 'y': 1.455, 'yaw': 0.0},
               'robot2': {'estado': 'libre', 'orden': None, 'x': 0.0, 'y': -1.069, 'yaw': 0.0}}
        for r in pubs:
            pubs[r]['nav'].publish(String(data=json.dumps(nav[r])))
        pubs['robot1']['guardian'].publish(String(data='LIBRE'))
        pubs['robot2']['guardian'].publish(String(data='DETENIDO: TOF frente a 0.20 m'))
        objetos = [{'clase': 'persona', 'confirmada': True, 'en_camino': True, 'distancia_m': 2.0}]
        pubs['robot1']['obj'].publish(String(data=json.dumps(objetos)))
        pubs['robot1']['det'].publish(String(data='[]'))
        esperar(executor, lambda: estados and estados[-1]['robots']['robot1']['nav'] == 'navegando'
                and estados[-1]['robots']['robot2']['guardian'].startswith('DETENIDO'))

        estado = estados[-1]
        assert estado['activa'] is False and len(estado['celdas']) == 10
        assert set(estado['secundarios']) == {'S1', 'S3'}
        assert estado['robots']['robot1']['papel'] == 'principal'
        assert estado['robots']['robot2']['papel'] == 'secundarios'
        assert estado['robots']['robot1']['vivo'] is True
        assert 'salones' not in estado and 'recorridos' not in estado
        assert coordinador.pose('robot1') == (1.5, 1.455, 0.0)
        assert set(coordinador.poses()) == {'robot1', 'robot2'}
        assert coordinador.r['robot1']['obj'] == objetos
        assert coordinador.r['robot1']['guardian'] == 'LIBRE'
        assert coordinador.r['robot1']['t_guardian_libre'] is not None
        assert coordinador.r['robot2']['t_detenido'] is not None

        coordinador.ordenar('robot1', tipo='detener')
        esperar(executor, lambda: bool(ordenes))
        assert ordenes[-1] == {'tipo': 'detener'}
        assert coordinador.r['robot1']['espera_ack']
    finally:
        executor.remove_node(coordinador)
        executor.remove_node(falsos)
        coordinador.destroy_node()
        falsos.destroy_node()
