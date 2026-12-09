"""Mando manual del tablero: solo llega al robot con el control tomado, con tope de velocidad y hombre muerto."""
import json
import os

import pytest
import rclpy

from colmi_tablero.tablero_web import HOMBRE_MUERTO, Manejador, Tablero

RUTAS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'colmi_sim', 'worlds',
                                     'laboratorio_rutas.yaml'))


@pytest.fixture
def tablero():
    rclpy.init(args=['--ros-args', '-p', f'rutas:={RUTAS}', '-p', 'puerto:=0'])
    t = Tablero()
    t.enviados = {r: [] for r in t.robots}
    for r, pub in t.pub_manual.items():
        pub.publish = lambda m, r=r: t.enviados[r].append((round(m.linear.x, 3), round(m.angular.z, 3)))
    t.ordenes = []
    t.pub_orden.publish = lambda m: t.ordenes.append(json.loads(m.data))
    try:
        yield t
    finally:
        t.destroy_node()
        rclpy.try_shutdown()


def estado(t, **manual):
    t.estado_json = json.dumps({'robots': {r: {'manual': manual.get(r, False)} for r in t.robots}})


def test_sin_control_tomado_no_manda_nada(tablero):
    estado(tablero)
    assert not tablero.mando(0.2, 0.0)
    assert tablero.enviados == {'robot1': [], 'robot2': []}


def test_tomar_control_cambia_de_robot_y_limita_velocidad(tablero):
    estado(tablero, robot1=True)
    tablero.orden({'tipo': 'tomar_control', 'robot': 'robot2'})
    assert tablero.seleccionado == tablero.camara == 'robot2'
    assert tablero.ordenes == [{'tipo': 'devolver_control', 'robot': 'robot1'},
                               {'tipo': 'tomar_control', 'robot': 'robot2'}]
    estado(tablero, robot2=True)
    assert tablero.mando(5.0, -9.0)
    assert tablero.enviados['robot2'][-1] == (0.25, -1.0)
    assert tablero.enviados['robot1'] == [(0.0, 0.0)]      # el que suelta el control recibe un alto


def test_hombre_muerto(tablero):
    estado(tablero, robot1=True)
    tablero.mando(0.2, 0.0)
    tablero.vigilar_mando()
    assert tablero.enviados['robot1'] == [(0.2, 0.0)]
    tablero.t_mando -= HOMBRE_MUERTO + 0.1
    tablero.vigilar_mando()
    assert tablero.enviados['robot1'] == [(0.2, 0.0), (0.0, 0.0)]


def test_validacion_de_ordenes(tablero):
    clase = type('H', (Manejador,), {'nodo': tablero})
    h = clase.__new__(clase)                # sin socket: solo se prueba la validacion
    assert 'robot' in h.api_orden({'tipo': 'tomar_control', 'robot': 'robot9'})
    assert 'robot' in h.api_orden({'tipo': 'devolver_control'})
    assert h.api_orden({'tipo': 'devolver_control', 'robot': 'robot1'}) is None


def test_elegir_camara_no_corta_el_manejo(tablero):
    clase = type('H', (Manejador,), {'nodo': tablero})
    h = clase.__new__(clase)
    estado(tablero, robot1=True)
    assert h.api_camara({'robot': 'robot2'}) is None
    tablero.elegir_topico_camara()
    assert tablero.topico_cam.startswith('/robot2/') and tablero.info()['camara'] == 'robot2'
    assert tablero.ordenes == [] and tablero.enviados == {'robot1': [], 'robot2': []}
    assert tablero.mando(0.2, 0.0) and tablero.enviados['robot1'] == [(0.2, 0.0)]
    assert 'robot' in h.api_camara({'robot': 'robot9'}) and 'robot' in h.api_camara([])
    assert tablero.camara == 'robot2'
