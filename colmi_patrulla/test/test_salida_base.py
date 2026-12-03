"""Salida de la base del MAPA en tramos rectos (como regresa) y la puerta de la base (`base: puerta_x`)."""
import pytest
import yaml

from colmi_patrulla.rutas import Grafo

YAML = {
    'base': {'robot1': {'x': 0.0, 'y': 0.0, 'yaw': 0.0}, 'robot2': {'x': 0.0, 'y': -1.0, 'yaw': 0.0}},
    'pasillo_principal': {'y_eje': 1.0, 'x_ini': 0.0, 'x_fin': 20.0, 'ancho_vehicular': 1.2,
                          'tramos': [{'id': 'P1', 'x0': 0.0, 'x1': 20.0}]},
    'carriles': {'este': 1.2, 'oeste': 0.8},
    'cruces': [{'id': 'J1', 'x': 8.0, 'y': 1.0, 'secundario': 'S1'}],
    'secundarios': [{'id': 'S1', 'lado': 'N', 'cruce': 'J1', 'x': 8.0, 'ancho': 2.0, 'y_entrada': 1.6, 'y_fin': 12.0}],
}


def grafo(tmp_path, **base):
    d = dict(YAML, base=dict(YAML['base'], **base))
    f = tmp_path / 'rutas.yaml'
    f.write_text(yaml.safe_dump(d))
    return Grafo(str(f))


def test_desde_su_base_sale_por_la_puerta_en_tramos_rectos(tmp_path):
    g = grafo(tmp_path)                                      # sin puerta_x: 3 m al este del inicio, como antes
    pts, _ = g.ruta('principal', 'robot2', 0.0, -1.0)
    assert pts[:2] == [(3.0, -1.0), (3.0, 1.2)]              # a la puerta en recta, de ahi al carril este en recta
    assert pts[2] == (g.x_fin, 1.2)                          # y ya por el carril, sin diagonal
    pts, _ = g.ruta('S1', 'robot1', 0.0, 0.0)
    assert pts[:3] == [(3.0, 0.0), (3.0, 1.2), (8.0, 1.2)]


def test_regreso_es_el_mismo_camino_al_reves(tmp_path):
    g = grafo(tmp_path)
    salida, _ = g.ruta('cruce:J1', 'robot2', 0.0, -1.0)
    regreso, yaw = g.ruta('base', 'robot2', 8.0, 0.8)
    assert regreso[-2:] == [(3.0, -1.0), (0.0, -1.0)] and salida[0] == (3.0, -1.0) and yaw == 0.0


def test_lejos_de_la_base_no_cambia_y_puerta_del_yaml(tmp_path):
    g = grafo(tmp_path, puerta_x=1.5)
    assert g.x_puerta == 1.5
    assert g.ruta('principal', 'robot2', 0.0, -1.0)[0][:2] == [(1.5, -1.0), (1.5, 1.2)]
    pts, _ = g.ruta('principal', 'robot1', 6.0, 0.8)          # en el pasillo: igual que siempre (diagonal suave)
    assert pts[0] == (7.5, 1.2)


@pytest.mark.parametrize('robot', ['robot1', 'robot2'])
def test_cerca_pero_no_en_su_lugar(tmp_path, robot):
    g = grafo(tmp_path)
    assert g.salida_de_base(robot, 2.0, 0.0, 10.0) == []     # a 2 m de su lugar: no es "salir de la base"
