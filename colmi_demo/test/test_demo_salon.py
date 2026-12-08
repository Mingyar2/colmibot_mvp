"""Pruebas de recorrido, seguridad y archivos de la minidemo."""
import json
import math

from colmi_demo.logica import DistanciaRecorrida, RegistroDemo, objeto_registrable, tof_valido


def test_distancia_acumula_el_recorrido_real():
    distancia = DistanciaRecorrida()
    assert distancia.actualizar(0.0, 0.0) == 0.0
    distancia.actualizar(1.0, 0.0)
    distancia.actualizar(1.0, 1.0)
    assert distancia.metros == 2.0
    distancia.reiniciar((1.0, 1.0))
    assert distancia.actualizar(2.0, 1.0) == 1.0


def test_distancia_ignora_nan_y_saltos_de_odometria():
    distancia = DistanciaRecorrida()
    distancia.actualizar(0.0, 0.0)
    distancia.actualizar(float('nan'), 0.0)
    distancia.actualizar(5.0, 0.0)
    assert distancia.metros == 0.0


def test_tof_acepta_infinito_y_rango_valido():
    assert tof_valido(math.inf)
    assert tof_valido(0.5)


def test_tof_rechaza_nan_fuera_de_rango_e_infinito_negativo():
    assert not tof_valido(float('nan'))
    assert not tof_valido(-math.inf)
    assert not tof_valido(0.01)
    assert not tof_valido(2.1)


def objeto(**cambios):
    base = {'clase': 'silla', 'conf': 0.91, 'confirmada': True, 'en_camino': True}
    base.update(cambios)
    return base


def test_objeto_debe_estar_confirmado_en_el_camino_y_ser_clase_conocida():
    assert objeto_registrable(objeto(), ('silla',))
    assert not objeto_registrable(objeto(confirmada=False))
    assert not objeto_registrable(objeto(en_camino=False))
    assert not objeto_registrable(objeto(clase='mesa'), ('silla',))
    assert not objeto_registrable(objeto(conf=float('nan')))


def test_se_permite_registrar_fuera_del_camino_si_se_configura():
    assert objeto_registrable(objeto(en_camino=False), solo_en_camino=False)


def test_registro_escribe_jsonl_y_resultado(tmp_path):
    registro = RegistroDemo(tmp_path, 'robot1')
    registro.agregar({'tipo': 'inicio_recorrido', 'robot': 'robot1'})
    registro.agregar({'tipo': 'objeto', 'objeto': {'clase': 'silla', 'conf': 0.9}, 'foto': 'silla.jpg'})
    resultado = registro.terminar({'demo_salon': 'PASS', 'objetos_registrados': 1})
    lineas = [json.loads(linea) for linea in registro.eventos.read_text().splitlines()]
    assert [evento['tipo'] for evento in lineas] == ['inicio_recorrido', 'objeto']
    assert all('hora' in evento for evento in lineas)
    assert json.loads(resultado.read_text())['demo_salon'] == 'PASS'
