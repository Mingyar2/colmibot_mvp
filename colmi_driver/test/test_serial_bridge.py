"""Pruebas del formato serial y de la caducidad de velocidades."""
import pytest

from colmi_driver.serial_bridge import ComandoVelocidad, trama_velocidad


def test_trama_conserva_el_protocolo_original():
    assert trama_velocidad(0.25, -0.1) == b'0.2500,-0.1000\n'


@pytest.mark.parametrize('v,w', [(float('nan'), 0.0), (0.0, float('inf')), (float('-inf'), 0.0)])
def test_trama_rechaza_valores_no_finitos(v, w):
    with pytest.raises(ValueError):
        trama_velocidad(v, w)


def test_comando_caduca_y_vuelve_a_cero():
    comando = ComandoVelocidad(0.5)
    assert comando.vigente(10.0) == (0.0, 0.0)
    comando.actualizar(0.2, -0.3, 10.0)
    assert comando.vigente(10.49) == (0.2, -0.3)
    assert comando.vigente(10.5) == (0.0, 0.0)


def test_comando_invalido_no_reemplaza_al_ultimo_valido():
    comando = ComandoVelocidad(0.5)
    comando.actualizar(0.2, 0.0, 10.0)
    with pytest.raises(ValueError):
        comando.actualizar(float('nan'), 0.0, 10.2)
    assert comando.vigente(10.49) == (0.2, 0.0)
    assert comando.vigente(10.5) == (0.0, 0.0)
