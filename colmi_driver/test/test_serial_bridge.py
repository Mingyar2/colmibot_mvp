"""Pruebas del formato serial y de la caducidad de velocidades."""
import pytest

from colmi_driver.serial_bridge import (
    VELOCIDAD_ANGULAR_MAXIMA,
    ComandoVelocidad,
    trama_velocidad,
)


def test_trama_conserva_el_protocolo_original():
    assert trama_velocidad(0.25, -0.1) == b'0.2500,-0.1000\n'


def test_trama_acota_los_dos_sentidos():
    assert trama_velocidad(100.0, -100.0) == f'0.5000,{-VELOCIDAD_ANGULAR_MAXIMA:.4f}\n'.encode()
    assert trama_velocidad(-100.0, 100.0) == f'-0.5000,{VELOCIDAD_ANGULAR_MAXIMA:.4f}\n'.encode()


@pytest.mark.parametrize('v,w', [(float('nan'), 0.0), (0.0, float('inf')), (float('-inf'), 0.0)])
def test_trama_rechaza_valores_no_finitos(v, w):
    with pytest.raises(ValueError):
        trama_velocidad(v, w)


@pytest.mark.parametrize('caducidad', [0.0, -0.1, 0.51, float('nan'), float('inf'), float('-inf')])
def test_caducidad_es_finita_positiva_y_no_mayor_que_medio_segundo(caducidad):
    with pytest.raises(ValueError):
        ComandoVelocidad(caducidad)


def test_comando_caduca_y_vuelve_a_cero():
    comando = ComandoVelocidad(0.5)
    assert comando.vigente(10.0) == (0.0, 0.0)
    comando.actualizar(0.2, -0.3, 10.0)
    assert comando.vigente(10.49) == (0.2, -0.3)
    assert comando.vigente(10.5) == (0.0, 0.0)


def test_comando_invalido_detiene_de_inmediato():
    comando = ComandoVelocidad(0.5)
    comando.actualizar(0.2, 0.0, 10.0)
    with pytest.raises(ValueError):
        comando.actualizar(float('nan'), 0.0, 10.2)
    assert comando.vigente(10.2) == (0.0, 0.0)
