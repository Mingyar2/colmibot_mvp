"""Pruebas de geometria.py: ángulo normalizado y yaw de un cuaternión."""
import math
from types import SimpleNamespace as Q

from colmi_patrulla.geometria import angulo, yaw_de


def test_angulo_queda_entre_menos_pi_y_pi():
    """Comprueba que angulo() deje el valor en (-pi, pi]."""
    assert angulo(0.0) == 0.0
    assert math.isclose(angulo(3 * math.pi / 2), -math.pi / 2)
    assert math.isclose(angulo(-3 * math.pi / 2), math.pi / 2)
    assert math.isclose(angulo(2 * math.pi + 0.1), 0.1)


def test_yaw_de_cuaternion_solo_en_z():
    """Comprueba que yaw_de() recupere el yaw de un cuaternión que solo gira en z."""
    for yaw in (0.0, 0.7, -1.2, math.pi / 2, 3.0):
        q = Q(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        assert math.isclose(yaw_de(q), yaw, abs_tol=1e-12)
