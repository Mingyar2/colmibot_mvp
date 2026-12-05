"""Línea guía del piso (lineas.py): medirla en una imagen y elegir la que sigue el robot."""
import math

import numpy as np

from colmi_patrulla.lineas import linea_cercana, medir_linea

K = np.array([[400.0, 0, 320], [0, 400.0, 240], [0, 0, 1]])


def piso_con_linea(a, color=(255, 255, 255), h=0.155, x_cam=0.065):
    """Imagen 640x480 de piso verde con una línea recta a `a` m a la izquierda del robot, hacia el frente."""
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = (40, 120, 40)
    for v in range(241, 480):
        adelante = h * K[1, 1] / (v - K[1, 2])              # en el marco de la cámara
        u = K[0, 2] - a * K[0, 0] / adelante               # la línea pasa a `a` a la izquierda de base_footprint
        ancho = max(1, int(0.03 * K[0, 0] / adelante))
        img[v, max(0, int(u) - ancho):max(0, int(u) + ancho + 1)] = color
    return img


def test_medir_linea():
    a, b, n = medir_linea(piso_con_linea(0.10), 'blanca', K)
    assert abs(a - 0.10) < 0.02 and abs(b) < 0.02 and n >= 40
    assert medir_linea(piso_con_linea(0.10), 'negra', K) is None                  # otro color
    assert medir_linea(piso_con_linea(0.90), 'blanca', K) is None                 # lejos de donde se espera


def test_linea_cercana():
    lineas = [{'x0': 0, 'y0': 0, 'x1': 10, 'y1': 0, 'color': 'blanca'},
              {'x0': 5, 'y0': -5, 'x1': 5, 'y1': 5, 'color': 'negra'}]
    linea, theta, a, b, _n, _p0 = linea_cercana(lineas, 2.0, -0.2, 0.0)
    assert linea is lineas[0] and theta == 0.0 and abs(a - 0.2) < 1e-9 and abs(b) < 1e-9   # 20 cm a la izquierda
    assert linea_cercana(lineas, 2.0, 0.1, math.pi)[1] == math.pi                 # la recorre al revés
    assert linea_cercana(lineas, 2.0, 2.0, 0.0) is None                           # lejos de todas
    assert linea_cercana(lineas, 2.0, 0.1, math.pi / 2) is None                   # cruzada
