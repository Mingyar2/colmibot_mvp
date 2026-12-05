"""
Medicion de la LINEA GUIA del piso con la camara del robot (sin ROS, para poder probarla fuera de linea).

La camara esta a h = 0.155 m del piso mirando horizontal. Un pixel (u, v) debajo del horizonte (v > cy) cae en el
piso en
    adelante = h * fy / (v - cy)          izquierda = adelante * (cx - u) / fx        (marco de la camara)
Se toman los pixeles del color de la guia (negra en secundarios, blanca en el principal) entre 0.35 y 2.5 m adelante,
cerca de donde se espera la linea, y se ajusta  izquierda = a + b * adelante  (minimos cuadrados con rechazo de
atipicos).
  a = a que distancia a la IZQUIERDA del robot pasa la linea (en su eje, medido desde base_footprint)
  b = pendiente: la linea va en direccion atan(b) respecto al frente del robot
"""
import math

import cv2
import numpy as np

COLORES = {
    # (H, S, V) min y max de OpenCV. Negra: oscura y sin color. Blanca: clara y sin color (el piso verde tiene S ~ 60).
    'negra': ((0, 0, 0), (179, 90, 70)),
    'blanca': ((0, 0, 200), (179, 45, 255)),
}


def medir_linea(bgr, color, K, h_cam=0.155, x_cam=0.065, a_esperada=0.0, b_esperada=0.0, ventana=0.4,
                adelante_min=0.35, adelante_max=2.5, puntos_min=40):
    """Devuelve (a, b, n_puntos) en el marco de base_footprint, o None si no se ve la linea."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    alto = bgr.shape[0]
    v0 = int(cy + h_cam * fy / adelante_max)            # fila del punto mas lejano que interesa
    v1 = min(alto, int(cy + h_cam * fy / adelante_min) + 1)
    if v0 >= v1:
        return None
    hsv = cv2.cvtColor(bgr[v0:v1], cv2.COLOR_BGR2HSV)
    lo, hi = COLORES[color]
    vs, us = np.nonzero(cv2.inRange(hsv, np.array(lo), np.array(hi)))
    if len(vs) < puntos_min:
        return None
    vs = vs + v0
    adelante = h_cam * fy / (vs - cy)
    izq = adelante * (cx - us) / fx
    adelante = adelante + x_cam                           # al marco de base_footprint
    # solo cerca de donde deberia estar la linea (descarta flechas, cebras, otras lineas)
    ok = np.abs(izq - (a_esperada + b_esperada * adelante)) < ventana
    adelante, izq = adelante[ok], izq[ok]
    if len(adelante) < puntos_min or adelante.max() - adelante.min() < 0.6:
        return None
    for _ in range(3):
        A = np.column_stack([np.ones_like(adelante), adelante])
        (a, b), *_ = np.linalg.lstsq(A, izq, rcond=None)
        res = np.abs(izq - (a + b * adelante))
        quedan = res < max(0.04, 2.5 * np.median(res))
        if quedan.sum() < puntos_min:
            break
        adelante, izq = adelante[quedan], izq[quedan]
    return float(a), float(b), int(len(adelante))


def linea_cercana(lineas, x, y, yaw, dist_max=0.6, angulo_max=math.radians(25)):
    """De las lineas guia del mapa, la que el robot (x, y, yaw) esta siguiendo, o None.
    Devuelve (linea, theta_dir, a_esperada, b_esperada, normal_izq, p0)."""
    mejor = None
    for L in lineas:
        p0 = np.array([float(L['x0']), float(L['y0'])])
        p1 = np.array([float(L['x1']), float(L['y1'])])
        d = p1 - p0
        largo = float(np.linalg.norm(d))
        if largo < 1e-6:
            continue
        u = d / largo
        t = float(np.dot(np.array([x, y]) - p0, u))
        if t < -0.5 or t > largo + 0.5:
            continue
        n = np.array([-u[1], u[0]])                          # normal a la izquierda de la direccion u
        s = float(np.dot(np.array([x, y]) - p0, n))         # distancia firmada del robot a la linea
        if abs(s) > dist_max:
            continue
        theta = math.atan2(u[1], u[0])
        dif = math.atan2(math.sin(theta - yaw), math.cos(theta - yaw))
        if abs(dif) > math.pi / 2:                           # la recorre en sentido contrario
            theta, n, s = theta + math.pi, -n, -s
            dif = math.atan2(math.sin(theta - yaw), math.cos(theta - yaw))
        if abs(dif) > angulo_max:
            continue
        # en el marco del robot: la linea pasa a  a = -s / cos(dif)  a la izquierda, con pendiente tan(dif)
        cand = (abs(s), L, theta, -s / math.cos(dif), math.tan(dif), n, p0)
        if mejor is None or cand[0] < mejor[0]:
            mejor = cand
    return None if mejor is None else mejor[1:]
