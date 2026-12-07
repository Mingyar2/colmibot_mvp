"""Pruebas de posicionamiento del obstaculo coordinado de M9."""
from colmi_sim.demo_guion import posicion_barril


def test_barril_en_el_principal_queda_delante_de_robot2():
    robot1 = {'x': 10.0, 'y': 1.455}
    robot2 = {'x': 2.0, 'y': 1.455, 'yaw': 0.0, 'sec': None}
    x, y = posicion_barril(robot1, robot2)
    assert x == 3.5 and y == 1.455


def test_barril_sigue_el_sentido_del_secundario():
    robot1 = {'x': 2.0, 'y': 1.455}
    al_norte = {'x': 9.31, 'y': 12.0, 'yaw': 1.57, 'sec': 'S1'}
    al_sur = {'x': 9.31, 'y': 12.0, 'yaw': -1.57, 'sec': 'S1'}
    assert posicion_barril(robot1, al_norte) == (9.31, 13.5)
    assert posicion_barril(robot1, al_sur) == (9.31, 10.5)


def test_barril_no_se_pone_encima_del_otro_robot_ni_con_poses_invalidas():
    robot2 = {'x': 2.0, 'y': 1.455, 'yaw': 0.0, 'sec': None}
    assert posicion_barril({'x': 3.0, 'y': 1.455}, robot2) is None
    assert posicion_barril({'x': float('nan'), 'y': 0.0}, robot2) is None
