"""F5: la vigilancia de avance cuenta con el reloj ROS del nodo y el cierre publica un Twist nulo.

En proceso y sin intercambiar mensajes: se crea el nodo real con `use_sim_time`, se le fijan a mano la pose y el reloj
ROS, y se llaman `on_orden()` y `ciclo()` directamente.
"""
import json
import os
import signal
import time

import pytest
import rclpy
from rclpy.clock import ClockType
from rclpy.signals import SignalHandlerOptions, get_current_signal_handlers_options, uninstall_signal_handlers
from rclpy.time import Time
from std_msgs.msg import String

from colmi_patrulla import navegador

RUTAS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'colmi_sim', 'worlds',
                                     'laboratorio_rutas.yaml'))
ARGS = ['--ros-args', '-r', '__ns:=/robot1', '-p', 'use_sim_time:=true', '-p', f'rutas:={RUTAS}',
        '-p', 'salida:=cmd_vel']


class Banco:
    """El navegador real, con la pose y el reloj ROS puestos a mano y las publicaciones capturadas."""

    def __init__(self):
        self.n = navegador.Navegador()
        assert self.n.get_clock().ros_time_is_active
        self.ns = 100 * 10**9
        self.poner_reloj()
        self.pose = [0.0, 0.0, 0.0]
        self.v = []
        self.n.leer_pose = lambda: tuple(self.pose)
        self.n.pub.publish = lambda m: self.v.append(m.linear.x)
        self.n.pub_estado.publish = lambda m: None

    def poner_reloj(self):
        self.n.get_clock().set_ros_time_override(Time(nanoseconds=self.ns, clock_type=ClockType.ROS_TIME))

    def orden(self, **o):
        self.n.on_orden(String(data=json.dumps(o)))

    def ciclos(self, segundos, avanza=False):
        """Corre el ciclo de control `segundos` del reloj ROS (a 20 Hz); el robot solo se mueve si `avanza`."""
        for _ in range(round(segundos / 0.05)):
            self.ns += 50 * 10**6
            self.poner_reloj()
            self.n.ciclo()
            if avanza:
                self.pose[0] += self.v[-1] * 0.05


@pytest.fixture
def banco():
    rclpy.init(args=ARGS)
    b = Banco()
    yield b
    b.n.destroy_node()
    rclpy.try_shutdown()


def test_falta_de_avance_real_se_detecta_a_los_3_s_del_reloj_ros_y_se_recupera(banco):
    """Bloqueado, pasa a sin_avance al superar `sin_avance_s` del reloj ROS, sigue mandando y luego se recupera."""
    assert banco.n.t_sin_avance == 3.0
    banco.orden(tipo='principal')
    banco.ciclos(0.05)                      # el primer ciclo toma la referencia de avance
    banco.ciclos(2.9)                       # manda avanzar y el robot no se mueve
    assert banco.n.estado == 'navegando' and banco.v[-1] == 0.25
    banco.ciclos(0.2)
    assert banco.n.estado == 'sin_avance' and banco.n.sin_avance > 3.0
    assert banco.v[-1] == 0.25              # sigue mandando: quien decide qué hacer es el coordinador
    banco.ciclos(0.5, avanza=True)
    assert banco.n.estado == 'navegando' and banco.n.sin_avance < 0.3


def test_el_reloj_de_pared_no_cuenta_si_el_reloj_ros_no_avanza(banco):
    """Con la simulación pausada o lenta pasa el umbral en reloj de pared, y no se declara sin_avance."""
    banco.orden(tipo='principal')
    banco.ciclos(0.05)
    time.sleep(banco.n.t_sin_avance + 0.2)
    banco.n.ciclo()                         # reloj ROS detenido
    banco.ciclos(0.1)                       # reloj ROS lento: 0.1 s en más de 3 s de pared
    assert banco.n.estado == 'navegando' and banco.n.sin_avance < 0.5


def test_pausa_reanudar_y_ruta_nueva_reinician_la_cuenta(banco):
    """La pausa no cuenta como falta de avance; `reanudar` y una ruta nueva empiezan la cuenta de nuevo."""
    banco.orden(tipo='principal')
    banco.ciclos(2.5)                       # bloqueado, todavía bajo el umbral
    banco.orden(tipo='pausa')
    banco.ciclos(5.0)
    assert banco.n.estado == 'pausa' and banco.v[-1] == 0.0 and len(banco.n.puntos) == 5
    banco.orden(tipo='reanudar')
    assert banco.n.estado == 'navegando'
    banco.ciclos(2.9)
    assert banco.n.estado == 'navegando'
    banco.ciclos(0.3)
    assert banco.n.estado == 'sin_avance'
    banco.orden(tipo='cruce', id='J1')
    assert banco.n.estado == 'navegando' and banco.n.orden == 'cruce:J1'
    banco.ciclos(2.9)
    assert banco.n.estado == 'navegando'
    banco.ciclos(0.3)
    assert banco.n.estado == 'sin_avance'


def test_manual_reenvia_el_mando_y_frena_si_deja_de_llegar(banco):
    """En manual deja su ruta, reenvía cmd_vel_manual y, a los 0.5 s del reloj ROS sin comandos, manda alto."""
    from geometry_msgs.msg import Twist
    banco.orden(tipo='principal')
    banco.ciclos(0.1)
    banco.orden(tipo='manual')
    banco.v.clear()
    banco.ciclos(1.0)
    assert banco.n.estado == 'manual' and banco.v == []      # ya no sigue la ruta
    t = Twist()
    t.linear.x = 0.2
    banco.n.on_manual(t)
    assert banco.v == [0.2]
    banco.ciclos(0.45)
    assert banco.v == [0.2]                                    # todavía dentro del margen
    banco.ciclos(0.1)
    assert banco.v == [0.2, 0.0]                               # hombre muerto: alto una sola vez
    banco.ciclos(1.0)
    assert banco.v == [0.2, 0.0]
    banco.orden(tipo='automatico')
    assert banco.n.estado == 'navegando' and not banco.n.manual


def test_fuera_de_manual_ignora_el_mando(banco):
    from geometry_msgs.msg import Twist
    t = Twist()
    t.linear.x = 0.2
    banco.n.on_manual(t)
    assert banco.v == []


@pytest.mark.parametrize('primera, segunda', [(signal.SIGINT, None), (signal.SIGTERM, None),
                                              (signal.SIGINT, signal.SIGINT), (signal.SIGTERM, signal.SIGINT)])
def test_la_senal_de_cierre_publica_un_twist_nulo_con_ros_activo(primera, segunda, monkeypatch):
    """`main()` atiende SIGINT y SIGTERM con ROS todavía activo; una segunda señal no corta el cierre."""
    publicados, manejadores, vueltas, acuses = [], [], [], []

    class Espia(navegador.Navegador):

        def __init__(self):
            super().__init__()
            manejadores.append(get_current_signal_handlers_options())
            self.pub.publish = self.publicar
            self.pub.wait_for_all_acked = lambda limite: acuses.append((len(publicados), limite.nanoseconds))

        def publicar(self, m):
            publicados.append((rclpy.ok(), m.linear.x, m.angular.z))
            if segunda is not None:             # como al cerrar un launch: llega otra señal a medio cierre
                os.kill(os.getpid(), segunda)

    def girar(nodo, timeout_sec=None):
        assert not vueltas, 'la señal no detuvo el ciclo de main()'
        vueltas.append(1)
        os.kill(os.getpid(), primera)

    monkeypatch.setattr(navegador, 'Navegador', Espia)
    monkeypatch.setattr(rclpy, 'spin_once', girar)
    monkeypatch.setattr(rclpy, 'spin', girar)
    previos = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    # Como en un proceso recién arrancado: `try_shutdown()` de las pruebas anteriores deja puestos los manejadores
    # de señales de rclpy, y esos invalidan el contexto en cuanto llega la señal.
    uninstall_signal_handlers()
    try:
        navegador.main(ARGS)
        al_salir = [signal.getsignal(s) for s in previos]
    finally:
        for s, previo in previos.items():
            signal.signal(s, previo)
        rclpy.try_shutdown()
    assert manejadores == [SignalHandlerOptions.NO]
    assert publicados == [(True, 0.0, 0.0)]
    assert acuses == [(1, 10**9)]           # tras publicar espera el acuse (hasta 1 s) antes de destruir el nodo
    assert al_salir == [signal.SIG_IGN, signal.SIG_IGN]     # si no, otra señal mata al proceso al finalizar Python
