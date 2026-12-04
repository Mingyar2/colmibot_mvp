#!/usr/bin/env python3
"""Guardián: entre el navegador y las llantas (cmd_vel_entrada -> cmd_vel); frena con los TOF y la visión.

Estados, umbrales y fusión cámara + TOF: colmi_vision/README.md.
"""
import json
import signal

import math

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import String


class Guardian(Node):

    def __init__(self):
        super().__init__('guardian')
        p = self.declare_parameter
        self.distancia_alto = p('distancia_alto', 0.5).value
        self.distancia_alerta = p('distancia_alerta', 1.0).value
        self.timeout_vision = p('timeout_vision', 0.5).value
        self.factor_minimo = p('factor_minimo', 0.1).value   # < 10 % de velocidad -> alto total
        frecuencia = p('frecuencia', 20.0).value
        lado = (p('tof_alto_lado', 0.20).value, p('tof_reduce_lado', 0.35).value)
        self.tof_limites = {'frente': (p('tof_alto_frente', 0.25).value, p('tof_reduce_frente', 0.60).value),
                            'izq': lado, 'der': lado}
        self.timeout_tof = p('timeout_tof', 0.5).value
        self.margen_confirmar = p('margen_confirmar_tof', 0.4).value   # vision a d m: algun TOF debe ver <= d + esto
        # sin comandos de entrada por timeout_cmd s -> se repite ALTO, no el ultimo comando (si el navegador o el mando
        # se caen, el robot no sigue solo). 0 = repetir siempre el ultimo (comportamiento anterior)
        self.timeout_cmd = p('timeout_cmd', 1.0).value
        self.t_cmd = None
        self.avisado_sin_cmd = False
        self.avisado_sin_confirmar = False
        self.tof = {}                     # nombre -> (distancia, hora); se exigen los tres desde el arranque
        for n in self.tof_limites:
            self.create_subscription(Range, f'tof/{n}', lambda m, n=n: self.on_tof(n, m), 10)

        self.ultimo_cmd = None
        self.mas_cercano = None          # distancia del obstaculo mas cercano en el camino
        self.t_vision = None             # hora del ultimo mensaje de vision
        self.vision_invalida = None      # por que el ultimo mensaje de vision no sirve (None = sirve)
        self.estado = None

        self.create_subscription(Twist, 'cmd_vel_entrada', self.on_cmd, 10)
        # vision/objetos (detector_yolo): usa confirmada, en_camino y distancia_m; los objetos FIJOS (rack, maquina,
        # mesa) ya vienen con en_camino=false
        self.create_subscription(String, p('topico_vision', 'vision/objetos').value, self.on_det, 10)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_estado = self.create_publisher(String, 'guardian/estado', 10)
        self.create_timer(1.0 / frecuencia, self.tick)
        # el estado tambien se REPITE cada segundo (no solo al cambiar): quien se conecta tarde o pierde mensajes
        # (WiFi caido) lo recupera en <= 1 s. Los que miden "cuanto lleva LIBRE/DETENIDO" cuentan desde el PRIMER
        # mensaje
        self.texto_estado = None
        self.create_timer(1.0, self.repetir_estado)
        self.get_logger().info(
            f'Guardian listo: {self.resolve_topic_name("cmd_vel_entrada")} -> {self.resolve_topic_name("cmd_vel")}  '
            f'(alto < {self.distancia_alto} m, reduce < {self.distancia_alerta} m)')

    def on_cmd(self, msg):
        self.ultimo_cmd = msg
        self.t_cmd = self.get_clock().now()
        self.avisado_sin_cmd = False

    def on_tof(self, n, msg):
        self.tof[n] = (msg.range, self.get_clock().now())

    def falla_tof(self, ahora):
        """Por que no se puede confiar en los TOF (None si los tres estan bien).

        Se exigen los tres: uno que no ha publicado desde el arranque, que dejo de publicar o que manda una
        lectura invalida (NaN, negativa o -inf) bloquea el avance. +inf es valido: no hay nada enfrente.
        """
        for n in self.tof_limites:
            if n not in self.tof:
                return f'{n} no ha publicado'
            r, t = self.tof[n]
            if (ahora - t).nanoseconds * 1e-9 > self.timeout_tof:
                return f'{n} dejo de publicar'
            if math.isnan(r) or r < 0:
                return f'{n} lectura invalida ({r})'
        return None

    def factor_tof(self):
        """(factor 0..1, detalle) segun los TOF, ya revisados con falla_tof. 0 = alto."""
        factor, detalle = 1.0, ''
        for n, (alto, reduce) in self.tof_limites.items():
            r = self.tof[n][0]
            if r >= reduce:
                continue
            f = max(0.0, (r - alto) / (reduce - alto))
            if f < factor:
                factor, detalle = f, f'TOF {n} a {r:.2f} m'
        return factor, detalle

    def tof_confirma(self, d):
        """True si algun TOF ve algo a <= d + margen (los tres ya estan revisados con falla_tof)."""
        return any(r <= d + self.margen_confirmar for r, _ in self.tof.values())

    def on_det(self, msg):
        """Un mensaje que no se entiende no tira el nodo: bloquea el avance hasta que llegue uno valido."""
        self.t_vision = self.get_clock().now()
        try:
            objetos = json.loads(msg.data)
            if not isinstance(objetos, list) or not all(isinstance(o, dict) for o in objetos):
                raise ValueError('no es una lista de objetos')
            # confirmada y en_camino deben venir en cada objeto y ser booleanos: sin esto un objeto vacio ([{}])
            # contaria como "nada en el camino" y soltaria a un robot detenido
            for o in objetos:
                for campo in ('confirmada', 'en_camino'):
                    if not isinstance(o.get(campo), bool):
                        raise ValueError(f'{campo} falta o no es booleano en {o}')
            en_camino = [o.get('distancia_m') for o in objetos if o['confirmada'] and o['en_camino']]
            if not all(isinstance(d, (int, float)) and not isinstance(d, bool) and math.isfinite(d) and d >= 0
                       for d in en_camino):
                raise ValueError(f'distancia invalida en {en_camino}')
        # json.JSONDecodeError tambien es ValueError; OverflowError: un entero enorme (1e400 escrito sin punto)
        # no cabe en float y math.isfinite lo lanza
        except (ValueError, OverflowError) as e:
            if self.vision_invalida is None:
                self.get_logger().warn(f'vision/objetos invalido, avance bloqueado: {e}')
            self.vision_invalida = str(e)
            self.mas_cercano = None
            return
        self.vision_invalida = None
        self.mas_cercano = min(en_camino) if en_camino else None

    def cambiar_estado(self, nuevo, detalle=''):
        if nuevo != self.estado:
            self.estado = nuevo
            texto = f'{nuevo}{": " + detalle if detalle else ""}'
            self.texto_estado = texto
            self.pub_estado.publish(String(data=texto))
            # Dos llamadas separadas: rclpy no permite cambiar la severidad en la misma linea
            if nuevo == 'LIBRE':
                self.get_logger().info(texto)
            else:
                self.get_logger().warn(texto)

    def repetir_estado(self):
        if self.texto_estado is not None:
            self.pub_estado.publish(String(data=self.texto_estado))

    def detener(self):
        self.pub_cmd.publish(Twist())

    def tick(self):
        # Falla segura: si algo truena dentro del guardian, se manda ALTO en vez de
        # quedarse callado (Gazebo/DiffDrive repetiria el ultimo comando para siempre).
        try:
            self.filtrar()
        except Exception as e:  # noqa: BLE001
            self.detener()
            self.get_logger().error(f'Error en guardian, robot detenido: {e!r}')

    def filtrar(self):
        if self.ultimo_cmd is None:
            return
        cmd = Twist()
        cmd.linear.x = self.ultimo_cmd.linear.x
        cmd.angular.z = self.ultimo_cmd.angular.z

        ahora = self.get_clock().now()
        if self.timeout_cmd > 0 and (ahora - self.t_cmd).nanoseconds * 1e-9 > self.timeout_cmd:
            cmd = Twist()
            if not self.avisado_sin_cmd and (self.ultimo_cmd.linear.x or self.ultimo_cmd.angular.z):
                self.get_logger().warn(f'{self.timeout_cmd} s sin comandos de entrada: ALTO')
            self.avisado_sin_cmd = True
        vision_viva = (self.t_vision is not None and
                       (ahora - self.t_vision).nanoseconds * 1e-9 < self.timeout_vision)
        d = self.mas_cercano

        falla_tof = self.falla_tof(ahora)
        if not vision_viva:
            factor = 0.0
            self.cambiar_estado('SIN VISION', 'no llegan detecciones, avance bloqueado')
        elif self.vision_invalida is not None:
            factor = 0.0
            self.cambiar_estado('SIN VISION', 'datos invalidos de vision, avance bloqueado')
        elif falla_tof:
            factor = 0.0
            self.cambiar_estado('SIN TOF', f'{falla_tof}, avance bloqueado')
        else:
            f_tof, det_tof = self.factor_tof()
            factor, detalle = 1.0, ''
            if d is not None and d < self.distancia_alerta and not self.tof_confirma(d):
                # La camara (YOLO) puede ALUCINAR: medido 2026-11-18, "carrito 74 %" con una caja de todo el ancho
                # sobre el piso frente a un muro, persistente -> el robot se quedaba detenido para siempre con los
                # TOF en inf. Cerca (< distancia_alerta) los TOF cubren el frente: si ninguno ve algo a esa
                # distancia, no es un objeto fisico.
                if not self.avisado_sin_confirmar:
                    self.get_logger().warn(f'vision dice obstaculo a {d:.2f} m pero ningun TOF lo ve: se ignora')
                    self.avisado_sin_confirmar = True
                d = None
            elif d is None:
                self.avisado_sin_confirmar = False
            if d is not None and d < self.distancia_alerta:
                # 0 en distancia_alto ... 1 en distancia_alerta
                factor = (d - self.distancia_alto) / (self.distancia_alerta - self.distancia_alto)
                detalle = f'obstaculo en el camino a {d:.2f} m'
            if f_tof < factor:
                factor, detalle = f_tof, det_tof
            # Histeresis: si ya estaba DETENIDO, no se suelta hasta que la velocidad permitida pase de 25 %
            # (sin esto el ruido del TOF, +-1 cm, lo hace titubear entre REDUCIENDO y DETENIDO junto al umbral)
            if self.estado == 'DETENIDO' and factor < self.factor_minimo + 0.15:
                factor = 0.0
            if factor >= 1.0:
                self.cambiar_estado('LIBRE')
            elif factor < self.factor_minimo:
                # Sin este corte el robot se acercaria cada vez mas lento sin llegar nunca a 0
                factor = 0.0
                self.cambiar_estado('DETENIDO', detalle)
            else:
                self.cambiar_estado('REDUCIENDO', detalle)

        if cmd.linear.x > 0.0:          # solo se limita el avance
            cmd.linear.x *= factor
        self.pub_cmd.publish(cmd)


def _terminar(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # Sin el manejador de senales de rclpy: asi Ctrl+C llega como KeyboardInterrupt con
    # ROS todavia activo y alcanzamos a publicar el ALTO antes de cerrar.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _terminar)   # 'kill' normal tambien manda ALTO
    nodo = Guardian()
    try:
        # spin_once con timeout (no spin): con use_sim_time y Gazebo ya cerrado no llega /clock, los timers no
        # disparan y spin() se queda bloqueado en C para siempre -> Ctrl+C/SIGTERM nunca se atendian.
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # Al cerrar el guardian se manda ALTO para que el robot no siga con el ultimo comando
        if rclpy.ok():
            nodo.detener()
            nodo.get_logger().info('Guardian cerrado: robot detenido')
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
