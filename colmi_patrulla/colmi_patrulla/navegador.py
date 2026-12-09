#!/usr/bin/env python3
"""Navegador por rutas de un COLMIBOT (en su namespace): obedece nav/orden y publica nav/estado.

Órdenes, estados y por qué gira en su lugar: colmi_patrulla/README.md.
"""
import json
import math
import signal

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String

from colmi_patrulla.geometria import angulo, yaw_de
from colmi_patrulla.rutas import Grafo


class Navegador(Node):

    def __init__(self):
        super().__init__('navegador')
        p = self.declare_parameter
        self.robot = p('robot', self.get_namespace().strip('/') or 'robot1').value
        self.grafo = Grafo(p('rutas', '').value)
        self.v_max = p('v_max', 0.25).value
        self.w_max = p('w_max', 0.8).value
        self.tol = p('tolerancia_m', 0.15).value
        self.t_sin_avance = p('sin_avance_s', 3.0).value
        self.giro_entrar = p('giro_entrar_rad', 0.25).value
        self.giro_salir = p('giro_salir_rad', 0.05).value
        self.w_avance = p('w_avance', 0.25).value
        # HOMBRE MUERTO del mando: si en manual dejan de llegar comandos (se cerro el tablero) -> alto
        self.manual_timeout = p('manual_timeout_s', 0.5).value
        self.t_manual, self.manual_frenado = 0.0, True
        self.girando = False
        salida = p('salida', 'cmd_vel_entrada').value
        self.marco_base = f'{self.robot}/base_footprint' if self.get_namespace() != '/' else 'base_footprint'
        self.marco_base = p('marco_base', self.marco_base).value

        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(Twist, salida, 10)
        self.pub_estado = self.create_publisher(String, 'nav/estado', 10)
        self.create_subscription(String, 'nav/orden', self.on_orden, 10)
        self.create_subscription(Twist, 'cmd_vel_manual', self.on_manual, 10)

        self.puntos, self.yaw_final, self.i = [], None, 0
        self.orden = None
        self.estado = 'libre'
        self.pausa = False
        self.manual = False
        self.mirar_yaw = None
        self.pose = None
        self.ref_avance = (None, self.ahora())
        self.sin_avance = 0.0
        self.create_timer(0.05, self.ciclo)
        self.create_timer(0.5, self.publicar_estado)
        self.get_logger().info(f'Navegador listo ({self.robot}): ordenes en {self.resolve_topic_name("nav/orden")}, '
                               f'salida {self.resolve_topic_name(salida)}')

    # -------------------------------------------------------------- ordenes
    def on_orden(self, msg):
        try:
            o = json.loads(msg.data)
            t = o.get('tipo')
        except (ValueError, AttributeError):
            self.get_logger().warn(f'orden invalida: {msg.data!r}')
            return
        if t == 'pausa':
            self.pausa = True
        elif t == 'reanudar':
            self.pausa = False
            self.ref_avance = (None, self.ahora())
            self.cambiar('mirando' if self.mirar_yaw is not None else 'navegando' if self.puntos else 'libre')
        elif t == 'manual':
            self.manual = True
        elif t == 'automatico':
            self.manual = False
            self.ref_avance = (None, self.ahora())
            self.pub.publish(Twist())
            self.cambiar('navegando' if self.puntos else 'libre')
        elif t == 'mirar':
            try:
                self.mirar_yaw = float(o['yaw'])
            except (KeyError, TypeError, ValueError):
                self.get_logger().warn(f'orden mirar sin yaw: {msg.data!r}')
                return
            self.cambiar('mirando')
        elif t == 'fin_mirar':
            self.mirar_yaw = None
            self.ref_avance = (None, self.ahora())
            self.pub.publish(Twist())
            self.cambiar('navegando' if self.puntos else 'libre')
        elif t == 'detener':
            self.puntos, self.orden, self.mirar_yaw, self.pausa = [], None, None, False
            self.pub.publish(Twist())
            self.cambiar('libre')
        else:
            pose = self.leer_pose()
            if pose is None:
                self.get_logger().warn('sin pose (TF world -> base): no se puede planear')
                return
            try:
                if t == 'puntos':
                    pts, yaw = [tuple(map(float, q)) for q in o['puntos']], o.get('yaw')
                    nombre = 'puntos'
                else:
                    nombre = {'principal': 'principal', 'base': 'base'}.get(t) or \
                        (o['id'] if t == 'secundario' else f"cruce:{o['id']}")
                    pts, yaw = self.grafo.ruta(nombre, self.robot, pose[0], pose[1], o.get('hasta'))
            except (KeyError, ValueError) as e:
                self.get_logger().warn(f'orden {o}: {e}')
                return
            self.puntos, self.yaw_final, self.i, self.orden = pts, yaw, 0, nombre
            self.pausa, self.mirar_yaw = False, None          # una ruta nueva es "ve"
            self.ref_avance = (None, self.ahora())
            self.get_logger().info(f'Orden {nombre}: {len(pts)} puntos -> ' +
                                   ' '.join(f'({x:.1f},{y:.1f})' for x, y in pts))
            self.cambiar('navegando')

    def on_manual(self, msg):
        if self.manual:
            self.pub.publish(msg)
            # un cero ya es un alto: no hace falta que el hombre muerto vuelva a frenar (ni que lo anote)
            self.t_manual, self.manual_frenado = self.ahora(), not (msg.linear.x or msg.angular.z)

    # -------------------------------------------------------------- control
    def leer_pose(self):
        try:
            t = self.buf.lookup_transform('world', self.marco_base, Time())
        except tf2_ros.TransformException:
            return None
        yaw = yaw_de(t.transform.rotation)
        return t.transform.translation.x, t.transform.translation.y, yaw

    def cambiar(self, estado):
        if estado != self.estado:
            self.estado = estado
            self.publicar_estado()

    def ciclo(self):
        self.pose = self.leer_pose()
        if self.manual:
            self.cambiar('manual')
            if not self.manual_frenado and self.ahora() - self.t_manual > self.manual_timeout:
                self.pub.publish(Twist())       # el guardian repetiria el ultimo comando del mando para siempre
                self.manual_frenado = True
                self.get_logger().warn(f'manual: {self.manual_timeout} s sin comandos del mando -> ALTO')
            return
        if self.pausa and (self.puntos or self.mirar_yaw is not None):
            self.pub.publish(Twist())
            self.cambiar('pausa')
            return
        if self.pose is None:
            return
        if self.mirar_yaw is not None:
            self.mirar(self.pose[2])
            return
        if not self.puntos:
            return
        x, y, yaw = self.pose
        cmd = Twist()
        if self.i < len(self.puntos):
            tx, ty = self.puntos[self.i]
            d = math.hypot(tx - x, ty - y)
            if d < self.tol:
                self.i += 1
                return
            err = angulo(math.atan2(ty - y, tx - x) - yaw)
            if abs(err) > self.giro_entrar:
                self.girando = True
            elif abs(err) < self.giro_salir:
                self.girando = False
            if self.girando:
                w = 1.5 * err
                cmd.angular.z = math.copysign(max(0.15, min(self.w_max, abs(w))), w)   # minimo para no atorarse
            else:
                cmd.linear.x = min(self.v_max, 0.6 * d + 0.05)
                cmd.angular.z = max(-self.w_avance, min(self.w_avance, 1.5 * err))
            self.vigilar_avance(x, y, cmd)
        elif self.yaw_final is not None and abs(angulo(self.yaw_final - yaw)) > 0.05:
            err = angulo(self.yaw_final - yaw)
            cmd.angular.z = max(-self.w_max, min(self.w_max, 1.5 * err))
        else:
            self.pub.publish(Twist())
            self.get_logger().info(f'Llego: {self.orden} ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)')
            self.puntos, self.sin_avance = [], 0.0
            self.cambiar('llego')
            return
        self.pub.publish(cmd)

    def mirar(self, yaw):
        err = angulo(self.mirar_yaw - yaw)
        cmd = Twist()
        if abs(err) > 0.05:
            cmd.angular.z = math.copysign(max(0.15, min(self.w_max, abs(1.5 * err))), err)
            self.cambiar('mirando')
        else:
            self.cambiar('observando')
        self.pub.publish(cmd)

    def ahora(self):
        """Segundos del reloj ROS del nodo: con use_sim_time es el tiempo simulado, nunca el reloj de pared."""
        return self.get_clock().now().nanoseconds * 1e-9

    def vigilar_avance(self, x, y, cmd):
        """Si manda avanzar y en `sin_avance_s` no se movio 5 cm (el guardian lo detuvo o algo lo bloquea)."""
        ref, t0 = self.ref_avance
        ahora = self.ahora()
        if cmd.linear.x < 0.03 or ref is None or math.hypot(x - ref[0], y - ref[1]) > 0.05:
            self.ref_avance = ((x, y), ahora)
            self.sin_avance = 0.0
            if self.estado == 'sin_avance':
                self.cambiar('navegando')
            return
        self.sin_avance = ahora - t0
        if self.sin_avance > self.t_sin_avance:
            self.cambiar('sin_avance')

    def publicar_estado(self):
        x, y, yaw = self.pose if self.pose else (None, None, None)
        e = {'robot': self.robot, 'estado': self.estado, 'orden': self.orden, 'pausa': self.pausa,
             'manual': self.manual,
             'punto': self.i, 'n_puntos': len(self.puntos), 'sin_avance_s': round(self.sin_avance, 1)}
        if x is not None:
            e.update(x=round(x, 2), y=round(y, 2), yaw=round(yaw, 3), tramo=self.grafo.tramo_de(x))
        self.pub_estado.publish(String(data=json.dumps(e)))


def main(args=None):
    # Sin el manejador de senales de rclpy (como el guardian): SIGINT (Ctrl+C) y SIGTERM (kill) solo piden salir del
    # ciclo, y asi el Twist nulo se publica con ROS todavia activo. Al cerrar un launch llegan dos senales (Ctrl+C va
    # a todo el grupo y ros2 launch ademas la reenvia): la segunda no debe cortar el cierre.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    cerrar = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda signum, frame: cerrar.append(signum))
    n = Navegador()
    try:
        # spin_once con timeout (no spin): con use_sim_time y sin /clock los timers no disparan, spin() no regresa
        # y la senal no se atenderia.
        while rclpy.ok() and not cerrar:
            rclpy.spin_once(n, timeout_sec=0.1)
    finally:
        for s in (signal.SIGINT, signal.SIGTERM):
            signal.signal(s, signal.SIG_IGN)            # ya esta cerrando: otra senal no debe matar el proceso
        if rclpy.ok():
            n.pub.publish(Twist())
            n.pub.wait_for_all_acked(Duration(seconds=1.0))     # sin esperar, destruir el nodo puede perder el mensaje
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
