"""Convierte cmd_vel en comandos seriales para el firmware comibot_twist."""
import math
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def trama_velocidad(v, w):
    """Genera una línea v,w y rechaza valores que el firmware no debe aplicar."""
    if not math.isfinite(v) or not math.isfinite(w):
        raise ValueError('La velocidad lineal y angular deben ser finitas')
    return f'{v:.4f},{w:.4f}\n'.encode('ascii')


class ComandoVelocidad:
    """Conserva el último comando válido y lo sustituye por cero al caducar."""

    def __init__(self, caducidad):
        if caducidad <= 0:
            raise ValueError('La caducidad del comando debe ser positiva')
        self.caducidad = caducidad
        self.recibido_en = None
        self.v = 0.0
        self.w = 0.0

    def actualizar(self, v, w, ahora):
        if not math.isfinite(v) or not math.isfinite(w):
            raise ValueError('La velocidad lineal y angular deben ser finitas')
        self.v = v
        self.w = w
        self.recibido_en = ahora

    def vigente(self, ahora):
        if self.recibido_en is None or ahora - self.recibido_en >= self.caducidad:
            return 0.0, 0.0
        return self.v, self.w


class SerialBridge(Node):
    """Reenvía periódicamente cmd_vel para mantener informado al watchdog del ESP32."""

    def __init__(self, **kwargs):
        super().__init__('esp32_bridge', **kwargs)
        puerto = self.declare_parameter('puerto', '/dev/ttyUSB0').value
        baudios = self.declare_parameter('baudios', 115200).value
        frecuencia = self.declare_parameter('frecuencia_hz', 20.0).value
        caducidad = self.declare_parameter('caducidad_comando', 0.5).value
        if frecuencia <= 0:
            raise ValueError('La frecuencia de reenvío debe ser positiva')
        self.comando = ComandoVelocidad(caducidad)
        self.serie = serial.Serial(puerto, baudios, timeout=0, write_timeout=0.2)
        self.subscription = self.create_subscription(Twist, 'cmd_vel', self.recibir_velocidad, 1)
        self.timer = self.create_timer(1.0 / frecuencia, self.reenviar)
        self.get_logger().info(f'Puerto abierto: {puerto} a {baudios} baudios; cmd_vel relativo al namespace')

    def recibir_velocidad(self, msg):
        try:
            self.comando.actualizar(msg.linear.x, msg.angular.z, time.monotonic())
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        self.serie.write(trama_velocidad(self.comando.v, self.comando.w))

    def reenviar(self):
        v, w = self.comando.vigente(time.monotonic())
        self.serie.write(trama_velocidad(v, w))

    def detener(self):
        if self.serie.is_open:
            try:
                self.serie.write(trama_velocidad(0.0, 0.0))
                self.serie.flush()
            finally:
                self.serie.close()


def main(args=None):
    rclpy.init(args=args)
    nodo = None
    try:
        nodo = SerialBridge()
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (serial.SerialException, OSError, ValueError) as error:
        raise SystemExit(f'Error de comunicación serial: {error}')
    finally:
        if nodo is not None:
            try:
                nodo.detener()
            except (serial.SerialException, OSError):
                pass
            nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
