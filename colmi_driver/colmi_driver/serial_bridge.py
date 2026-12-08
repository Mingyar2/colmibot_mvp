"""Convierte cmd_vel en comandos seriales para el firmware comibot_twist."""
import math
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Range

VELOCIDAD_LINEAL_MAXIMA = 0.5
SEPARACION_RUEDAS = 0.22
VELOCIDAD_ANGULAR_MAXIMA = 2.0 * VELOCIDAD_LINEAL_MAXIMA / SEPARACION_RUEDAS
CADUCIDAD_MAXIMA = 0.5


def acotar_velocidades(v, w):
    """Rechaza valores no finitos y limita la escala de movimiento en ambos signos."""
    if not math.isfinite(v) or not math.isfinite(w):
        raise ValueError('La velocidad lineal y angular deben ser finitas')
    v = max(-VELOCIDAD_LINEAL_MAXIMA, min(VELOCIDAD_LINEAL_MAXIMA, v))
    w = max(-VELOCIDAD_ANGULAR_MAXIMA, min(VELOCIDAD_ANGULAR_MAXIMA, w))
    return v, w


def trama_velocidad(v, w):
    """Genera una línea v,w validada y acotada para el firmware."""
    v, w = acotar_velocidades(v, w)
    return f'{v:.4f},{w:.4f}\n'.encode('ascii')


def distancia_tof_m(linea):
    """Convierte TOF,<mm>; None para otros mensajes y NaN para lectura inválida."""
    if not linea.startswith('TOF,'):
        return None
    try:
        milimetros = float(linea[4:].strip())
    except ValueError:
        return math.nan
    return milimetros / 1000.0 if math.isfinite(milimetros) and 0 <= milimetros <= 2000 else math.nan


class ComandoVelocidad:
    """Conserva el último comando válido y lo sustituye por cero al caducar o ser inválido."""

    def __init__(self, caducidad):
        if not math.isfinite(caducidad) or not 0 < caducidad <= CADUCIDAD_MAXIMA:
            raise ValueError('La caducidad debe ser finita, positiva y no mayor que 0.5 s')
        self.caducidad = caducidad
        self.recibido_en = None
        self.v = 0.0
        self.w = 0.0

    def actualizar(self, v, w, ahora):
        try:
            self.v, self.w = acotar_velocidades(v, w)
        except ValueError:
            self.reiniciar()
            raise
        self.recibido_en = ahora

    def reiniciar(self):
        self.recibido_en = None
        self.v = 0.0
        self.w = 0.0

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
        caducidad = self.declare_parameter('caducidad_comando', CADUCIDAD_MAXIMA).value
        if not math.isfinite(frecuencia) or frecuencia <= 0:
            raise ValueError('La frecuencia de reenvío debe ser finita y positiva')
        self.comando = ComandoVelocidad(caducidad)
        self.publicar_tof = self.declare_parameter('publicar_tof', True).value
        self.buffer_serial = bytearray()
        self.pub_tof = self.create_publisher(Range, 'tof/frente', 10) if self.publicar_tof else None
        self.serie = serial.Serial(puerto, baudios, timeout=0, write_timeout=0.2)
        self.subscription = self.create_subscription(Twist, 'cmd_vel', self.recibir_velocidad, 1)
        self.reloj_monotonico = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / frecuencia, self.reenviar, clock=self.reloj_monotonico)
        self.get_logger().info(f'Puerto abierto: {puerto} a {baudios} baudios; cmd_vel relativo al namespace')

    def recibir_velocidad(self, msg):
        try:
            self.comando.actualizar(msg.linear.x, msg.angular.z, time.monotonic())
        except ValueError as error:
            self.serie.write(trama_velocidad(0.0, 0.0))
            self.get_logger().warning(f'{error}; se envio paro inmediato')
            return
        self.serie.write(trama_velocidad(self.comando.v, self.comando.w))

    def reenviar(self):
        v, w = self.comando.vigente(time.monotonic())
        self.serie.write(trama_velocidad(v, w))
        self.leer_telemetria()

    def leer_telemetria(self):
        if not self.publicar_tof:
            return
        disponibles = min(self.serie.in_waiting, 256)
        if disponibles:
            self.buffer_serial.extend(self.serie.read(disponibles))
        if len(self.buffer_serial) > 512:
            del self.buffer_serial[:-64]
        while b'\n' in self.buffer_serial:
            linea, _, resto = self.buffer_serial.partition(b'\n')
            self.buffer_serial = bytearray(resto)
            distancia = distancia_tof_m(linea.decode('ascii', errors='ignore').strip())
            if distancia is not None:
                self.publicar_distancia(distancia)

    def publicar_distancia(self, distancia):
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        robot = self.get_namespace().strip('/')
        msg.header.frame_id = f'{robot}/tof_frente_link' if robot else 'tof_frente_link'
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = math.radians(25.0)
        msg.min_range = 0.03
        msg.max_range = 2.0
        msg.range = distancia if msg.min_range <= distancia <= msg.max_range else math.nan
        self.pub_tof.publish(msg)

    def detener(self):
        self.comando.reiniciar()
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
