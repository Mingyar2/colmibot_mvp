#!/usr/bin/env python3
"""Odometría ruedas + giroscopio (BMI270): TF odom -> base_footprint y nav_msgs/Odometry en odom_fusion.

Entradas: odom (ruedas) e imu. Por qué el giro sale del giroscopio: colmi_patrulla/README.md ("Por qué así").
"""
import math

import rclpy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class Odometria(Node):

    def __init__(self):
        super().__init__('odometria')
        p = self.declare_parameter
        ns = self.get_namespace().strip('/')
        pre = f'{ns}/' if ns else ''
        self.marco_odom = p('marco_odom', pre + 'odom').value
        self.marco_base = p('marco_base', pre + 'base_footprint').value
        self.usar_imu = p('usar_imu', True).value
        self.quieto_s = p('quieto_s', 2.0).value
        self.tol_desvio = p('tolerancia_desvio', 0.01).value          # rad/s (0.57 grados/s)
        self.tol_desvio_inicial = p('tolerancia_desvio_inicial', 0.05).value   # mientras se calibra por primera vez
        self.timeout_imu = p('timeout_imu', 0.3).value
        self.x = self.y = self.yaw = 0.0
        self.t_odom = None
        self.gz_acum = 0.0             # integral del giroscopio (ya sin desvio) desde la ultima odom
        self.t_imu = None
        self.desvio = 0.0
        self.n_desvio = 0
        self.t_quieto = None
        self.v_ruedas = self.w_ruedas = 0.0
        self.tf = tf2_ros.TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, 'odom_fusion', 10)
        self.pub_estado = self.create_publisher(String, 'odometria/estado', 10)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_timer(2.0, self.estado)
        self.get_logger().info(f'Odometria ruedas + IMU: {self.marco_odom} -> {self.marco_base} '
                               f'(IMU {"si" if self.usar_imu else "no"})')

    @staticmethod
    def t(stamp):
        return stamp.sec + 1e-9 * stamp.nanosec

    def on_imu(self, m):
        t = self.t(m.header.stamp)
        wz = m.angular_velocity.z
        quieto = abs(self.v_ruedas) < 1e-3 and abs(self.w_ruedas) < 1e-3
        if quieto:
            self.t_quieto = self.t_quieto or t
            tol = self.tol_desvio if self.n_desvio >= 100 else self.tol_desvio_inicial
            if t - self.t_quieto > self.quieto_s and abs(wz - self.desvio) < tol:
                self.n_desvio = min(self.n_desvio + 1, 500)              # promedio movil del desvio
                self.desvio += (wz - self.desvio) / self.n_desvio
        else:
            self.t_quieto = None
        if self.t_imu is not None and 0 < t - self.t_imu < 0.1:
            self.gz_acum += (wz - self.desvio) * (t - self.t_imu)
        self.t_imu = t

    def on_odom(self, m):
        t = self.t(m.header.stamp)
        self.v_ruedas, self.w_ruedas = m.twist.twist.linear.x, m.twist.twist.angular.z
        if self.t_odom is None:
            self.t_odom = t
            return
        dt = t - self.t_odom
        self.t_odom = t
        if dt <= 0 or dt > 0.5:
            self.gz_acum = 0.0
            return
        imu_vivo = self.usar_imu and self.t_imu is not None and abs(t - self.t_imu) < self.timeout_imu
        dyaw = self.gz_acum if imu_vivo else self.w_ruedas * dt
        self.gz_acum = 0.0
        ym = self.yaw + dyaw / 2
        self.x += self.v_ruedas * dt * math.cos(ym)
        self.y += self.v_ruedas * dt * math.sin(ym)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        tr = TransformStamped()
        tr.header.stamp = m.header.stamp
        tr.header.frame_id, tr.child_frame_id = self.marco_odom, self.marco_base
        tr.transform.translation.x, tr.transform.translation.y = self.x, self.y
        tr.transform.rotation.z, tr.transform.rotation.w = qz, qw
        self.tf.sendTransform(tr)
        o = Odometry()
        o.header = tr.header
        o.child_frame_id = self.marco_base
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x = self.v_ruedas
        o.twist.twist.angular.z = dyaw / dt
        self.pub.publish(o)

    def estado(self):
        vivo = self.t_imu is not None and self.t_odom is not None and abs(self.t_odom - self.t_imu) < self.timeout_imu
        self.pub_estado.publish(String(data=(
            f'{{"imu": {str(bool(self.usar_imu and vivo)).lower()}, '
            f'"desvio_gyro_deg_s": {math.degrees(self.desvio):.3f}, '
            f'"muestras_desvio": {self.n_desvio}}}')))


def main(args=None):
    rclpy.init(args=args)
    n = Odometria()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
