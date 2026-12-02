"""Geometría del plano sin ROS: ángulos y orientación. La usan navegador y coordinador."""
import math


def angulo(a):
    """Ángulo normalizado a (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_de(q):
    """Yaw (giro en z) de un cuaternión con atributos x, y, z, w.

    Sirve con geometry_msgs/Quaternion o similar.
    """
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
