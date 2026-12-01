#!/usr/bin/env python3
"""Simula los 3 TOF VL53L0X: reparte el lidar en abanico tof/scan en tof/{frente,izq,der} (sensor_msgs/Range).

Range = la distancia mínima válida de cada cono (+inf si no hay nada). Detalles: colmi_sim/README.md.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range

MEDIO_CONO = math.radians(12.5)
CONOS = {'frente': 0.0, 'izq': math.radians(30), 'der': math.radians(-30)}


class TofSim(Node):

    def __init__(self):
        super().__init__('tof_sim')
        self.pubs = {n: self.create_publisher(Range, f'tof/{n}', 10) for n in CONOS}
        self.create_subscription(LaserScan, 'tof/scan', self.on_scan, qos_profile_sensor_data)
        self.indices = None
        self.get_logger().info(f'TOF simulados desde {self.resolve_topic_name("tof/scan")}: '
                               + ', '.join(self.resolve_topic_name('tof/' + n) for n in CONOS))

    def on_scan(self, m):
        if self.indices is None or self.indices[0] != len(m.ranges):
            nh = int(round((m.angle_max - m.angle_min) / m.angle_increment)) + 1 if m.angle_increment else len(m.ranges)
            ang = [m.angle_min + (i % nh) * m.angle_increment for i in range(len(m.ranges))]
            self.indices = (len(m.ranges), {n: [i for i, a in enumerate(ang) if abs(a - c) <= MEDIO_CONO + 1e-6]
                                            for n, c in CONOS.items()})
        for n, idx in self.indices[1].items():
            validos = [m.ranges[i] for i in idx
                       if math.isfinite(m.ranges[i]) and m.range_min <= m.ranges[i] <= m.range_max]
            r = Range()
            r.header = m.header
            r.header.frame_id = m.header.frame_id.replace('tof_frente_link', f'tof_{n}_link')
            r.radiation_type = Range.INFRARED
            r.field_of_view = 2 * MEDIO_CONO
            r.min_range, r.max_range = m.range_min, m.range_max
            r.range = min(validos) if validos else math.inf
            self.pubs[n].publish(r)


def main(args=None):
    rclpy.init(args=args)
    n = TofSim()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
