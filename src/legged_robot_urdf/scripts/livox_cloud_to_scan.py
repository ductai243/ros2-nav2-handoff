#!/usr/bin/env python3

import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, PointCloud2


class LivoxCloudToScan(Node):
    """Project a horizontal band of a Livox PointCloud2 into LaserScan."""

    def __init__(self):
        super().__init__('livox_cloud_to_scan')
        self.declare_parameter('min_height', -0.30)
        self.declare_parameter('max_height', 0.30)
        self.declare_parameter('range_min', 0.10)
        self.declare_parameter('range_max', 12.0)
        self.declare_parameter('angle_increment', 0.005)
        self.declare_parameter('scan_time', 0.10)

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.scan_pub = self.create_publisher(LaserScan, '/scan', sensor_qos)
        cloud_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/livox/points', self.cloud_callback, cloud_qos
        )
        self.get_logger().info('Livox PointCloud2 to LaserScan projection active.')

    def cloud_callback(self, cloud):
        offsets = {field.name: field.offset for field in cloud.fields}
        if not all(name in offsets for name in ('x', 'y', 'z')):
            self.get_logger().error('PointCloud2 has no x/y/z fields.')
            return

        min_height = float(self.get_parameter('min_height').value)
        max_height = float(self.get_parameter('max_height').value)
        range_min = float(self.get_parameter('range_min').value)
        range_max = float(self.get_parameter('range_max').value)
        increment = float(self.get_parameter('angle_increment').value)
        angle_min = -math.pi
        angle_max = math.pi
        sample_count = int(math.ceil((angle_max - angle_min) / increment))
        ranges = [math.inf] * sample_count
        endian = '>' if cloud.is_bigendian else '<'

        for row in range(cloud.height):
            row_start = row * cloud.row_step
            for column in range(cloud.width):
                start = row_start + column * cloud.point_step
                x = struct.unpack_from(endian + 'f', cloud.data, start + offsets['x'])[0]
                y = struct.unpack_from(endian + 'f', cloud.data, start + offsets['y'])[0]
                z = struct.unpack_from(endian + 'f', cloud.data, start + offsets['z'])[0]
                if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                    continue
                if z < min_height or z > max_height:
                    continue
                distance = math.hypot(x, y)
                if distance < range_min or distance > range_max:
                    continue
                index = int((math.atan2(y, x) - angle_min) / increment)
                if 0 <= index < sample_count and distance < ranges[index]:
                    ranges[index] = distance

        scan = LaserScan()
        scan.header = cloud.header
        scan.angle_min = angle_min
        scan.angle_max = angle_min + (sample_count - 1) * increment
        scan.angle_increment = increment
        scan.time_increment = 0.0
        scan.scan_time = float(self.get_parameter('scan_time').value)
        scan.range_min = range_min
        scan.range_max = range_max
        scan.ranges = ranges
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = LivoxCloudToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
