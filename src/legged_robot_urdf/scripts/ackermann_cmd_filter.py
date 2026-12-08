#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class AckermannCommandFilter(Node):
    def __init__(self):
        super().__init__('ackermann_cmd_filter')
        self.declare_parameter('minimum_turning_speed', 0.05)
        self.minimum_turning_speed = float(
            self.get_parameter('minimum_turning_speed').value
        )
        self.publisher = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.create_subscription(Twist, '/cmd_vel', self._filter_command, 10)
        self.get_logger().info(
            'Ackermann command filter active: in-place turns are disabled '
            f'below {self.minimum_turning_speed:.2f} m/s.'
        )

    def _filter_command(self, command):
        safe_command = Twist()
        safe_command.linear.x = command.linear.x
        safe_command.linear.y = command.linear.y
        safe_command.linear.z = command.linear.z
        safe_command.angular.x = command.angular.x
        safe_command.angular.y = command.angular.y
        safe_command.angular.z = command.angular.z

        if abs(safe_command.linear.x) < self.minimum_turning_speed:
            safe_command.angular.z = 0.0

        self.publisher.publish(safe_command)


def main(args=None):
    rclpy.init(args=args)
    node = AckermannCommandFilter()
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
