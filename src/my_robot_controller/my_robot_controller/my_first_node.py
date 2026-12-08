#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose


class TurtleWaypointController(Node):
    def __init__(self):
        super().__init__("turtle_waypoint_controller")

        self.pose = None

        # Danh sách waypoint: (x, y)
        self.waypoints = [
            (2.0, 2.0),
            (8.0, 2.0),
            (8.0, 8.0),
            (2.0, 8.0),
            (5.5, 5.5),
        ]

        self.current_index = 0

        self.kp_linear = 1.5
        self.kp_angular = 6.0

        self.max_linear_speed = 2.0
        self.max_angular_speed = 4.0

        self.goal_tolerance = 0.15

        self.cmd_vel_pub = self.create_publisher(
            Twist,
            "/turtle1/cmd_vel",
            10
        )

        self.pose_sub = self.create_subscription(
            Pose,
            "/turtle1/pose",
            self.pose_callback,
            10
        )

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info("Turtle waypoint controller started.")

    def pose_callback(self, msg):
        self.pose = msg

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def stop_turtle(self):
        msg = Twist()
        self.cmd_vel_pub.publish(msg)

    def control_loop(self):
        if self.pose is None:
            return

        if self.current_index >= len(self.waypoints):
            self.stop_turtle()
            return

        target_x, target_y = self.waypoints[self.current_index]

        dx = target_x - self.pose.x
        dy = target_y - self.pose.y

        distance = math.sqrt(dx * dx + dy * dy)
        target_angle = math.atan2(dy, dx)
        angle_error = self.normalize_angle(target_angle - self.pose.theta)

        msg = Twist()

        if distance < self.goal_tolerance:
            self.get_logger().info(
                f"Reached waypoint {self.current_index + 1}: "
                f"({target_x:.2f}, {target_y:.2f})"
            )
            self.current_index += 1
            self.stop_turtle()
            return

        # Nếu lệch góc nhiều thì ưu tiên quay trước
        if abs(angle_error) > 0.4:
            msg.linear.x = 0.0
        else:
            msg.linear.x = self.kp_linear * distance

        msg.angular.z = self.kp_angular * angle_error

        msg.linear.x = min(msg.linear.x, self.max_linear_speed)
        msg.angular.z = max(
            min(msg.angular.z, self.max_angular_speed),
            -self.max_angular_speed
        )

        self.cmd_vel_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = TurtleWaypointController()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()