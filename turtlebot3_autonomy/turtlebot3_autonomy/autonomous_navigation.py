#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import math

class AdvancedNavigation(Node):
    def __init__(self):
        super().__init__('advanced_navigation')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.goal_x = 3.0
        self.goal_y = 1.0

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.front_distance = 1.0

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info(f'Advanced Navigation initialized. Target: ({self.goal_x}, {self.goal_y})')

    def euler_from_quaternion(self, x, y, z, w):
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        return math.atan2(t3, t4)

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.current_yaw = self.euler_from_quaternion(q.x, q.y, q.z, q.w)

    def scan_callback(self, msg):
        front_angles = msg.ranges[:15] + msg.ranges[-15:]
        valid_ranges = [r for r in front_angles if 0.1 < r < 10.0]
        if valid_ranges:
            self.front_distance = min(valid_ranges)
        else:
            self.front_distance = 1.0

    def control_loop(self):
        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()

        distance_to_goal = math.sqrt((self.goal_x - self.current_x)**2 + (self.goal_y - self.current_y)**2)

        if distance_to_goal < 0.2:
            self.get_logger().info('Mission Complete: Goal Reached! Halting.')
            twist.twist.linear.x = 0.0
            twist.twist.angular.z = 0.0
            self.cmd_pub.publish(twist)
            return

        if self.front_distance < 0.3:
            self.get_logger().info(f'Hazard Detected ({self.front_distance:.2f}m). Executing evasion.')
            twist.twist.linear.x = 0.0
            twist.twist.angular.z = 0.5
            
        else:
            angle_to_goal = math.atan2(self.goal_y - self.current_y, self.goal_x - self.current_x)
            angle_error = angle_to_goal - self.current_yaw

            while angle_error > math.pi: angle_error -= 2.0 * math.pi
            while angle_error < -math.pi: angle_error += 2.0 * math.pi

            if abs(angle_error) > 0.1:
                self.get_logger().info('Adjusting heading toward goal...')
                twist.twist.linear.x = 0.05
                twist.twist.angular.z = 0.5 * angle_error
            else:
                self.get_logger().info('Path clear. Progressing vector to goal.')
                twist.twist.linear.x = 0.2
                twist.twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = AdvancedNavigation()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
