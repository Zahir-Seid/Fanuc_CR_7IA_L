#!/usr/bin/env python3
"""Drives the conveyor board to the inspection stop point.

Gazebo's VelocityControl system moves the board at a commanded velocity but
does not meter distance, so a timed drive overshoots. This node closes the
loop on the board pose: it drives at `speed` until the board reaches
`stop_x`, then commands zero velocity.

Requires the board pose and velocity command topics to be bridged
(factory.launch.py does this).
"""

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node


class ConveyorDriver(Node):
    def __init__(self):
        super().__init__('conveyor_driver')
        self.stop_x = float(self.declare_parameter('stop_x', 0.95).value)
        self.speed = float(self.declare_parameter('speed', 0.15).value)
        self.tolerance = float(self.declare_parameter(
            'tolerance', 0.005).value)
        self.timeout = float(self.declare_parameter('timeout', 30.0).value)

        self.board_x = None
        self.done = False
        self.start_time = None

        self.create_subscription(
            PoseStamped, '/model/board/pose', self.on_pose, 10)
        self.cmd_pub = self.create_publisher(
            Twist, '/model/board/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'conveyor driver: stop_x={self.stop_x} speed={self.speed}')

    def on_pose(self, msg):
        self.board_x = msg.pose.position.x
        if self.start_time is None:
            self.start_time = self.get_clock().now()

    def tick(self):
        if self.done or self.board_x is None:
            return
        elapsed = (self.get_clock().now()
                   - self.start_time).nanoseconds / 1e9

        cmd = Twist()
        if self.board_x >= self.stop_x - self.tolerance:
            self.done = True
            self.cmd_pub.publish(cmd)  # zero velocity
            self.get_logger().info(
                f'board stopped at x={self.board_x:.3f} '
                f'(target {self.stop_x:.3f})')
            return
        if elapsed > self.timeout:
            self.done = True
            self.cmd_pub.publish(cmd)
            self.get_logger().error(
                f'timeout: board at x={self.board_x:.3f}, target '
                f'{self.stop_x:.3f}')
            return
        cmd.linear.x = self.speed
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = ConveyorDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
