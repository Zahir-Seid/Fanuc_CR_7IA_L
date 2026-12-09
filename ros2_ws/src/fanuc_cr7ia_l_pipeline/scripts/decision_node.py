#!/usr/bin/env python3
"""Routes an inspected board to a bin (accept / reject / review).

Rules:
  PASS      -> accept
  DEFECTIVE -> reject
  REVIEW    -> review
  low confidence overrides everything -> review
"""

import rclpy
from rclpy.node import Node

from fanuc_cr7ia_l_interfaces.msg import InspectionResult, SortCommand


class DecisionNode(Node):
    def __init__(self):
        super().__init__('decision_node')
        self.min_confidence = float(self.declare_parameter(
            'min_confidence', 0.6).value)
        self.create_subscription(
            InspectionResult, 'pcb/inspection_result', self.on_result, 10)
        self.pub = self.create_publisher(SortCommand, 'pcb/sort_command', 10)
        self.get_logger().info('decision ready')

    def on_result(self, result):
        command = SortCommand()
        command.board_id = result.board_id
        command.verdict = result.verdict
        command.confidence = result.confidence

        if result.confidence < self.min_confidence:
            command.bin = 'review'
            command.reason = (f'low confidence {result.confidence:.2f} '
                              f'< {self.min_confidence:.2f}')
        elif result.verdict == InspectionResult.VERDICT_PASS:
            command.bin = 'accept'
            command.reason = 'inspection passed'
        elif result.verdict == InspectionResult.VERDICT_DEFECTIVE:
            command.bin = 'reject'
            command.reason = f'defect: {result.defect_type}'
        else:
            command.bin = 'review'
            command.reason = 'inspection requested review'

        self.pub.publish(command)
        self.get_logger().info(
            f'{command.board_id} -> {command.bin} ({command.reason})')


def main():
    rclpy.init()
    node = DecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
