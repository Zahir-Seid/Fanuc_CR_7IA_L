#!/usr/bin/env python3
"""Sorts boards with the arm: consumes SortCommand and runs the pick-place.

The manager owns the robot. Incoming commands are queued and executed one at
a time, because the arm can only move one board at a time. With
`dry_run:=true` it only logs the routing, which is useful without a
simulation.
"""

from collections import deque

import rclpy

from fanuc_cr7ia_l_demo.pick_place import BINS, PickPlace
from fanuc_cr7ia_l_interfaces.msg import SortCommand


class SortingManager(PickPlace):
    def __init__(self, node_name='sorting_manager'):
        super().__init__(node_name)
        self.dry_run = bool(self.declare_parameter('dry_run', False).value)
        self.queue = deque()
        self.sorted = []
        self.create_subscription(
            SortCommand, 'pcb/sort_command', self.on_sort_command, 10)
        if not self.dry_run:
            self.wait_until_ready()
            self.setup_workcell()

    def on_sort_command(self, command):
        self.queue.append(command)
        self.get_logger().info(
            f'{command.board_id} queued for {command.bin} '
            f'(queue={len(self.queue)})')

    def process_one(self):
        command = self.queue.popleft()
        if command.bin not in BINS:
            self.get_logger().error(
                f'{command.board_id}: unknown bin {command.bin!r}, dropped')
            return
        if self.dry_run:
            self.get_logger().info(
                f'[dry-run] {command.board_id} -> {command.bin}')
            self.sorted.append(command.board_id)
            return
        try:
            self.run(command.bin)
        except Exception as exc:  # noqa: BLE001 - keep the pipeline alive
            self.get_logger().error(
                f'{command.board_id}: sorting failed: {exc}')
            return
        self.sorted.append(command.board_id)
        self.get_logger().info(
            f'{command.board_id} sorted into {command.bin} '
            f'(total={len(self.sorted)})')


def main():
    rclpy.init()
    node = SortingManager()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.queue:
                node.process_one()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
