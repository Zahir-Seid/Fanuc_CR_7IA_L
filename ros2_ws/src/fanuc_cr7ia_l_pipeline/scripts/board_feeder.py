#!/usr/bin/env python3
"""Feeds synthetic PCB boards (id + inspection image) into the pipeline.

Each board id deterministically selects a board appearance, so the same id
always yields the same image and the same ground truth. The ground truth is
logged for cross-checking against the inspection result; the inspection node
only ever sees the image.
"""

import zlib

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

IMAGE_SIZE = 240
GRID_COLS = 4
GRID_ROWS = 3
PAD_RADIUS = 7

# BGR colours.
BOARD_GREEN = (40, 90, 40)
TRACE_GREEN = (80, 140, 80)
PAD_GOLD = (60, 190, 220)


def board_seed(board_id):
    return zlib.crc32(board_id.encode('utf-8')) & 0xFFFFFFFF


def pad_grid():
    xs = np.linspace(50, IMAGE_SIZE - 50, GRID_COLS).astype(int)
    ys = np.linspace(60, IMAGE_SIZE - 60, GRID_ROWS).astype(int)
    return [(int(x), int(y)) for y in ys for x in xs]


def render_board(board_id):
    """Return (bgr image, ground-truth string) for one board id."""
    rng = np.random.default_rng(board_seed(board_id))
    img = np.full((IMAGE_SIZE, IMAGE_SIZE, 3), BOARD_GREEN, np.uint8)

    for _ in range(8):
        p0 = rng.integers(20, IMAGE_SIZE - 20, 2)
        p1 = p0 + rng.integers(-60, 60, 2)
        cv2.line(img, (int(p0[0]), int(p0[1])), (int(p1[0]), int(p1[1])),
                 TRACE_GREEN, 1)

    pads = pad_grid()
    draw = rng.random()
    missing = None
    bridge = None
    if draw < 0.40:
        truth = 'PASS'
    elif draw < 0.65:
        missing = int(rng.integers(len(pads)))
        truth = 'DEFECTIVE:missing_pad'
    elif draw < 0.85:
        bridge = int(rng.integers(len(pads) - GRID_COLS))
        truth = 'DEFECTIVE:solder_bridge'
    else:
        truth = 'PASS'

    for i, (x, y) in enumerate(pads):
        if i == missing:
            continue
        cv2.circle(img, (x, y), PAD_RADIUS, PAD_GOLD, -1)
    if bridge is not None:
        x0, y0 = pads[bridge]
        x1, y1 = pads[bridge + GRID_COLS]
        cv2.line(img, (x0, y0), (x1, y1), PAD_GOLD, 5)

    img = np.clip(img + rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)
    if draw >= 0.85:
        # Poor focus: the inspector should not trust this board.
        img = cv2.GaussianBlur(img, (15, 15), 6)
        truth = 'UNCERTAIN:blurred'
    return img, truth


class BoardFeeder(Node):
    def __init__(self):
        super().__init__('board_feeder')
        self.period = float(self.declare_parameter(
            'period', 20.0).value)
        default_ids = [f'PCB-{n:04d}' for n in range(1, 7)]
        self.board_ids = list(self.declare_parameter(
            'board_ids', default_ids).value)
        self.index = 0
        self.id_pub = self.create_publisher(String, 'pcb/board_id', 10)
        self.image_pub = self.create_publisher(Image, 'pcb/board_image', 10)
        # First board shortly after startup, then one per period.
        self.timer = self.create_timer(self.period, self.publish_next)
        self.start_timer = self.create_timer(2.0, self.first)

    def first(self):
        self.start_timer.cancel()
        self.publish_next()

    def publish_next(self):
        board_id = self.board_ids[self.index % len(self.board_ids)]
        self.index += 1
        image, truth = render_board(board_id)

        msg = String()
        msg.data = board_id
        self.id_pub.publish(msg)

        img_msg = Image()
        img_msg.header.stamp = self.get_clock().now().to_msg()
        img_msg.height, img_msg.width = image.shape[:2]
        img_msg.encoding = 'bgr8'
        img_msg.step = image.shape[1] * 3
        img_msg.data = image.tobytes()
        self.image_pub.publish(img_msg)

        self.get_logger().info(
            f'board {board_id} fed (ground truth: {truth})')


def main():
    rclpy.init()
    node = BoardFeeder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
