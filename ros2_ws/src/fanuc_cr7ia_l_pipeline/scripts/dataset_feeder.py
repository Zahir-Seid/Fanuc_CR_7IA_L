#!/usr/bin/env python3
"""Feeds real PCB dataset images into the inspection pipeline.

Publishes `pcb/board_id` and the selected image on `image_topic` once per
`interval` seconds, cycling through all images in `dataset_dir` (or a
deterministic shuffled order). Images stay on disk under the gitignored
`Local/` tree; only the chosen frame is published and logged.
"""

from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

IMAGE_SUFFIXES = {'.png', '.jpg', '.jpeg', '.bmp'}


class DatasetFeeder(Node):
    def __init__(self):
        super().__init__('dataset_feeder')
        self.dataset_dir = str(self.declare_parameter(
            'dataset_dir', '').value)
        self.interval = float(self.declare_parameter(
            'interval', 4.0).value)
        self.shuffle = bool(self.declare_parameter(
            'shuffle', False).value)
        self.seed = int(self.declare_parameter('seed', 7).value)
        self.max_images = int(self.declare_parameter(
            'max_images', 0).value)
        self.image_topic = str(self.declare_parameter(
            'image_topic', '/inspection/source/image').value)
        self.board_id_topic = str(self.declare_parameter(
            'board_id_topic', 'pcb/board_id').value)
        self.start_delay = float(self.declare_parameter(
            'start_delay', 12.0).value)

        if not self.dataset_dir:
            raise RuntimeError('dataset_feeder needs dataset_dir:=<image dir>')
        root = Path(self.dataset_dir)
        if not root.is_dir():
            raise RuntimeError(
                f'dataset_feeder: {self.dataset_dir!r} is not a directory')
        files = sorted(
            path for path in root.iterdir()
            if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES)
        if not files:
            raise RuntimeError(
                f'dataset_feeder: no images in {self.dataset_dir!r}')
        if self.max_images > 0:
            files = files[:self.max_images]
        if self.shuffle:
            rng = np.random.default_rng(self.seed)
            order = rng.permutation(len(files))
            files = [files[i] for i in order]
        self.files = files
        self.index = 0

        self.id_pub = self.create_publisher(String, self.board_id_topic, 10)
        self.image_pub = self.create_publisher(
            Image, self.image_topic, 10)
        self.first_timer = self.create_timer(
            self.start_delay, self._first)
        self.timer = None
        self.get_logger().info(
            f'dataset feeder: {len(files)} images from {root} '
            f'every {self.interval:.1f}s -> {self.image_topic}')

    def _first(self):
        self.first_timer.cancel()
        self.publish_next()
        self.timer = self.create_timer(self.interval, self.publish_next)

    def publish_next(self):
        path = self.files[self.index % len(self.files)]
        self.index += 1
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            self.get_logger().warning(f'cannot read image {path}, skipped')
            return
        board_id = path.stem

        id_msg = String()
        id_msg.data = board_id
        self.id_pub.publish(id_msg)

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = board_id
        msg.height, msg.width = image.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = image.tobytes()
        self.image_pub.publish(msg)
        self.get_logger().info(
            f'dataset image {self.index}/{len(self.files)}: {path.name} '
            f'({msg.width}x{msg.height})')


def main():
    rclpy.init()
    try:
        node = DatasetFeeder()
    except RuntimeError as exc:
        rclpy.logging.get_logger('dataset_feeder').fatal(str(exc))
        rclpy.shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
