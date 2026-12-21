#!/usr/bin/env python3
"""Feeds one real PCB dataset image per inspection stop.

Publishes `pcb/board_id` and the selected image on `image_topic` when the
cell signals `status_topic` (`cell/board_at_stop`) rising True. The cell
manager drives a simulated board to the camera stop, this node selects the
next image from `dataset_dir` (sorted, or deterministic shuffled order), and
the inspection result routes that board into its bin. Images stay on disk
under the gitignored `Local/` tree; only the chosen frame is published and
logged.
"""

from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

IMAGE_SUFFIXES = {'.png', '.jpg', '.jpeg', '.bmp'}


class DatasetFeeder(Node):
    def __init__(self):
        super().__init__('dataset_feeder')
        self.dataset_dir = str(self.declare_parameter(
            'dataset_dir', '').value)
        self.shuffle = bool(self.declare_parameter(
            'shuffle', False).value)
        self.seed = int(self.declare_parameter('seed', 7).value)
        self.max_images = int(self.declare_parameter(
            'max_images', 0).value)
        self.image_topic = str(self.declare_parameter(
            'image_topic', '/inspection/source/image').value)
        self.board_id_topic = str(self.declare_parameter(
            'board_id_topic', 'pcb/board_id').value)
        self.status_topic = str(self.declare_parameter(
            'status_topic', '/cell/board_at_stop').value)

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
        self.was_at_stop = False

        self.id_pub = self.create_publisher(String, self.board_id_topic, 10)
        self.image_pub = self.create_publisher(
            Image, self.image_topic, 10)
        self.create_subscription(
            Bool, self.status_topic, self.on_status, 10)
        self.get_logger().info(
            f'dataset feeder: {len(files)} images from {root} '
            f'(one per {self.status_topic} arrival) -> {self.image_topic}')

    def on_status(self, msg):
        at_stop = bool(msg.data)
        if at_stop and not self.was_at_stop:
            self.publish_next()
        self.was_at_stop = at_stop

    def publish_next(self):
        for _ in range(len(self.files)):
            path = self.files[self.index % len(self.files)]
            self.index += 1
            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if image is None:
                self.get_logger().warning(
                    f'cannot read image {path}, skipped')
                continue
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
                f'dataset image {self.index}/{len(self.files)} at '
                f'inspection stop: {path.name} ({msg.width}x{msg.height})')
            return
        self.get_logger().error(
            f'no readable image in dataset_dir {self.dataset_dir!r}')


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
