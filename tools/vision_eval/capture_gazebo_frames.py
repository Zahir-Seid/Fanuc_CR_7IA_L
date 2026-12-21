#!/usr/bin/env python3
"""Capture raw Gazebo inspection-camera frames of the cell board variants.

Run alongside `cell.launch.py`; it saves one full-frame camera image per
inspection stop (in cycle order `--variants`) under `Local/` for the
cross-domain evaluation (`evaluate_cell.py --gazebo-dir`). Images are saved
as BGR PNGs, matching `cv2.imread` in the evaluator.
"""

import argparse
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class FrameCapture(Node):
    def __init__(self, args, out_dir):
        super().__init__('gazebo_frame_capture')
        self.args = args
        self.out_dir = out_dir
        self.variants = [v.strip() for v in args.variants.split(',')
                         if v.strip()]
        self.at_stop = False
        self.stop_started = None
        self.stop_index = -1
        self.saved = []
        self.last_frame = None
        self.last_frame_time = None
        self.create_subscription(Image, args.image_topic, self.on_image, 1)
        self.create_subscription(Bool, args.status_topic, self.on_status, 10)

    def on_image(self, msg):
        if msg.encoding == 'rgb8':
            frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.width, 3)
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif msg.encoding in ('bgr8', ''):
            frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.width, 3)
        else:
            self.get_logger().warning(
                f'unsupported encoding {msg.encoding!r}, ignored')
            return
        # Copy: the next message reuses the buffer in some middleware paths.
        self.last_frame = frame.copy()
        self.last_frame_time = time.monotonic()

    def on_status(self, msg):
        at_stop = bool(msg.data)
        if at_stop and not self.at_stop:
            self.stop_index += 1
            self.stop_started = time.monotonic()
        self.at_stop = at_stop

    def tick(self):
        if not self.at_stop or self.stop_started is None:
            return
        if self.stop_index >= len(self.variants):
            return
        now = time.monotonic()
        if now - self.stop_started < self.args.settle_seconds:
            return
        name = self.variants[self.stop_index]
        if name in self.saved:
            return
        if self.last_frame is None or self.last_frame_time is None:
            return
        if now - self.last_frame_time > 1.0:
            return
        path = self.out_dir / f'{name}.png'
        cv2.imwrite(str(path), self.last_frame)
        self.saved.append(name)
        self.get_logger().info(f'captured {name} -> {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--variants',
                        default='board_ok,board_missing_pad,board_bridge')
    parser.add_argument('--image-topic', default='/camera/image')
    parser.add_argument('--status-topic', default='/cell/board_at_stop')
    parser.add_argument('--settle-seconds', type=float, default=0.7)
    parser.add_argument('--timeout', type=float, default=240.0)
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = FrameCapture(args, out_dir)
    target = len([v for v in args.variants.split(',') if v.strip()])
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.tick()
            if len(node.saved) >= target:
                # Let the caller finish the cycle / decide; all frames saved.
                break
        if len(node.saved) < target:
            raise SystemExit(
                f'captured {len(node.saved)}/{target} frames: {node.saved}')
        print(f'captured {len(node.saved)} frames: {node.saved}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
