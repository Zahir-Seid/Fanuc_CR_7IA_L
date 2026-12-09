#!/usr/bin/env python3
"""Inspects PCB images and publishes an InspectionResult.

The inspection is classical OpenCV: threshold the gold pads, count the
connected components against the expected 4x3 grid, and flag merged blobs as
solder bridges. Image sharpness sets the confidence, so out-of-focus boards
are routed to REVIEW instead of being trusted.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from fanuc_cr7ia_l_interfaces.msg import InspectionResult

GRID_COLS = 4
GRID_ROWS = 3
EXPECTED_PADS = GRID_COLS * GRID_ROWS
MIN_PAD_AREA = 40


class InspectionNode(Node):
    def __init__(self):
        super().__init__('inspection_node')
        self.board_id = None
        self.min_confidence = float(self.declare_parameter(
            'min_confidence', 0.5).value)
        self.create_subscription(String, 'pcb/board_id', self.on_board_id, 10)
        self.create_subscription(Image, 'pcb/board_image', self.on_image, 10)
        self.pub = self.create_publisher(
            InspectionResult, 'pcb/inspection_result', 10)
        self.get_logger().info('inspection ready')

    def on_board_id(self, msg):
        self.board_id = msg.data

    def on_image(self, msg):
        if self.board_id is None:
            self.get_logger().warning('image without a board id, ignored')
            return
        image = np.frombuffer(bytes(msg.data), np.uint8).reshape(
            msg.height, msg.width, 3)
        result = self.inspect(self.board_id, image)
        self.pub.publish(result)
        self.get_logger().info(
            f'{result.board_id}: verdict={result.verdict} '
            f'confidence={result.confidence:.2f} ({result.report})')
        self.board_id = None

    def inspect(self, board_id, image):
        result = InspectionResult()
        result.board_id = board_id

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (15, 80, 80), (35, 255, 255))
        count, _, stats, centroids = cv2.connectedComponentsWithStats(
            mask, connectivity=8)

        blobs = []
        for label in range(1, count):
            area = int(stats[label, cv2.CC_STAT_AREA])
            if area >= MIN_PAD_AREA:
                blobs.append((area, centroids[label]))

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        confidence = float(np.clip(sharpness / 60.0, 0.0, 1.0))

        areas = [a for a, _ in blobs]
        median = float(np.median(areas)) if areas else 0.0

        result.confidence = confidence
        result.defect_location.x = 0.0
        result.defect_location.y = 0.0
        if not blobs:
            result.verdict = InspectionResult.VERDICT_REVIEW
            result.defect_type = 'no_pads_detected'
            result.report = 'no gold pads found'
            return result

        merged = [c for a, c in blobs if a > 2.2 * median]
        if merged:
            result.verdict = InspectionResult.VERDICT_DEFECTIVE
            result.defect_type = 'solder_bridge'
            result.defect_location.x = float(merged[0][0]) / image.shape[1]
            result.defect_location.y = float(merged[0][1]) / image.shape[0]
            result.confidence = max(confidence, 0.8)
            result.report = 'merged pad blob (solder bridge)'
            return result

        if len(blobs) < EXPECTED_PADS:
            xs = np.array([c[0] for _, c in blobs])
            ys = np.array([c[1] for _, c in blobs])
            grid_x = np.linspace(xs.min(), xs.max(), GRID_COLS)
            grid_y = np.linspace(ys.min(), ys.max(), GRID_ROWS)
            missing = None
            for gy in grid_y:
                for gx in grid_x:
                    near = any(abs(c[0] - gx) < 12 and abs(c[1] - gy) < 12
                               for _, c in blobs)
                    if not near:
                        missing = (gx, gy)
                        break
                if missing:
                    break
            result.verdict = (InspectionResult.VERDICT_DEFECTIVE
                              if confidence >= self.min_confidence
                              else InspectionResult.VERDICT_REVIEW)
            result.defect_type = 'missing_pad'
            if missing:
                result.defect_location.x = float(missing[0]) / image.shape[1]
                result.defect_location.y = float(missing[1]) / image.shape[0]
            result.report = (f'{len(blobs)}/{EXPECTED_PADS} pads '
                             f'(missing pad)')
            return result

        if confidence < self.min_confidence:
            result.verdict = InspectionResult.VERDICT_REVIEW
            result.defect_type = ''
            result.report = (f'{len(blobs)}/{EXPECTED_PADS} pads but '
                             f'low confidence ({confidence:.2f})')
            return result

        result.verdict = InspectionResult.VERDICT_PASS
        result.defect_type = ''
        result.report = f'{len(blobs)}/{EXPECTED_PADS} pads, no bridges'
        return result


def main():
    rclpy.init()
    node = InspectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
