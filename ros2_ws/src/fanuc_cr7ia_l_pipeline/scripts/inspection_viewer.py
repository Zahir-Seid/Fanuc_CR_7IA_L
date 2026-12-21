#!/usr/bin/env python3
"""Draws the live inspection camera view with the pipeline verdict.

Subscribes to the Gazebo camera image, the latest InspectionResult and the
cell's `cell/board_at_stop` state, then publishes an annotated RGB image for
the Gazebo ImageDisplay panel (`/inspection/image_annotated`). The raw camera
topic stays available and can be shown instead with the `raw` launch option.

The verdict is only shown while a board is actually at the inspection stop;
otherwise the panel shows the raw scene with an idle banner instead of a
repeated or stale verdict from an empty camera frame.
"""

import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

from fanuc_cr7ia_l_interfaces.msg import InspectionResult

VERDICT_STYLE = {
    InspectionResult.VERDICT_PASS: ('PASS', 'accept', (46, 139, 87)),
    InspectionResult.VERDICT_DEFECTIVE: (
        'DEFECTIVE', 'reject', (36, 36, 210)),
    InspectionResult.VERDICT_REVIEW: ('REVIEW', 'review', (0, 140, 230)),
}


def _semi_transparent(frame, x0, y0, x1, y1, color, alpha=0.78):
    roi = frame[y0:y1, x0:x1]
    overlay = np.full_like(roi, color, dtype=np.uint8)
    cv2.addWeighted(overlay, alpha, roi, 1.0 - alpha, 0, roi)


def _fit_text(text, font, scale, thickness, max_width):
    if cv2.getTextSize(text, font, scale, thickness)[0][0] <= max_width:
        return text
    while text:
        candidate = text + '...'
        if cv2.getTextSize(candidate, font, scale,
                           thickness)[0][0] <= max_width:
            return candidate
        text = text[:-1]
    return ''


class InspectionViewer(Node):
    def __init__(self):
        super().__init__('inspection_viewer')
        image_topic = str(self.declare_parameter(
            'image_topic', '/camera/image').value)
        result_topic = str(self.declare_parameter(
            'result_topic', '/pcb/inspection_result').value)
        status_topic = str(self.declare_parameter(
            'status_topic', '/cell/board_at_stop').value)
        output_topic = str(self.declare_parameter(
            'output_topic', '/inspection/image_annotated').value)
        self.show_window = bool(self.declare_parameter(
            'show_window', False).value)
        self.require_status = bool(self.declare_parameter(
            'require_status', True).value)
        self.annotate = bool(self.declare_parameter(
            'annotate', True).value)
        self.result_max_age = float(self.declare_parameter(
            'result_max_age', 1.0).value)
        # Mirrors decision_node.min_confidence so the displayed bin matches
        # the actual routing.
        self.decision_min_confidence = float(self.declare_parameter(
            'decision_min_confidence', 0.6).value)

        self.board_at_stop = False
        self.stop_since = None
        self.result = None
        self.result_time = None

        self.create_subscription(Image, image_topic, self.on_image, 1)
        self.create_subscription(
            InspectionResult, result_topic, self.on_result, 10)
        self.create_subscription(Bool, status_topic, self.on_status, 10)
        self.pub = self.create_publisher(Image, output_topic, 1)
        self.get_logger().info(
            f'inspection viewer: {image_topic} -> {output_topic}')
        if self.show_window:
            cv2.namedWindow('Inspection camera', cv2.WINDOW_NORMAL)

    def on_status(self, msg):
        was_at_stop = self.board_at_stop
        self.board_at_stop = bool(msg.data)
        if self.board_at_stop and not was_at_stop:
            self.stop_since = time.monotonic()
            self.result = None
            self.result_time = None

    def on_result(self, msg):
        if self.require_status and not self.board_at_stop:
            return
        self.result = msg
        self.result_time = time.monotonic()

    def _inspection_active(self):
        return self.board_at_stop if self.require_status else True

    def _draw(self, frame):
        if not self.annotate:
            return frame
        h, w = frame.shape[:2]

        if not self._inspection_active():
            _semi_transparent(frame, 0, 0, w, 42, (45, 45, 45))
            cv2.putText(frame, 'INSPECTION CAMERA  -  waiting for board',
                        (12, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.62,
                        (230, 230, 230), 1, cv2.LINE_AA)
            return frame

        fresh = (self.result is not None and
                 self.result_time is not None and
                 time.monotonic() - self.result_time <= self.result_max_age)
        if not fresh:
            _semi_transparent(frame, 0, 0, w, 58, (40, 70, 95))
            cv2.putText(frame, 'INSPECTING ...', (14, 39),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.05,
                        (255, 255, 255), 2, cv2.LINE_AA)
            return frame

        result = self.result
        label, _verdict_bin, color = VERDICT_STYLE.get(
            result.verdict, ('REVIEW', 'review', (0, 140, 230)))
        if result.confidence < self.decision_min_confidence:
            bin_name = 'review'
        elif result.verdict == InspectionResult.VERDICT_PASS:
            bin_name = 'accept'
        elif result.verdict == InspectionResult.VERDICT_DEFECTIVE:
            bin_name = 'reject'
        else:
            bin_name = 'review'
        _semi_transparent(frame, 0, 0, w, 66, color, 0.86)
        cv2.putText(frame, label, (14, 47), cv2.FONT_HERSHEY_SIMPLEX,
                    1.25, (255, 255, 255), 3, cv2.LINE_AA)
        score = f'{result.confidence:.2f}'
        cv2.putText(frame, f'conf {score}', (w - 165, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(frame, f'bin: {bin_name}', (w - 165, 52),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)

        detail = result.defect_type or 'no defect'
        if result.report:
            detail = f'{detail}  |  {result.report}'
        detail = _fit_text(detail, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1,
                           w - 20)
        _semi_transparent(frame, 0, h - 34, w, h, (25, 25, 25), 0.82)
        cv2.putText(frame, detail, (10, h - 11),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                    (245, 245, 245), 1, cv2.LINE_AA)

        lx = float(result.defect_location.x)
        ly = float(result.defect_location.y)
        if lx > 0.0 or ly > 0.0:
            cx = max(0, min(w - 1, int(round(lx * w))))
            cy = max(0, min(h - 1, int(round(ly * h))))
            radius = max(14, int(round(0.05 * w)))
            arm = int(round(1.4 * radius))
            inner = max(6, int(round(0.5 * radius)))
            cv2.circle(frame, (cx, cy), radius, color, 2, cv2.LINE_AA)
            cv2.circle(frame, (cx, cy), 4, (0, 255, 255), -1, cv2.LINE_AA)
            cv2.line(frame, (cx - arm, cy), (cx - inner, cy),
                     color, 2, cv2.LINE_AA)
            cv2.line(frame, (cx + inner, cy), (cx + arm, cy),
                     color, 2, cv2.LINE_AA)
            cv2.line(frame, (cx, cy - arm), (cx, cy - inner),
                     color, 2, cv2.LINE_AA)
            cv2.line(frame, (cx, cy + inner), (cx, cy + arm),
                     color, 2, cv2.LINE_AA)
        return frame

    def on_image(self, msg):
        if msg.encoding == 'rgb8':
            frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.width, 3).copy()
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'bgr8':
            frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.width, 3).copy()
        else:
            self.get_logger().warning(
                f'unsupported image encoding {msg.encoding!r}, ignored')
            return

        annotated = self._draw(frame) if self.annotate else frame
        out = Image()
        out.header = msg.header
        out.height, out.width = annotated.shape[:2]
        out.encoding = 'rgb8'
        out.step = out.width * 3
        out.data = cv2.cvtColor(
            annotated, cv2.COLOR_BGR2RGB).tobytes()
        self.pub.publish(out)

        if self.show_window:
            cv2.imshow('Inspection camera', annotated)
            cv2.waitKey(1)


def main():
    rclpy.init()
    node = InspectionViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.show_window:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
