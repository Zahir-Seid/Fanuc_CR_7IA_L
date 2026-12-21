#!/usr/bin/env python3
"""Draws the live inspection view with the pipeline verdict.

Normally subscribes to the Gazebo camera image (`/camera/image`), but the
image topic is configurable so the same panel can show real dataset photos
(`inspection_source:=dataset`). It combines the image with the latest
InspectionResult and the cell's `cell/board_at_stop` state, then publishes an
annotated RGB image for the Gazebo ImageDisplay panel
(`/inspection/image_annotated`). The raw camera topic stays available and can
be shown instead with the `raw` launch option.

The verdict is only shown while a board is actually being inspected, and
the panel is blank whenever no board is at the stop. The PCB image is shown
alone for `result_delay` seconds before the verdict appears, like a real
inspection. In dataset mode each stop triggers exactly one real dataset photo
(`dataset_feeder.py`) and the result is matched to that image's board id.
"""

import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Header

from fanuc_cr7ia_l_interfaces.msg import InspectionResult

VERDICT_STYLE = {
    InspectionResult.VERDICT_PASS: ('PASS', 'accept', (46, 139, 87)),
    InspectionResult.VERDICT_DEFECTIVE: (
        'DEFECTIVE', 'reject', (36, 36, 210)),
    InspectionResult.VERDICT_REVIEW: ('REVIEW', 'review', (0, 140, 230)),
}
BOX_SECONDARY_COLOR = (0, 165, 255)
BELT_GREY = (187, 187, 187)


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
        self.match_board_id = bool(self.declare_parameter(
            'match_board_id', False).value)
        self.annotate = bool(self.declare_parameter(
            'annotate', True).value)
        self.result_max_age = float(self.declare_parameter(
            'result_max_age', 1.0).value)
        # Like a real inspection, let the PCB image sit for a moment before
        # the verdict appears. Only used while the board is at the stop.
        self.result_delay = float(self.declare_parameter(
            'result_delay', 5.0).value)
        self.max_width = int(self.declare_parameter(
            'max_width', 1024).value)
        self.max_height = int(self.declare_parameter(
            'max_height', 768).value)
        self.publish_rate = float(self.declare_parameter(
            'publish_rate', 5.0).value)
        # Mirrors decision_node.min_confidence so the displayed bin matches
        # the actual routing.
        self.decision_min_confidence = float(self.declare_parameter(
            'decision_min_confidence', 0.6).value)

        self.board_at_stop = False
        self.stop_since = None
        self.result = None
        self.result_time = None
        self.result_for_stop = False
        self.latest_frame = None
        self.latest_header = None
        self.latest_image_time = None
        self.frame_board_id = ''
        self.image_for_stop = False

        self.create_subscription(Image, image_topic, self.on_image, 1)
        self.create_subscription(
            InspectionResult, result_topic, self.on_result, 10)
        self.create_subscription(Bool, status_topic, self.on_status, 10)
        self.pub = self.create_publisher(Image, output_topic, 1)
        if self.publish_rate > 0.0:
            self.create_timer(1.0 / self.publish_rate, self._republish)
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
            self.result_for_stop = False
            # Dataset/image topics and the status topic are separate DDS
            # subscriptions, so accept an image that arrived just before the
            # stop status as belonging to this inspection.
            self.image_for_stop = (
                self.latest_frame is not None and
                self.latest_image_time is not None and
                self.latest_image_time >= self.stop_since - 0.25)
            self._publish_latest()
        elif not self.board_at_stop and was_at_stop:
            self.result = None
            self.result_time = None
            self.result_for_stop = False
            self.image_for_stop = False
            self._publish_latest()

    def on_result(self, msg):
        if self.require_status and not self.board_at_stop:
            return
        if (self.match_board_id and self.frame_board_id and
                msg.board_id and msg.board_id != self.frame_board_id):
            return
        self.result = msg
        self.result_time = time.monotonic()
        self.result_for_stop = True
        self._publish_latest()

    def _result_fresh(self):
        if self.result is None:
            return False
        if self.require_status:
            # One result per stop; keep it visible until the board leaves.
            if not self.result_for_stop:
                return False
            # Show the PCB image alone for result_delay seconds first, as a
            # real inspection takes time before the verdict is known.
            if (self.stop_since is not None and
                    time.monotonic() - self.stop_since < self.result_delay):
                return False
            if self.match_board_id:
                return self.result.board_id == self.frame_board_id
            return True
        return (self.result_time is not None and
                time.monotonic() - self.result_time <= self.result_max_age)

    def _draw_boxes(self, frame, result, color, scale):
        font = cv2.FONT_HERSHEY_SIMPLEX
        h, w = frame.shape[:2]
        count = min(len(result.detection_labels),
                    len(result.detection_confidences),
                    len(result.detection_boxes) // 4)
        drawn = 0
        for i in range(count):
            x0, y0, x1, y1 = result.detection_boxes[4 * i:4 * i + 4]
            px0 = max(0, min(w - 1, int(round(float(x0) * w))))
            py0 = max(0, min(h - 1, int(round(float(y0) * h))))
            px1 = max(0, min(w - 1, int(round(float(x1) * w))))
            py1 = max(0, min(h - 1, int(round(float(y1) * h))))
            if px1 <= px0 or py1 <= py0:
                continue
            box_color = color if i == 0 else BOX_SECONDARY_COLOR
            thickness = max(2, int(round((3 if i == 0 else 2) * scale)))
            cv2.rectangle(frame, (px0, py0), (px1, py1), box_color,
                          thickness, cv2.LINE_AA)
            text = (f'{result.detection_labels[i]} '
                    f'{float(result.detection_confidences[i]):.2f}')
            font_scale = 0.52 * scale
            text_thick = max(1, int(round(scale)))
            (tw, th), baseline = cv2.getTextSize(
                text, font, font_scale, text_thick)
            tx = px0
            ty = py0 - 6
            if ty - th - 4 < 0:
                ty = min(h - 4, py0 + th + 8)
            tx = max(0, min(w - tw - 8, tx))
            cv2.rectangle(frame, (tx - 4, ty - th - 4),
                          (tx + tw + 4, ty + baseline + 2),
                          box_color, -1, cv2.LINE_AA)
            cv2.putText(frame, text, (tx, ty), font, font_scale,
                        (255, 255, 255), text_thick, cv2.LINE_AA)
            drawn += 1
        return drawn

    def _draw(self, frame):
        if not self.annotate:
            return frame
        h, w = frame.shape[:2]
        scale = max(0.55, min(1.8, w / 640.0))
        text_thick = max(1, int(round(scale)))
        if not self._result_fresh():
            banner_h = int(round(58 * scale))
            _semi_transparent(frame, 0, 0, w, banner_h, (40, 70, 95))
            cv2.putText(
                frame, 'INSPECTING ...',
                (int(14 * scale), int(39 * scale)), cv2.FONT_HERSHEY_SIMPLEX,
                1.05 * scale, (255, 255, 255), max(2, text_thick + 1),
                cv2.LINE_AA)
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

        boxes_drawn = self._draw_boxes(frame, result, color, scale)

        banner_h = int(round(66 * scale))
        _semi_transparent(frame, 0, 0, w, banner_h, color, 0.86)
        cv2.putText(frame, label, (int(14 * scale), int(47 * scale)),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.25 * scale,
                    (255, 255, 255), max(2, int(round(3 * scale))),
                    cv2.LINE_AA)
        score = f'{result.confidence:.2f}'
        right_x = w - int(165 * scale)
        cv2.putText(frame, f'conf {score}', (right_x, int(28 * scale)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55 * scale,
                    (255, 255, 255), text_thick, cv2.LINE_AA)
        cv2.putText(frame, f'bin: {bin_name}',
                    (right_x, int(52 * scale)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55 * scale,
                    (255, 255, 255), text_thick, cv2.LINE_AA)

        footer_h = int(round(34 * scale))
        _semi_transparent(frame, 0, h - footer_h, w, h, (25, 25, 25), 0.82)
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.48 * scale
        board_text = ''
        if result.board_id:
            board_text = _fit_text(
                result.board_id, font, 0.42 * scale, text_thick,
                int(w * 0.34))
        id_width = 0
        if board_text:
            id_width = cv2.getTextSize(
                board_text, font, 0.42 * scale, text_thick)[0][0] + 16
            cv2.putText(
                frame, board_text,
                (w - id_width + 6, h - int(11 * scale)), font,
                0.42 * scale, (185, 225, 255), text_thick, cv2.LINE_AA)
        detail = result.defect_type or 'no defect'
        if result.report:
            detail = f'{detail}  |  {result.report}'
        detail = _fit_text(detail, font, font_scale, text_thick,
                           max(60, w - 20 - id_width))
        cv2.putText(frame, detail, (int(10 * scale), h - int(11 * scale)),
                    font, font_scale, (245, 245, 245), text_thick,
                    cv2.LINE_AA)

        lx = float(result.defect_location.x)
        ly = float(result.defect_location.y)
        if boxes_drawn == 0 and (lx > 0.0 or ly > 0.0):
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

    def _prepare_frame(self, msg):
        if msg.encoding == 'rgb8':
            frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.width, 3).copy()
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'bgr8':
            frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.width, 3).copy()
        else:
            return None
        h, w = frame.shape[:2]
        scale = min(1.0, self.max_width / max(1, w),
                    self.max_height / max(1, h))
        if scale < 1.0:
            frame = cv2.resize(
                frame, (max(1, int(round(w * scale))),
                        max(1, int(round(h * scale)))),
                interpolation=cv2.INTER_AREA)
        return frame

    def on_image(self, msg):
        frame = self._prepare_frame(msg)
        if frame is None:
            self.get_logger().warning(
                f'unsupported image encoding {msg.encoding!r}, ignored')
            return
        self.latest_frame = frame
        self.latest_header = msg.header
        self.latest_image_time = time.monotonic()
        self.frame_board_id = msg.header.frame_id or ''
        if self.board_at_stop or not self.require_status:
            self.image_for_stop = True
        if self.match_board_id:
            if (self.result is not None and
                    self.result.board_id != self.frame_board_id):
                self.result = None
                self.result_time = None
        if (not self.require_status) or self.board_at_stop:
            self._publish_latest()

    def _publish_image(self, frame, header):
        out = Image()
        out.header = header
        out.height, out.width = frame.shape[:2]
        out.encoding = 'rgb8'
        out.step = out.width * 3
        out.data = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB).tobytes()
        self.pub.publish(out)
        if self.show_window:
            cv2.imshow('Inspection camera', frame)
            cv2.waitKey(1)

    def _publish_blank(self):
        if self.latest_frame is not None:
            h, w = self.latest_frame.shape[:2]
        else:
            h, w = 480, 640
        # Same grey as the conveyor belt surface, so an idle panel reads as
        # an empty belt rather than a black screen.
        blank = np.full((h, w, 3), BELT_GREY, dtype=np.uint8)
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        self._publish_image(blank, header)

    def _publish_latest(self):
        if self.require_status and not self.board_at_stop:
            self._publish_blank()
            return
        if self.latest_frame is None:
            if self.require_status:
                self._publish_blank()
            return
        if self.require_status and not self.image_for_stop:
            self._publish_blank()
            return
        annotated = self._draw(self.latest_frame.copy())
        header = self.latest_header
        if header is None:
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
        self._publish_image(annotated, header)

    def _republish(self):
        self._publish_latest()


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
