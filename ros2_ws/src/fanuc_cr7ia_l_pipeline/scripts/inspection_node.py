#!/usr/bin/env python3
"""Inspects PCB images and publishes an InspectionResult.

Three backends are available (`backend` parameter):

- `opencv` (default): classical OpenCV - threshold the gold pads, count the
  connected components against the expected 4x3 grid, flag merged blobs as
  solder bridges, and use image sharpness for confidence.
- `resnet`: ResNet-18 classifier for bare-PCB fabrication defects, trained on
  DeepPCB (open, short, mousebite, spur, copper, pin-hole). Requires a
  checkpoint and torch/torchvision.
- `yolo`: YOLO detector for populated-PCB solder defects. Requires
  ultralytics and a weights file.

The model backends are loaded lazily and fail fast if their dependencies or
weights are missing; the node never silently falls back to a different model.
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


class OpenCVBackend:
    """Classical pad-count inspection of a rendered PCB image."""

    def __init__(self, min_confidence, sharpness_scale=60.0):
        self.min_confidence = min_confidence
        # Laplacian variance of a sharp frame. Rendered camera images are
        # smoother than photos, so the factory launch uses a lower scale.
        self.sharpness_scale = sharpness_scale

    def inspect(self, image):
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
        confidence = float(np.clip(sharpness / self.sharpness_scale, 0.0, 1.0))

        areas = [a for a, _ in blobs]
        median = float(np.median(areas)) if areas else 0.0

        if not blobs:
            return dict(verdict=InspectionResult.VERDICT_REVIEW,
                        confidence=confidence, defect_type='no_pads_detected',
                        location=(0.0, 0.0), report='no gold pads found')

        merged = [c for a, c in blobs if a > 2.2 * median]
        if merged:
            return dict(
                verdict=InspectionResult.VERDICT_DEFECTIVE,
                confidence=max(confidence, 0.8),
                defect_type='solder_bridge',
                location=(float(merged[0][0]) / image.shape[1],
                          float(merged[0][1]) / image.shape[0]),
                report='merged pad blob (solder bridge)')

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
            location = (0.0, 0.0)
            if missing:
                location = (float(missing[0]) / image.shape[1],
                            float(missing[1]) / image.shape[0])
            return dict(
                verdict=(InspectionResult.VERDICT_DEFECTIVE
                         if confidence >= self.min_confidence
                         else InspectionResult.VERDICT_REVIEW),
                confidence=confidence, defect_type='missing_pad',
                location=location,
                report=f'{len(blobs)}/{EXPECTED_PADS} pads (missing pad)')

        if confidence < self.min_confidence:
            return dict(
                verdict=InspectionResult.VERDICT_REVIEW,
                confidence=confidence, defect_type='',
                location=(0.0, 0.0),
                report=(f'{len(blobs)}/{EXPECTED_PADS} pads but low '
                        f'confidence ({confidence:.2f})'))

        return dict(verdict=InspectionResult.VERDICT_PASS,
                    confidence=confidence, defect_type='',
                    location=(0.0, 0.0),
                    report=f'{len(blobs)}/{EXPECTED_PADS} pads, no bridges')


class ResNetBackend:
    """ResNet-18 bare-PCB classifier (DeepPCB fabrication defects).

    Class 0 is the clean board; classes 1..6 map to open, short, mousebite,
    spur, copper and pin-hole. The checkpoint is a plain state_dict.
    """

    CLASSES = ['ok', 'open', 'short', 'mousebite', 'spur', 'copper',
               'pin-hole']

    def __init__(self, model_path, min_confidence):
        if not model_path:
            raise RuntimeError('backend:=resnet needs model_path:=<checkpoint.pth>')
        try:
            import torch
            import torchvision
        except ImportError as exc:
            raise RuntimeError(
                'backend:=resnet needs torch and torchvision '
                '(pip install torch torchvision)') from exc
        self.torch = torch
        self.min_confidence = min_confidence
        self.model = torchvision.models.resnet18(weights=None)
        self.model.fc = torch.nn.Linear(self.model.fc.in_features,
                                       len(self.CLASSES))
        state = torch.load(model_path, map_location='cpu')
        if 'state_dict' in state:
            state = state['state_dict']
        state = {k.removeprefix('model.'): v for k, v in state.items()}
        self.model.load_state_dict(state)
        self.model.eval()
        self.mean = torch.tensor([0.485, 0.456, 0.406]).view(3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225]).view(3, 1, 1)

    def inspect(self, image):
        torch = self.torch
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        rgb = cv2.resize(rgb, (224, 224))
        tensor = torch.from_numpy(rgb).permute(2, 0, 1).float() / 255.0
        tensor = (tensor - self.mean) / self.std
        with torch.no_grad():
            probs = torch.softmax(self.model(tensor.unsqueeze(0)), dim=1)[0]
        conf, index = float(probs.max()), int(probs.argmax())
        label = self.CLASSES[index]
        if index == 0 and conf >= self.min_confidence:
            verdict = InspectionResult.VERDICT_PASS
        elif index == 0:
            verdict = InspectionResult.VERDICT_REVIEW
        else:
            verdict = InspectionResult.VERDICT_DEFECTIVE
        return dict(verdict=verdict, confidence=conf,
                    defect_type='' if index == 0 else label,
                    location=(0.0, 0.0),
                    report=f'resnet: {label} ({conf:.2f})')


class YoloBackend:
    """YOLO solder-defect detector for populated PCBs."""

    def __init__(self, model_path, min_confidence):
        if not model_path:
            raise RuntimeError('backend:=yolo needs model_path:=<best.pt>')
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                'backend:=yolo needs ultralytics '
                '(pip install ultralytics)') from exc
        self.model = YOLO(model_path)
        self.min_confidence = min_confidence

    def inspect(self, image):
        result = self.model.predict(image, conf=self.min_confidence,
                                   verbose=False)[0]
        if result.boxes is None or len(result.boxes) == 0:
            return dict(verdict=InspectionResult.VERDICT_PASS,
                        confidence=1.0, defect_type='',
                        location=(0.0, 0.0), report='yolo: no defect detected')
        best = max(result.boxes, key=lambda b: float(b.conf))
        label = result.names[int(best.cls)]
        conf = float(best.conf)
        x0, y0, x1, y1 = (float(v) for v in best.xyxy[0])
        return dict(
            verdict=InspectionResult.VERDICT_DEFECTIVE,
            confidence=conf, defect_type=label,
            location=((x0 + x1) / 2.0 / image.shape[1],
                      (y0 + y1) / 2.0 / image.shape[0]),
            report=f'yolo: {label} ({conf:.2f})')


def make_backend(name, model_path, min_confidence, sharpness_scale=60.0):
    if name == 'opencv':
        return OpenCVBackend(min_confidence, sharpness_scale)
    if name == 'resnet':
        return ResNetBackend(model_path, min_confidence)
    if name == 'yolo':
        return YoloBackend(model_path, min_confidence)
    raise RuntimeError(f'unknown backend {name!r} (opencv|resnet|yolo)')


class InspectionNode(Node):
    def __init__(self):
        super().__init__('inspection_node')
        self.board_id = None
        # Optional fixed board id for cells without a board tag.
        self.fixed_board_id = str(self.declare_parameter(
            'board_id', '').value)
        self.min_confidence = float(self.declare_parameter(
            'min_confidence', 0.5).value)
        backend = str(self.declare_parameter('backend', 'opencv').value)
        model_path = str(self.declare_parameter('model_path', '').value)
        sharpness_scale = float(self.declare_parameter(
            'sharpness_scale', 60.0).value)
        self.backend = make_backend(backend, model_path, self.min_confidence,
                                    sharpness_scale)
        self.get_logger().info(f'inspection backend: {backend}')

        image_topic = str(self.declare_parameter(
            'image_topic', 'pcb/board_image').value)
        self.create_subscription(String, 'pcb/board_id', self.on_board_id, 10)
        self.create_subscription(Image, image_topic, self.on_image, 10)
        self.pub = self.create_publisher(
            InspectionResult, 'pcb/inspection_result', 10)

    def on_board_id(self, msg):
        self.board_id = msg.data

    def on_image(self, msg):
        if self.board_id is None and self.fixed_board_id:
            self.board_id = self.fixed_board_id
        if self.board_id is None:
            self.get_logger().warning('image without a board id, ignored')
            return
        image = np.frombuffer(bytes(msg.data), np.uint8).reshape(
            msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            # Gazebo cameras publish RGB; OpenCV works in BGR.
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding not in ('bgr8', ''):
            self.get_logger().warning(
                f'unsupported image encoding {msg.encoding!r}, assuming bgr8')
        outcome = self.backend.inspect(image)

        result = InspectionResult()
        result.board_id = self.board_id
        result.verdict = outcome['verdict']
        result.confidence = float(outcome['confidence'])
        result.defect_type = outcome['defect_type']
        result.defect_location.x = float(outcome['location'][0])
        result.defect_location.y = float(outcome['location'][1])
        result.report = outcome['report']
        self.pub.publish(result)
        self.get_logger().info(
            f'{result.board_id}: verdict={result.verdict} '
            f'confidence={result.confidence:.2f} ({result.report})')
        self.board_id = None


def main():
    rclpy.init()
    try:
        node = InspectionNode()
    except RuntimeError as exc:
        rclpy.logging.get_logger('inspection_node').fatal(str(exc))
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
