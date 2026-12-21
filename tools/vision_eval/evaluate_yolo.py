#!/usr/bin/env python3
"""Evaluate a YOLO PCB defect detector on a YOLO-format test split.

Outputs:
  * Ultralytics validation metrics (mAP@50, mAP@50-95, per-class AP) to
    verify the published checkpoint numbers.
  * Image-level PASS/DEFECTIVE metrics at the published per-class confidence
    thresholds, including the primary false-negative rate.
  * Box precision/recall at those operating thresholds.
  * Decision-node routing counts (accept / reject / review) using the
    configured `--decision-min-confidence` (default 0.6).
  * A global-threshold sweep CSV and per-class operating-point CSV.

Datasets and weights are read from Local/ and are never written into the
repository; only the aggregate JSON/CSV results belong in the docs.
"""

import argparse
import csv
import hashlib
import json
import platform
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import ultralytics
import yaml
from ultralytics import YOLO

VERDICT_PASS = 'PASS'
VERDICT_DEFECTIVE = 'DEFECTIVE'
VERDICT_REVIEW = 'REVIEW'


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def load_thresholds(path, fallback):
    with open(path, encoding='utf-8') as handle:
        data = json.load(handle)
    per_class = {str(k): float(v) for k, v in data['per_class'].items()}
    global_threshold = float(data.get('global', fallback))
    return per_class, global_threshold


def write_eval_yaml(dataset_root, names, out_path):
    data = {
        'path': str(dataset_root.resolve()),
        'train': 'images/test',
        'val': 'images/test',
        'test': 'images/test',
        'nc': len(names),
        'names': names,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, 'w', encoding='utf-8') as handle:
        yaml.safe_dump(data, handle, sort_keys=False)
    return out_path


def read_ground_truth(labels_dir, stem):
    path = labels_dir / f'{stem}.txt'
    boxes = []
    if not path.exists():
        return boxes
    for line in path.read_text(encoding='utf-8').splitlines():
        parts = line.split()
        if len(parts) != 5:
            continue
        cls_id = int(float(parts[0]))
        cx, cy, w, h = (float(v) for v in parts[1:])
        boxes.append((cls_id, [cx - w / 2.0, cy - h / 2.0,
                               cx + w / 2.0, cy + h / 2.0]))
    return boxes


def box_iou(a, b):
    x1 = max(a[0], b[0])
    y1 = max(a[1], b[1])
    x2 = min(a[2], b[2])
    y2 = min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def prf(tp, fp, fn, tn=None):
    recall = tp / (tp + fn) if tp + fn else 0.0
    precision = tp / (tp + fp) if tp + fp else 0.0
    f1 = (2 * tp / (2 * tp + fp + fn)
          if 2 * tp + fp + fn else 0.0)
    stats = {
        'tp': int(tp), 'fp': int(fp), 'fn': int(fn),
        'recall': recall,
        'false_negative_rate': 1.0 - recall if tp + fn else 0.0,
        'precision': precision,
        'f1': f1,
    }
    if tn is not None:
        stats['tn'] = int(tn)
        stats['false_positive_rate'] = fp / (fp + tn) if fp + tn else 0.0
    return stats


def match_boxes(gt_boxes, pred_boxes, iou_thr=0.5):
    """Greedy per-class matching; returns per-class TP/FP/FN counts."""
    classes = sorted({c for c, _ in gt_boxes} |
                     {p['cls'] for p in pred_boxes})
    counts = {c: {'tp': 0, 'fp': 0, 'fn': 0} for c in classes}
    for cls in classes:
        gt = [b for c, b in gt_boxes if c == cls]
        preds = sorted((p for p in pred_boxes if p['cls'] == cls),
                       key=lambda p: p['conf'], reverse=True)
        matched = [False] * len(gt)
        for pred in preds:
            best_iou = 0.0
            best_idx = -1
            for idx, gt_box in enumerate(gt):
                if matched[idx]:
                    continue
                iou = box_iou(pred['xyxy'], gt_box)
                if iou > best_iou:
                    best_iou = iou
                    best_idx = idx
            if best_idx >= 0 and best_iou >= iou_thr:
                matched[best_idx] = True
                counts[cls]['tp'] += 1
            else:
                counts[cls]['fp'] += 1
        counts[cls]['fn'] += matched.count(False)
    return counts


def evaluate_predictions(images, labels_dir, pred_by_name, names,
                         thresholds, global_threshold, decision_min_conf):
    per_class_conf = {c: 0.0 for c in names}
    cls_ids = {name: idx for idx, name in enumerate(names)}
    box_counts = {idx: {'tp': 0, 'fp': 0, 'fn': 0} for idx in range(len(names))}
    overall = {'tp': 0, 'fp': 0, 'fn': 0, 'tn': 0}
    routing = {
        'gt_defective': {'accept_missed': 0, 'review': 0, 'reject': 0},
        'gt_clean': {'accept': 0, 'review': 0, 'reject_false': 0},
        'gt_uncertain': {'accept': 0, 'review': 0, 'reject': 0},
    }
    for image_path in images:
        stem = image_path.stem
        gt_boxes = read_ground_truth(labels_dir, stem)
        all_preds = pred_by_name.get(image_path.name, [])
        kept = []
        for pred in all_preds:
            threshold = thresholds.get(pred['label'], global_threshold)
            if pred['conf'] >= threshold:
                kept.append(pred)
        for pred in kept:
            per_class_conf[pred['label']] = max(
                per_class_conf[pred['label']], pred['conf'])
        gt_pos = bool(gt_boxes)
        pred_pos = bool(kept)
        if gt_pos and pred_pos:
            overall['tp'] += 1
        elif gt_pos and not pred_pos:
            overall['fn'] += 1
        elif not gt_pos and pred_pos:
            overall['fp'] += 1
        else:
            overall['tn'] += 1

        for cls, counts in match_boxes(gt_boxes, kept).items():
            for key in ('tp', 'fp', 'fn'):
                box_counts[cls][key] += counts[key]

        best_conf = max((p['conf'] for p in kept), default=None)
        if pred_pos and best_conf < decision_min_conf:
            route = 'review'
        elif pred_pos:
            route = 'reject'
        else:
            route = 'accept'
        if gt_pos:
            key = ({'accept': 'accept_missed',
                    'review': 'review',
                    'reject': 'reject'})[route]
            routing['gt_defective'][key] += 1
        else:
            key = ({'accept': 'accept',
                    'review': 'review',
                    'reject': 'reject_false'})[route]
            routing['gt_clean'][key] += 1

    result = {
        'num_images': len(images),
        'image_level': prf(tn=overall['tn'], **{
            key: overall[key] for key in ('tp', 'fp', 'fn')}),
        'per_class': {},
        'operating_thresholds': {
            name: thresholds.get(name, global_threshold) for name in names},
        'decision_min_confidence': decision_min_conf,
        'routing_counts': routing,
    }
    for idx, name in enumerate(names):
        c = box_counts[idx]
        stats = prf(c['tp'], c['fp'], c['fn'])
        stats['max_surviving_confidence'] = per_class_conf[name]
        result['per_class'][name] = stats
    return result


def sweep_global(images, labels_dir, pred_by_name, thresholds, decision_min_conf):
    taus = [round(x, 2) for x in np.arange(0.05, 1.0, 0.05)]
    rows = []
    for tau in taus:
        image_tp = image_fp = image_fn = image_tn = 0
        missed = review = rejected = 0
        for image_path in images:
            gt_pos = bool(read_ground_truth(labels_dir, image_path.stem))
            preds = [p for p in pred_by_name.get(image_path.name, [])
                     if p['conf'] >= tau]
            pred_pos = bool(preds)
            if gt_pos and pred_pos:
                image_tp += 1
            elif gt_pos and not pred_pos:
                image_fn += 1
            elif not gt_pos and pred_pos:
                image_fp += 1
            else:
                image_tn += 1
            if gt_pos:
                if not pred_pos:
                    missed += 1
                elif max(p['conf'] for p in preds) < decision_min_conf:
                    review += 1
                else:
                    rejected += 1
        stats = prf(image_tp, image_fp, image_fn, image_tn)
        stats.update({
            'threshold': tau,
            'defective_total': image_tp + image_fn,
            'missed_accept': missed,
            'routed_review': review,
            'routed_reject': rejected,
        })
        rows.append(stats)
    return rows


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-path', required=True)
    parser.add_argument('--dataset-root', required=True,
                        help='Extracted split with images/test and labels/test')
    parser.add_argument('--thresholds', required=True)
    parser.add_argument('--imgsz', type=int, required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--model-name', required=True)
    parser.add_argument('--device', default='0')
    parser.add_argument('--batch', type=int, default=8)
    parser.add_argument('--iou', type=float, default=0.7)
    parser.add_argument('--conf-floor', type=float, default=0.01)
    parser.add_argument('--decision-min-confidence', type=float, default=0.6)
    parser.add_argument('--save-predictions', default='',
                        help='Optional path for raw per-image predictions JSON')
    return parser.parse_args()


def main():
    args = parse_args()
    model_path = Path(args.model_path).resolve()
    dataset_root = Path(args.dataset_root).resolve()
    images_dir = dataset_root / 'images' / 'test'
    labels_dir = dataset_root / 'labels' / 'test'
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    images = sorted(images_dir.glob('*'))
    if not images:
        raise SystemExit(f'no test images under {images_dir}')

    model = YOLO(str(model_path))
    names = [model.names[i] for i in sorted(model.names)]
    thresholds, global_threshold = load_thresholds(
        args.thresholds, fallback=0.5)
    missing = sorted(set(names) - set(thresholds))
    if missing:
        print(f'WARNING: thresholds missing for {missing}; using global')

    data_yaml = write_eval_yaml(
        dataset_root, names, dataset_root / 'eval_data_test.yaml')
    run_dir = output_dir / 'val_runs'

    print(f'[{args.model_name}] Ultralytics val on {len(images)} test images '
          f'(imgsz={args.imgsz})...')
    t0 = time.time()
    val = model.val(data=str(data_yaml), split='test', imgsz=args.imgsz,
                    batch=args.batch, device=args.device, plots=False,
                    verbose=False, project=str(run_dir), name='test',
                    exist_ok=True)
    val_seconds = time.time() - t0
    box = val.box
    ap_indices = [int(i) for i in getattr(box, 'ap_class_index', range(len(names)))]
    map_values = [float(v) for v in getattr(box, 'maps', [])]
    per_class_ap = {}
    for pos, cls_idx in enumerate(ap_indices):
        if pos < len(map_values):
            per_class_ap[names[cls_idx]] = map_values[pos]
    val_summary = {
        'map50': float(box.map50),
        'map50_95': float(box.map),
        'mean_precision': float(box.mp),
        'mean_recall': float(box.mr),
        'per_class_ap50_95': per_class_ap,
        'seconds': val_seconds,
    }
    print(f'[{args.model_name}] val: mAP50={val_summary["map50"]:.4f} '
          f'mAP50-95={val_summary["map50_95"]:.4f}')

    print(f'[{args.model_name}] collecting predictions at '
          f'conf>={args.conf_floor}...')
    t0 = time.time()
    pred_by_name = {}
    for result in model.predict(
            source=str(images_dir), stream=True, conf=args.conf_floor,
            iou=args.iou, imgsz=args.imgsz, batch=args.batch,
            device=args.device, verbose=False, max_det=100):
        name = Path(result.path).name
        h, w = result.orig_shape
        preds = []
        if result.boxes is not None:
            for i in range(len(result.boxes)):
                xyxy = result.boxes.xyxy[i].cpu().numpy().astype(float)
                cls_id = int(result.boxes.cls[i].item())
                preds.append({
                    'label': result.names[cls_id],
                    'cls': cls_id,
                    'conf': float(result.boxes.conf[i].item()),
                    'xyxy': [float(xyxy[0] / w), float(xyxy[1] / h),
                             float(xyxy[2] / w), float(xyxy[3] / h)],
                })
        pred_by_name[name] = preds
    pred_seconds = time.time() - t0

    if args.save_predictions:
        Path(args.save_predictions).parent.mkdir(
            parents=True, exist_ok=True)
        with open(args.save_predictions, 'w', encoding='utf-8') as handle:
            json.dump(pred_by_name, handle)

    operating = evaluate_predictions(
        images, labels_dir, pred_by_name, names, thresholds,
        global_threshold, args.decision_min_confidence)
    sweep = sweep_global(
        images, labels_dir, pred_by_name, thresholds,
        args.decision_min_confidence)

    summary = {
        'model': args.model_name,
        'model_path': str(model_path),
        'model_sha256': sha256_file(model_path),
        'thresholds_path': str(Path(args.thresholds).resolve()),
        'thresholds_sha256': sha256_file(args.thresholds),
        'dataset_root': str(dataset_root),
        'split': 'test',
        'num_images': len(images),
        'imgsz': args.imgsz,
        'iou': args.iou,
        'conf_floor': args.conf_floor,
        'device': args.device,
        'environment': {
            'python': platform.python_version(),
            'platform': platform.platform(),
            'torch': torch.__version__,
            'cuda_available': torch.cuda.is_available(),
            'gpu': (torch.cuda.get_device_name(0)
                    if torch.cuda.is_available() else None),
            'ultralytics': ultralytics.__version__,
            'opencv': cv2.__version__,
            'numpy': np.__version__,
        },
        'validation': val_summary,
        'prediction_seconds': pred_seconds,
        'operating_point': operating,
    }
    with open(output_dir / 'summary.json', 'w', encoding='utf-8') as handle:
        json.dump(summary, handle, indent=2, sort_keys=True)

    with open(output_dir / 'per_class.csv', 'w', newline='',
              encoding='utf-8') as handle:
        writer = csv.writer(handle)
        writer.writerow(['class', 'threshold', 'box_precision', 'box_recall',
                         'box_f1', 'box_tp', 'box_fp', 'box_fn',
                         'max_surviving_confidence', 'ap50_95'])
        for name in names:
            stats = operating['per_class'][name]
            writer.writerow([
                name,
                f'{operating["operating_thresholds"][name]:.3f}',
                f'{stats["precision"]:.4f}', f'{stats["recall"]:.4f}',
                f'{stats["f1"]:.4f}', stats['tp'], stats['fp'], stats['fn'],
                f'{stats["max_surviving_confidence"]:.4f}',
                f'{per_class_ap.get(name, float("nan")):.4f}',
            ])

    with open(output_dir / 'threshold_sweep.csv', 'w', newline='',
              encoding='utf-8') as handle:
        fields = ['threshold', 'tp', 'fp', 'fn', 'tn', 'recall',
                  'false_negative_rate', 'precision', 'false_positive_rate',
                  'f1', 'defective_total', 'missed_accept', 'routed_review',
                  'routed_reject']
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in sweep:
            writer.writerow({key: (
                f'{row[key]:.4f}' if isinstance(row[key], float) else row[key])
                for key in fields})

    print(f'[{args.model_name}] image-level recall='
          f'{operating["image_level"]["recall"]:.4f} '
          f'FNR={operating["image_level"]["false_negative_rate"]:.4f} '
          f'precision={operating["image_level"]["precision"]:.4f} '
          f'FPR={operating["image_level"]["false_positive_rate"]:.4f}')
    print(f'[{args.model_name}] routing: '
          f'{operating["routing_counts"]}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
