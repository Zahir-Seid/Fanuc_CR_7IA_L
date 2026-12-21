#!/usr/bin/env python3
"""Cross-domain check of the inspection backends on the simulated cell.

Evaluates:
  * a deterministic synthetic feeder set rendered by `board_feeder.py`;
  * real Gazebo inspection-camera frames of the three cell board variants.

Both YOLO26 models and the deployed OpenCV backend are compared. Datasets,
weights and raw frame captures stay in Local/; aggregate metrics may be
copied into the docs.
"""

import argparse
import csv
import hashlib
import json
import platform
import sys
import time
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
PIPELINE_SCRIPTS = (
    REPO_ROOT / 'ros2_ws' / 'src' / 'fanuc_cr7ia_l_pipeline' / 'scripts')
sys.path.insert(0, str(PIPELINE_SCRIPTS))

from board_feeder import render_board  # noqa: E402
from inspection_node import OpenCVBackend, YoloBackend  # noqa: E402

VERDICTS = {0: 'PASS', 1: 'DEFECTIVE', 2: 'REVIEW'}
GAZEBO_EXPECTED = {
    'board_ok': ('clean', ''),
    'board_missing_pad': ('defective', 'missing_pad'),
    'board_bridge': ('defective', 'solder_bridge'),
}


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def parse_truth(truth):
    if truth == 'PASS':
        return 'clean', ''
    if truth.startswith('DEFECTIVE:'):
        return 'defective', truth.split(':', 1)[1]
    if truth.startswith('UNCERTAIN:'):
        return 'uncertain', truth.split(':', 1)[1]
    return 'unknown', truth


def decision_route(verdict, confidence, min_confidence):
    if confidence < min_confidence:
        return 'review'
    if verdict == 0:
        return 'accept'
    if verdict == 1:
        return 'reject'
    return 'review'


def outcome_to_dict(outcome, decision_min_confidence):
    verdict = int(outcome['verdict'])
    return {
        'verdict': VERDICTS.get(verdict, str(verdict)),
        'confidence': float(outcome['confidence']),
        'defect_type': outcome['defect_type'],
        'report': outcome['report'],
        'location': [float(outcome['location'][0]),
                     float(outcome['location'][1])],
        'route': decision_route(verdict, float(outcome['confidence']),
                                decision_min_confidence),
    }


def make_backends(args):
    return {
        'opencv': OpenCVBackend(0.5, sharpness_scale=20.0),
        'yolo_bare_board': YoloBackend(
            args.bare_model, 0.5, imgsz=args.bare_imgsz,
            thresholds_path=args.bare_thresholds, device=args.device),
        'yolo_solder': YoloBackend(
            args.solder_model, 0.5, imgsz=args.solder_imgsz,
            thresholds_path=args.solder_thresholds, device=args.device),
    }


def evaluate_synthetic(backends, num_boards, decision_min_confidence,
                       predictions_dir=''):
    categories = {
        'clean': {
            'total': 0, 'raw': {'PASS': 0, 'DEFECTIVE': 0, 'REVIEW': 0},
            'routes': {'accept': 0, 'review': 0, 'reject': 0},
            'per_defect': {},
        },
        'defective': {
            'total': 0, 'raw': {'PASS': 0, 'DEFECTIVE': 0, 'REVIEW': 0},
            'routes': {'accept': 0, 'review': 0, 'reject': 0},
            'per_defect': {},
        },
        'uncertain': {
            'total': 0, 'raw': {'PASS': 0, 'DEFECTIVE': 0, 'REVIEW': 0},
            'routes': {'accept': 0, 'review': 0, 'reject': 0},
            'per_defect': {},
        },
    }
    results = {}
    for backend_name, backend in backends.items():
        summary = json.loads(json.dumps(categories))
        t0 = time.time()
        predictions = []
        for index in range(1, num_boards + 1):
            board_id = f'PCB-{index:04d}'
            image, truth = render_board(board_id)
            category, subtype = parse_truth(truth)
            outcome = outcome_to_dict(
                backend.inspect(image), decision_min_confidence)
            block = summary.setdefault(category, {
                'total': 0,
                'raw': {'PASS': 0, 'DEFECTIVE': 0, 'REVIEW': 0},
                'routes': {'accept': 0, 'review': 0, 'reject': 0},
                'per_defect': {},
            })
            block['total'] += 1
            block['raw'][outcome['verdict']] += 1
            block['routes'][outcome['route']] += 1
            if subtype:
                subtype_block = block['per_defect'].setdefault(subtype, {
                    'total': 0,
                    'raw': {'PASS': 0, 'DEFECTIVE': 0, 'REVIEW': 0},
                    'routes': {'accept': 0, 'review': 0, 'reject': 0},
                })
                subtype_block['total'] += 1
                subtype_block['raw'][outcome['verdict']] += 1
                subtype_block['routes'][outcome['route']] += 1
            predictions.append({
                'board_id': board_id,
                'truth': truth,
                'category': category,
                'subtype': subtype,
                **outcome,
            })
        results[backend_name] = {
            'seconds': time.time() - t0,
            'categories': summary,
            'num_boards': num_boards,
        }
        if predictions_dir:
            path = Path(predictions_dir) / f'synthetic_{backend_name}.json'
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, 'w', encoding='utf-8') as handle:
                json.dump(predictions, handle, indent=2)
    return results


def evaluate_gazebo(backends, gazebo_dir, decision_min_confidence):
    images = {}
    if gazebo_dir:
        for name in GAZEBO_EXPECTED:
            for suffix in ('.png', '.jpg', '.jpeg'):
                path = Path(gazebo_dir) / f'{name}{suffix}'
                if path.exists():
                    images[name] = path
                    break
    results = {}
    for frame_name, path in images.items():
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            continue
        expected_category, expected_defect = GAZEBO_EXPECTED[frame_name]
        frame_result = {
            'path': str(path),
            'expected_category': expected_category,
            'expected_defect': expected_defect,
            'backends': {},
        }
        for backend_name, backend in backends.items():
            outcome = outcome_to_dict(
                backend.inspect(image), decision_min_confidence)
            frame_result['backends'][backend_name] = outcome
        results[frame_name] = frame_result
    return results


def write_csvs(output_dir, synthetic, gazebo):
    with open(output_dir / 'synthetic_by_backend.csv', 'w', newline='',
              encoding='utf-8') as handle:
        fields = ['backend', 'category', 'total', 'raw_pass', 'raw_defective',
                  'raw_review', 'route_accept', 'route_review', 'route_reject']
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for backend, data in synthetic.items():
            for category, block in data['categories'].items():
                writer.writerow({
                    'backend': backend, 'category': category,
                    'total': block['total'],
                    'raw_pass': block['raw']['PASS'],
                    'raw_defective': block['raw']['DEFECTIVE'],
                    'raw_review': block['raw']['REVIEW'],
                    'route_accept': block['routes']['accept'],
                    'route_review': block['routes']['review'],
                    'route_reject': block['routes']['reject'],
                })
    with open(output_dir / 'gazebo_predictions.csv', 'w', newline='',
              encoding='utf-8') as handle:
        fields = ['frame', 'expected_category', 'expected_defect', 'backend',
                  'verdict', 'defect_type', 'confidence', 'route', 'report']
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for frame_name, data in sorted(gazebo.items()):
            for backend, outcome in data['backends'].items():
                writer.writerow({
                    'frame': frame_name,
                    'expected_category': data['expected_category'],
                    'expected_defect': data['expected_defect'],
                    'backend': backend,
                    'verdict': outcome['verdict'],
                    'defect_type': outcome['defect_type'],
                    'confidence': f'{outcome["confidence"]:.4f}',
                    'route': outcome['route'],
                    'report': outcome['report'],
                })


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--gazebo-dir', default='')
    parser.add_argument('--bare-model', required=True)
    parser.add_argument('--bare-thresholds', required=True)
    parser.add_argument('--solder-model', required=True)
    parser.add_argument('--solder-thresholds', required=True)
    parser.add_argument('--bare-imgsz', type=int, default=1024)
    parser.add_argument('--solder-imgsz', type=int, default=800)
    parser.add_argument('--num-synthetic', type=int, default=120)
    parser.add_argument('--device', default='0')
    parser.add_argument('--decision-min-confidence', type=float, default=0.6)
    parser.add_argument('--synthetic-predictions-dir',
                        default='Local/vision-data/predictions')
    return parser.parse_args()


def main():
    args = parse_args()
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    backends = make_backends(args)

    print(f'Evaluating synthetic feeder set ({args.num_synthetic} boards)...')
    synthetic = evaluate_synthetic(
        backends, args.num_synthetic, args.decision_min_confidence,
        predictions_dir=(args.synthetic_predictions_dir or ''))
    for backend, data in synthetic.items():
        print(f'  {backend}: {data["seconds"]:.1f}s')

    print('Evaluating Gazebo camera frames...')
    gazebo = evaluate_gazebo(
        backends, args.gazebo_dir, args.decision_min_confidence)

    summary = {
        'environment': {
            'python': platform.python_version(),
            'platform': platform.platform(),
            'opencv': cv2.__version__,
            'numpy': np.__version__,
        },
        'models': {
            'bare': {
                'path': args.bare_model,
                'sha256': sha256_file(args.bare_model),
                'imgsz': args.bare_imgsz,
                'thresholds': args.bare_thresholds,
                'thresholds_sha256': sha256_file(args.bare_thresholds),
            },
            'solder': {
                'path': args.solder_model,
                'sha256': sha256_file(args.solder_model),
                'imgsz': args.solder_imgsz,
                'thresholds': args.solder_thresholds,
                'thresholds_sha256': sha256_file(args.solder_thresholds),
            },
        },
        'decision_min_confidence': args.decision_min_confidence,
        'synthetic': synthetic,
        'gazebo': gazebo,
    }
    with open(output_dir / 'cell_summary.json', 'w', encoding='utf-8') as handle:
        json.dump(summary, handle, indent=2, sort_keys=True)
    write_csvs(output_dir, synthetic, gazebo)
    if gazebo:
        print(f'Captured {len(gazebo)} Gazebo frames evaluated.')
    else:
        print('No Gazebo frames found; synthetic results only.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
