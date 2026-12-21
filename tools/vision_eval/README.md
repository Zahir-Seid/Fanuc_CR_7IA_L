# Vision evaluation tools

Reproducible evaluation for the YOLO26 PCB defect detectors and the cell's
inspection backends. Third-party weights and datasets live only under
`Local/vision-data/` (gitignored); aggregate results and figures are copied to
`docs/assets/vision/`.

## Environment

Use the project virtualenv, which has `torch` (CUDA), `ultralytics`, `opencv`,
`numpy` and `matplotlib`:

```bash
cd <repo>
Local/.venv/bin/python -c "import torch, ultralytics; print(torch.cuda.is_available())"
```

Sourcing ROS 2 is needed only for `evaluate_cell.py` (it imports the pipeline
backends and ROS message packages).

## Held-out test splits

```bash
tools/vision_eval/evaluate_yolo.py \
  --model-path Local/vision-data/weights/pcb-bare-board-defect-detection-yolo26s.pt \
  --dataset-root Local/vision-data/bare/dataset/final_bare \
  --thresholds Local/vision-data/bare/thresholds.json \
  --imgsz 1024 --device 0 --batch 4 \
  --model-name pcb-bare-board-yolo26s \
  --output-dir Local/vision-data/results/bare \
  --save-predictions Local/vision-data/predictions/bare_test_predictions.json

tools/vision_eval/evaluate_yolo.py \
  --model-path Local/vision-data/weights/pcb-solder-defect-detection-yolo26m.pt \
  --dataset-root Local/vision-data/solder/dataset/final_solder \
  --thresholds Local/vision-data/solder/thresholds.json \
  --imgsz 800 --device 0 --batch 4 \
  --model-name pcb-solder-defect-yolo26m \
  --output-dir Local/vision-data/results/solder \
  --save-predictions Local/vision-data/predictions/solder_test_predictions.json
```

Outputs per model: `summary.json` (Ultralytics validation mAP, per-class AP,
image-level PASS/DEFECTIVE operating point, routing counts, environment/hashes),
`per_class.csv` and `threshold_sweep.csv`.

`evaluate_yolo.py` runs plain whole-image inference (`model.val` / `model.predict`),
matching the deployed `YoloBackend`. The upstream repositories' published test
tables use the same checkpoints with their own dataset release/tiling pipeline;
the validation report records the comparison and the caveat.

## Gazebo frames and cross-domain evaluation

Capture one raw `/camera/image` frame per board variant while the cell runs its
three-cycle OpenCV regression:

```bash
cd <repo>
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash

timeout -s INT -k 10s 240s \
  ros2 launch fanuc_cr7ia_l_bringup cell.launch.py headless:=true \
  cycles:=3 variants:=board_ok,board_missing_pad,board_bridge \
  > /tmp/opencode/cell_headless.log 2>&1 &
Local/.venv/bin/python tools/vision_eval/capture_gazebo_frames.py \
  --output-dir Local/vision-data/gazebo_frames
```

Then compare the OpenCV baseline and both YOLO models on 120 deterministic
synthetic feeder boards and the captured Gazebo frames:

```bash
Local/.venv/bin/python tools/vision_eval/evaluate_cell.py \
  --bare-model Local/vision-data/weights/pcb-bare-board-defect-detection-yolo26s.pt \
  --bare-thresholds Local/vision-data/bare/thresholds.json \
  --solder-model Local/vision-data/weights/pcb-solder-defect-detection-yolo26m.pt \
  --solder-thresholds Local/vision-data/solder/thresholds.json \
  --gazebo-dir Local/vision-data/gazebo_frames \
  --num-synthetic 120 --device 0 \
  --output-dir Local/vision-data/results/cell \
  --synthetic-predictions-dir Local/vision-data/predictions
```

`evaluate_cell.py` always uses `decision_min_confidence=0.6` unless
`--decision-min-confidence` is given; the YOLO routing mismatch with the
decision node default is part of the report.

## Aggregates and figures in the repo

After copying the aggregate JSON/CSV files (never the raw images, weights or
per-image prediction dumps) under `docs/assets/vision/`, regenerate the figures:

```bash
tools/vision_eval/make_figures.py \
  --bare-dir docs/assets/vision/bare \
  --solder-dir docs/assets/vision/solder \
  --cell-json docs/assets/vision/cell/cell_summary.json \
  --out-dir docs/assets/vision/figures
```
