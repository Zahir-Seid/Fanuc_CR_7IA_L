# Vision model validation

This note records the validation of the inspection models on held-out real
PCB photographs, the cross-domain check on the simulated cell, and the live
inspection-camera display in Gazebo.

The default Gazebo inspection backend remains the classical OpenCV detector;
the YOLO backend is selectable and was validated on real images. The ResNet
checkpoint is not available locally, so it is marked **unvalidated** and has
no metrics reported here.

## 1. Artifacts and provenance

Third-party weights, datasets and thresholds are kept under
`Local/vision-data/` (gitignored). Only aggregate JSON/CSV results and figures
are committed under `docs/assets/vision/`.

| Artifact | Model / source | Test split | Validation status |
| --- | --- | --- | --- |
| Bare-board detector | `pcb-bare-board-defect-detection-yolo26s.pt` (YOLO26s, [source](https://github.com/ParsaVictor/pcb-bare-board-defect-detection-yolo26)) | 1017 images, 170 empty, 2404 boxes, 7 classes | validated on held-out real test split |
| Solder detector | `pcb-solder-defect-detection-yolo26m.pt` (YOLO26m, [source](https://github.com/ParsaVictor/pcb-solder-defect-detection-yolo26)) | 686 images, 427 empty, 663 boxes, 8 of 9 classes present (`oxidation` absent) | validated on held-out real test split |
| Solder thresholds | `Local/vision-data/solder/thresholds.json` (global `0.228`) | - | used as published |
| Bare thresholds | `Local/vision-data/bare/thresholds.json` (global `0.465`) | - | used as published |
| ResNet-18 bare-board classifier | `resnet` backend in `inspection_node.py` | - | **unvalidated** - checkpoint unavailable |

SHA256 of the evaluated artifacts:

```text
bare   weights   35f38b2c6dbdd4a4c71cf206fdd9589d0f30ef552de3a31e75ac650539f2da7f
bare   thresholds 9ecbe3abb7331cf9b0f1291aef31ca3cf27940e56b51951fc535d39fa91b824c
solder weights   78ab4614411aff641756a077a862749488f30509aa5a06cfacd64f64f44246c6
solder thresholds 28a3f8e93e99985d2c5c9a8f646c54a72d131a9d477b6568a3eff16bedef6ae7
```

Evaluation environment: Python 3.12.3, torch 2.15.0+cu132, Ultralytics
8.4.236, OpenCV 5.1.0, NumPy 2.5.5, NVIDIA GeForce GTX 1650, CUDA available.
`Local/.venv` provides torch/ultralytics/OpenCV (`include-system-site-packages`
so ROS 2 imports work when `/opt/ros/jazzy/setup.bash` is sourced).

## 2. Method

`tools/vision_eval/evaluate_yolo.py` mirrors the deployed `YoloBackend`:

- whole-image inference (no tiling or crop), `imgsz=1024` for bare board and
  `imgsz=800` for solder, `iou=0.7`, `device=0`, batch 4;
- Ultralytics `model.val` on the held-out test split for mAP@50 and
  mAP@50-95 (per-class AP uses the Ultralytics protocol);
- `model.predict` collected at `conf>=0.01`, then filtered by the published
  per-class thresholds (`conf >= threshold[class]`, falling back to the global
  threshold). A detections-free image is `PASS`; any surviving detection is
  `DEFECTIVE` (deployed backend confidence is the highest surviving detection
  confidence, and `1.0` for `PASS`);
- `decision_node` routing at `min_confidence=0.6`: `DEFECTIVE` with
  confidence `>=0.6` goes to `reject`, below `0.6` to `review`; `PASS` goes to
  `accept`;
- image-level metrics treat empty-label images as clean and box-bearing images
  as defective. The primary metric is defective-image recall, i.e.
  `1 - false negative rate`;
- per-class box P/R/F1 uses greedy per-class matching at IoU 0.5;
- `threshold_sweep.csv` applies one global threshold to every detection
  (ignoring per-class thresholds) to show the recall/precision trade-off. It is
  a sweep diagnostic, not the deployed operating point.

The upstream repositories document their own dataset release and tiled
high-resolution inference path; the numbers below are measured with the
deployed whole-image path on the extracted test splits, so they are not
claimed as a reproduction of the upstream published tables.

## 3. Held-out test results

### Overall

| Metric | Bare board YOLO26s | Solder YOLO26m |
| --- | ---: | ---: |
| Test images (empty / box-bearing) | 1017 (170 / 847) | 686 (427 / 259) |
| Ground-truth boxes | 2404 | 663 |
| mAP@50 | 0.9264 | 0.8828 |
| mAP@50-95 | 0.6115 | 0.6381 |
| Image-level recall | 0.7780 | 0.9189 |
| Image-level false negative rate | 0.2220 | 0.0811 |
| Image-level precision | 0.9635 | 0.9958 |
| Image-level false positive rate | 0.1471 | 0.0023 |
| Image-level F1 | 0.8609 | 0.9558 |
| Prediction pass, whole split (s) | 65.8 | 179.9 |

Decision routing at `min_confidence=0.6`:

| Ground truth | Route | Bare board | Solder |
| --- | --- | ---: | ---: |
| defective | accept (missed defect) | 188 | 21 |
| defective | review (low confidence) | 86 | 22 |
| defective | reject | 573 | 216 |
| clean | accept | 145 | 426 |
| clean | review | 10 | 1 |
| clean | reject (false reject) | 15 | 0 |

For the bare-board model, 22.2% of defective boards produce no detection above
their class threshold and are accepted automatically, and another 86 of 847
defective boards are sent to review because the surviving confidence is below
0.6. The solder model is much stronger at image level, with one false positive
across 427 clean images.

### Per-class operating points

Bare board (`thresholds.json` thresholds):

| Class | Threshold | Box precision | Box recall | AP@50-95 | TP / FP / FN |
| --- | ---: | ---: | ---: | ---: | ---: |
| missing_hole | 0.745 | 0.9481 | 0.5252 | 0.5881 | 73 / 4 / 66 |
| mouse_bite | 0.484 | 0.9482 | 0.8299 | 0.5526 | 366 / 20 / 75 |
| open_circuit | 0.770 | 0.9867 | 0.1686 | 0.5520 | 74 / 1 / 365 |
| short | 0.406 | 0.8614 | 0.7709 | 0.4887 | 286 / 46 / 85 |
| spur | 0.382 | 0.8908 | 0.9043 | 0.5510 | 359 / 44 / 38 |
| spurious_copper | 0.330 | 0.8646 | 0.9119 | 0.6679 | 383 / 60 / 37 |
| pin_hole | 0.571 | 0.9700 | 0.9848 | 0.8802 | 194 / 6 / 3 |

Solder (`thresholds.json` thresholds):

| Class | Threshold | Box precision | Box recall | AP@50-95 | TP / FP / FN |
| --- | ---: | ---: | ---: | ---: | ---: |
| insufficient_solder | 0.297 | 0.8310 | 0.9516 | 0.5205 | 177 / 36 / 9 |
| excess_solder | 0.349 | 0.8182 | 0.8609 | 0.5472 | 99 / 22 / 16 |
| solder_bridge | 0.417 | 0.9938 | 0.8840 | 0.6144 | 160 / 1 / 21 |
| solder_void | 0.249 | 0.5714 | 0.2857 | 0.5788 | 8 / 6 / 20 |
| missing_component | 0.381 | 0.9211 | 0.9459 | 0.7669 | 70 / 6 / 4 |
| shifted_component | 0.389 | 0.7949 | 1.0000 | 0.8762 | 31 / 8 / 0 |
| burn | 0.224 | 0.5806 | 0.5625 | 0.5093 | 18 / 13 / 14 |
| physical_damage | 0.214 | 0.9375 | 0.9375 | 0.6917 | 15 / 1 / 1 |
| oxidation | 0.228 | 0.0000 | 0.0000 | n/a | 0 / 1 / 0 (no test GT boxes) |

Observations:

- The published thresholds were tuned on validation and do not transfer
  uniformly to the test split. Most visibly, bare-board `open_circuit` at 0.77
  loses 83% of its boxes (box recall 0.169), `missing_hole` at 0.745 reaches
  0.525, and solder `solder_void` at 0.249 reaches 0.286. Re-tuning or a
  stronger validation split is needed before production use.
- The solder test set contains no `oxidation` ground-truth boxes (one false
  positive was still counted), so oxidation recall is unmeasured.
- The global-threshold sweep illustrates the safety trade-off. For bare board:
  at `tau=0.20` image recall 0.958 / FNR 0.043 / precision 0.944 / FPR 0.282;
  at `tau=0.40` recall 0.909 / FNR 0.091 / precision 0.954 / FPR 0.218; at
  `tau=0.60` recall 0.772 / FNR 0.228 / precision 0.978 / FPR 0.088. Lower
  thresholds reduce missed defects at the cost of false rejects. For solder:
  at `tau=0.20` recall 0.950 / FNR 0.050 / precision 0.992 / FPR 0.005;
  at `tau=0.40` recall 0.849 / FNR 0.151 / precision 1.000 / FPR 0.000.

![Threshold sweep](../assets/vision/figures/threshold_sweeps.png)

![Per-class metrics](../assets/vision/figures/per_class_metrics.png)

Aggregate data: [`summary.json`](../assets/vision/bare/summary.json),
[`per_class.csv`](../assets/vision/bare/per_class.csv),
[`threshold_sweep.csv`](../assets/vision/bare/threshold_sweep.csv) and the same
three files under [`solder/`](../assets/vision/solder/).

## 4. Cross-domain evaluation on the cell

`tools/vision_eval/evaluate_cell.py` compares the deployed OpenCV baseline,
the bare-board YOLO26s model and the solder YOLO26m model on:

1. 120 deterministic synthetic feeder boards (`board_feeder.render_board`,
   `PCB-0001`..`PCB-0120`: 48 clean, 57 defective = 30 missing pad + 27 solder
   bridge, 15 blurred/uncertain); and
2. three real 640x480 frames captured from the Gazebo inspection camera
   (`/camera/image`) during a three-cycle headless cell run: `board_ok`,
   `board_missing_pad`, `board_bridge`.

### Synthetic feeder set (120 boards)

| Backend | Clean: raw PASS / DEFECTIVE / REVIEW | Defective: raw PASS / DEFECTIVE / REVIEW | Uncertain: raw PASS / DEFECTIVE / REVIEW | Clean routes accept / review / reject | Defective routes accept / review / reject |
| --- | --- | --- | --- | --- | --- |
| OpenCV | 48 / 0 / 0 | 0 / 57 / 0 | 0 / 0 / 15 | 48 / 0 / 0 | 0 / 0 / 57 |
| YOLO bare-board | 42 / 6 / 0 | 48 / 9 / 0 | 15 / 0 / 0 | 42 / 3 / 3 | 48 / 6 / 3 |
| YOLO solder | 48 / 0 / 0 | 56 / 1 / 0 | 15 / 0 / 0 | 48 / 0 / 0 | 56 / 1 / 0 |

OpenCV is exact on the synthetic set because the feeder draws the same pad
grid and bridge geometry the classical detector looks for. Both real-photo
YOLO models fail to transfer to these flat rendered boards: the bare-board
model labels only 9 of 57 defective boards as defective (3 rejected, 6 routed
to review) and falsely flags 6 of 48 clean boards; the solder model flags only
one board (`burn`, confidence 0.33, routed to review) and misses the rest.
Both YOLO backends also accept every blurred board as `PASS` because they have
no sharpness/blur gate (OpenCV routes them to `review`).

![Cross-domain synthetic routing](../assets/vision/figures/cross_domain_routing.png)

![Cross-domain raw verdicts](../assets/vision/figures/cross_domain_raw_verdicts.png)

### Gazebo camera frames

| Frame | Expected | OpenCV | YOLO bare-board | YOLO solder |
| --- | --- | --- | --- | --- |
| `board_ok` | clean | PASS, conf 1.00 -> accept | PASS -> accept | PASS -> accept |
| `board_missing_pad` | defective `missing_pad` | DEFECTIVE `missing_pad`, conf 1.00 -> reject | PASS -> accept (missed) | PASS -> accept (missed) |
| `board_bridge` | defective `solder_bridge` | DEFECTIVE `solder_bridge`, conf 1.00 -> reject | PASS -> accept (missed) | PASS -> accept (missed) |

Only three Gazebo frames are captured, so this is an illustrative
cross-domain check, not a statistically meaningful benchmark. The finding is
consistent with the synthetic set: rendered flat-colour boards are outside the
training distribution of the real-photo detectors. **Therefore OpenCV remains
the default backend for the Gazebo cell**, while YOLO is available and
validated for real camera images (see section 5). Raw frames, per-image
predictions and the summary live in `Local/vision-data/`; aggregate results
are in [`cell/cell_summary.json`](../assets/vision/cell/cell_summary.json),
[`synthetic_by_backend.csv`](../assets/vision/cell/synthetic_by_backend.csv)
and [`gazebo_predictions.csv`](../assets/vision/cell/gazebo_predictions.csv).

## 5. Live inspection camera display in Gazebo

The Gazebo GUI now shows the real rendered inspection camera picture in a
large floating **Inspection Camera** panel (`ImageDisplay` plugin, 640x520,
anchored top-right of the 3D View), not a texture on the PCB model.

- [`factory.sdf`](../../ros2_ws/src/fanuc_cr7ia_l_gazebo/world/factory.sdf)
  defines the `<gui>` layout and the `ImageDisplay` plugin subscribed to
  `/inspection/image_annotated`.
- `cell.launch.py` and `factory.launch.py` start
  [`inspection_viewer.py`](../../ros2_ws/src/fanuc_cr7ia_l_pipeline/scripts/inspection_viewer.py),
  bridge raw `/camera/image` from Gazebo to ROS, and bridge
  `/inspection/image_annotated` back from ROS to Gazebo. Headless launches skip
  the viewer.
- The viewer subscribes to `/camera/image`, `/pcb/inspection_result` and the
  new `/cell/board_at_stop` `std_msgs/Bool` published by `cell_manager`
  (true only while a board is waiting at the camera stop). It overlays a
  colour-coded verdict banner (`PASS` green, `DEFECTIVE` red, `REVIEW` amber),
  confidence, the target bin (mirroring `decision_min_confidence` so the
  displayed bin matches the actual routing), a footer with defect
  type/report/board id, a marker at the defect location for OpenCV, and every
  surviving YOLO bounding box with its class and confidence. `InspectionResult`
  carries the detection labels, confidences and normalized boxes.
- Outside the inspection stop the panel shows the raw scene with an idle
  banner; while a board is at the stop but before a result arrives it shows
  `INSPECTING ...`. This prevents a stale verdict from an empty camera frame
  from being displayed.
- `cell.launch.py` launch options: `inspection_view:=annotated` (default),
  `inspection_view:=raw` (show the unannotated camera image) or
  `inspection_view:=off` (do not start the viewer). The raw ROS topic
  `/camera/image` remains unchanged for other consumers.
- The three coloured decision bins rest on a static grey support table
  (tabletop `0.16 x 0.66 x 0.03 m` plus four legs) in `factory.sdf`, also
  added to the MoveIt planning scene; `factory.sdf` shows the bins sitting on
  the table instead of floating at z = 0.6 m.

![Live rendered inspection camera panel in Gazebo](../assets/vision/figures/gazebo_inspection_view.png)

### Real dataset image in the panel

For the presentation view, `cell.launch.py` can show real held-out dataset
images in the panel instead of the rendered camera frames while keeping the
same Gazebo panel, YOLO backend and full sorting cycle. `./start.sh [bare|solder]`
and `./start.zsh [bare|solder]` wrap this with the model and thresholds:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch fanuc_cr7ia_l_bringup cell.launch.py \
  inspection_source:=dataset \
  dataset_dir:=$PWD/Local/vision-data/bare/dataset/final_bare/images/test \
  inspection_backend:=yolo \
  inspection_model:=$PWD/Local/vision-data/weights/pcb-bare-board-defect-detection-yolo26s.pt \
  inspection_thresholds:=$PWD/Local/vision-data/bare/thresholds.json \
  inspection_imgsz:=1024 inspection_device:=0 \
  inspection_python:=$PWD/Local/.venv/bin/python \
  decision_min_confidence:=0.0
```

`dataset_feeder.py` reads images only from the given local directory (under
gitignored `Local/`) and publishes `pcb/board_id` plus exactly one frame on
`/inspection/source/image` each time `/cell/board_at_stop` goes true
(`dataset_shuffle:=true` gives a deterministic shuffled order). One dataset
photo is therefore inspected per board cycle. The viewer matches each
`InspectionResult` to that image's board id, resizes large photos to fit the
panel, draws all surviving YOLO boxes, and shows only the belt grey while no
board is at the stop. The photo is shown alone for `result_delay` seconds
(5 s default) before the verdict appears, and the result stays on the panel
until `inspection_hold` seconds (10 s default, counted from arrival) have
elapsed. The cell manager, MoveIt and the arm run as in the default cell, so
the board is sorted into the bin decided from the real photo. The default
remains `inspection_source:=sim`.

![Real dataset PCB photo with YOLO detection box in the Gazebo panel](../assets/vision/figures/gazebo_dataset_view.png)

A 6-minute recording of the full cell (belt, panel, decision and arm sorting)
is at [`../assets/vision/video/pipeline_demo.mp4`](../assets/vision/video/pipeline_demo.mp4).

Synthetic viewer overlays (PASS and DEFECTIVE with defect-location marker):

![Viewer PASS example](../assets/vision/figures/viewer_pass_example.png)

![Viewer DEFECTIVE example](../assets/vision/figures/viewer_defect_example.png)

Validated on `experiment/vision-validation`:

- Headless three-cycle regression with the bin support table:
  `ros2 launch fanuc_cr7ia_l_bringup cell.launch.py headless:=true cycles:=3 variants:=board_ok,board_missing_pad,board_bridge`
  routed `board_ok -> accept`, `board_missing_pad -> reject (missing_pad)`,
  `board_bridge -> reject (solder_bridge)`, unchanged from the OpenCV
  baseline.
- GUI run (`headless:=false cycles:=1 variants:=board_ok`) with a clean
  process set rendered the real rendered camera image in the Gazebo panel
  with the `PASS | conf 1.00 | bin: accept | no defect | 12/12 pads, no
  bridges` overlay (screenshot above).
- Dataset-mode cell run (headless, two cycles, bare-board YOLO26s,
  `inspection_source:=dataset dataset_dir:=<two test images>`): the first
  board arrived at the stop, `01_clean` was shown and inspected as `PASS`,
  and the board was sorted into `accept`; the second arrival showed
  `02_short` (`DEFECTIVE`, confidence 0.55, `short`), routed to `reject`,
  and the board was sorted into `reject`. Exactly one dataset image was
  consumed per cycle.
- GUI dataset run with the same setup: the Inspection Camera panel is blank
  while no board is at the stop, shows the real short-circuit photo with the
  `short 0.55` box, `DEFECTIVE`, `conf 0.55`, `bin: reject` and board id
  while the board waits (screenshot above; `decision_min_confidence:=0.0`),
  then clears when the board leaves.
- ROS smoke test under `Local/.venv/bin/python` with the YOLO backend
  (`pipeline.launch.py sim:=false dry_run:=true inspection_backend:=yolo ...`)
  loaded the model on GPU, logged
  `inspection backend: yolo (imgsz=800, thresholds=..., device=0)` and
  published `InspectionResult`s consumed by `decision_node`.
- Missing dependencies/weights fail fast: system Python without `ultralytics`
  exits with `[FATAL] backend:=yolo needs ultralytics`, and a missing weights
  file exits with `[FATAL] cannot load YOLO weights ...`.

### Running YOLO in the pipeline

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash

# Example: solder detector, logic-only run (no simulation)
ros2 launch fanuc_cr7ia_l_pipeline pipeline.launch.py sim:=false dry_run:=true \
  period:=2.0 \
  inspection_backend:=yolo \
  inspection_model:=$PWD/Local/vision-data/weights/pcb-solder-defect-detection-yolo26m.pt \
  inspection_thresholds:=$PWD/Local/vision-data/solder/thresholds.json \
  inspection_imgsz:=800 inspection_device:=0 \
  inspection_python:=$PWD/Local/.venv/bin/python \
  decision_min_confidence:=0.0
```

The same `inspection_*` arguments exist on `cell.launch.py` (where the default
`inspection_python` is empty and uses the system interpreter for OpenCV).
`inspection_python` is passed to ROS 2 launch as the node command prefix, so
`Local/.venv/bin/python` is prepended to `inspection_node.py`.

Note on `decision_min_confidence`: per-class thresholds are applied inside
`YoloBackend`; surviving detections can still have confidence below 0.6 (for
example the solder thresholds go down to 0.214). With the default `0.6`,
`decision_node` safely routes those to `review`; setting it to `0.0` rejects
every surviving detection. Choose the policy deliberately (the held-out and
cross-domain tables above use `0.6` for the decision routing counts).

## 6. Limitations and next work

- **ResNet-18**: unvalidated; no checkpoint is present, so no metrics are
  claimed.
- **Threshold transfer**: class thresholds tuned on validation hurt several
  test classes (`open_circuit`, `missing_hole`, `solder_void`); re-tune on a
  representative validation set and report per-class recall before deployment.
- **Whole-image inference**: industrial cameras will need tiling/ROI crops
  (the upstream bare-board repository tiles large photos in its `predict.py`).
  The deployed backend currently does whole-image inference only.
- **Blur/quality gate**: YOLO backends accept out-of-focus images; add a
  Laplacian-variance gate (as OpenCV uses) to route uncertain frames to
  `review`.
- **Domain gap**: real-photo models do not transfer to the flat synthetic
  Gazebo boards; fine-tuning on rendered images or using the real camera
  domain is future work. The synthetic/Gazebo check is small (120 + 3 frames).
- **Latency**: batched GTX 1650 prediction took 65.8 s for 1017 bare-board
  images and 179.9 s for 686 solder images; single-frame ROS inference was
  ~0.27 s at `imgsz=800`. A live 10 Hz camera would need decimated frames or
  inspection only at the stop.
- **Presentation source**: the dataset presentation mode feeds one supplied
  image per inspection stop; the simulated board (not the pictured one) is
  what the arm sorts. Dataset photos are shown whole-frame (no tiling), so
  small defects in high-resolution photos are not pre-cropped.
- **Vision-guided picking** is not implemented; it remains the documented
  future work in [`factory-cell.md`](factory-cell.md).

## 7. Reproducing

See [`tools/vision_eval/README.md`](../../tools/vision_eval/README.md) for
the full command sequence: held-out split evaluation, Gazebo frame capture
(`capture_gazebo_frames.py`), cross-domain evaluation (`evaluate_cell.py`) and
figure generation (`make_figures.py`). Re-running overwrites only the
gitignored `Local/vision-data/results/` and `predictions/`; copy aggregate
JSON/CSV (never raw datasets, weights or per-image dumps) to
`docs/assets/vision/` to update the committed results.
