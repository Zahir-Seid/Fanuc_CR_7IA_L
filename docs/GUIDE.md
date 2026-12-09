# FANUC CR-7iA/L — Project Guide

> **Start here.** This guide holds the authoritative project context: verified
> model data, conventions, decisions already made, what is finished, and what is
> left. It was distilled from the working session of 4 Dec 2026 and updated
> 9 Dec 2026. **Project deadline: 15 Dec 2026.**

---

## 0. How to work with this user (preferences learned)
- **Discuss before generating** files (tex / MATLAB / code) when a direction is open — the user asked for this twice. When the task is clear ("continue", "give me X"), just do it.
- **Token/length conscious.** Results first, short explanations, a table when it helps. Don't narrate process.
- **Be honest about verification.** Say what was verified (and how) vs assumed. Never present assumptions as manufacturer data. I verified every formula numerically in Python **before** writing it into the report; do the same for new maths/code.
- The user works with **AI-agent assistance** and runs things themselves; they will paste console output (text preferred over screenshots).
- Don't mention the course name unless needed (it's an introductory robotics course; the teacher said "up your game, don't limit yourselves" and there may be a research opportunity).
- The current workstation is **Ubuntu 24.04** with **ROS 2 Jazzy**; the report was originally authored from **Windows** (`E:\Research\FANUC CR-7iAL\Matlab`). GPU: **GTX 1650 (4 GB)**.

---

## 1. Project in one paragraph
Original assignment: **"Design, modeling and simulation of the FANUC CR-7iA/L collaborative robot"** (6-axis, 7 kg payload, 911 mm reach). Required components: **(1) formal documentation up to Trajectory** (progress submission was due 17 Nov), **(2) MATLAB simulation, (3) ROS implementation**; control: independent joint control acceptable, **centralized control earns bonus** (done). Added scope (user's idea, teacher encouraged): an **industrial PCB inspection + robotic sorting** demo: AI inspection → decision engine (PASS / DEFECTIVE / REVIEW + defect location + report) → ROS 2 task → MoveIt 2 picks the PCB and sorts it (accepted / rejected / review bin) in **Gazebo**; RViz for animation.

---

## 2. STATUS — what is DONE (original assignment, everything except ROS)
Report (LaTeX, 44 pages) and MATLAB (toolbox-free, **now run by the user: all reference values reproduced**):

| Part | Section | Content | Verified |
|---|---|---|---|
| 1 | 0 | Robot specs, axis data, link geometry, nomenclature | datasheet screenshots from user |
| 1 | 1–5 | Frames, position (Cartesian/cyl/sph/homogeneous), operators, orientation (R, fixed angles, Euler ZYZ, FANUC W-P-R, axis-angle, quaternion), FK with **standard & modified DH** | Python + MATLAB (std = mod to 1e-13) |
| 2 | 6 | IK: algebraic, geometric, kinematic decoupling, inverse-transformation; 8 solutions | 300/300 round trip, err 7e-13 mm |
| 2 | 7 | Geometric & analytic Jacobian, inverse diff. kinematics (J⁻¹, DLS, Newton), singularities (closed-form det), statics τ = Jᵀw | det formula checked 200 poses |
| 2 | 8 | Trajectories: cubic, quintic, LSPB, spline (C²), 4-3-4, parabolic blends, Cartesian line + SLERP, IK tracking | numerically checked |
| 3 | 9 | Dynamics: Euler–Lagrange, Newton–Euler, CAD-based model, inverse dynamics along a trajectory | EL vs NE 5.5e-9 N·m |
| 4 | 10 | Control: independent PID, PD+gravity, centralized computed torque; 3 scenarios | MATLAB results in report |

Abstract text was given in chat (user inserts it manually; see §8).

### Key results to remember
- Zero pose (q=0): flange at **[550, 0, 805] mm**, R06 rows (0,0,1),(0,−1,0),(1,0,0) → **tool axis = +x0 at zero**; zero pose is a **wrist singularity (q5=0)** and a **W-P-R singularity (P=−90°)**.
- Sample pose q=[30,20,−40,10,50,−15]° → p=[559.46, 335.29, 880.88] mm; R06 = [[0.3342 0.6526 0.6800],[0.3628 −0.7550 0.5462],[0.8699 0.0642 −0.4891]]. **Use as a URDF/MoveIt FK acceptance test.**
- |det J| = ρ_w·a2·L3·|sin(q3+δ)|·|sin q5|; L3=421.46 mm, δ=85.24°, max reach from J1 = 911.46 mm.
- Control (worst joint max error, deg): computed torque 0.0008 / 0.15 / 1.54; PD+gravity 0.124 / 0.32 / 1.35; PID 3.34 / 2.44 / 2.43 for scenarios S1/S2/S3 (S3 = + assumed friction). PID wins on J6 under friction (integral action).
- Peak torque with 7 kg payload along the example move: J2 ≈ 103 N·m (gravity dominates).

---

## 3. THE ROBOT MODEL (single source of truth)
**Units mm / rad. Frame {0} = base frame on the J1 axis, z0 up, x0 forward, 127 mm above the mounting surface.** (J2 axis is 457 mm above the mounting surface.)

**Datasheet (user-supplied FANUC sheets):** payload 7 kg, reach 911 mm, repeatability ±0.01 mm (ISO 9283), mass 55 kg (no controller), IP67 (wrist + J3 arm), 0.5 kW avg, joint travel J1 340° (360 opt.), J2 166°, J3 383° (another sheet says 384°), J4 380°, J5 240°, J6 720°; **joint speed 500°/s all axes**; max Cartesian speed 1000 mm/s (collab default limit 500 mm/s); wrist allowable moment/inertia J4,J5 16.6 N·m / 0.47 kg·m², J6 9.4 N·m / 0.15 kg·m².

**Standard DH** (θ = q + offset; rows [θ_off, d, a, α]):
```
J1: 0      d=330  a=50   α=-90°
J2: -90°   d=0    a=440  α=0
J3: 0      d=0    a=35   α=-90°
J4: 0      d=420  a=0    α=+90°
J5: 0      d=0    a=0    α=-90°
J6: 0      d=80   a=0    α=0
```
**Modified DH** (rows [α_{i-1}, a_{i-1}, θ_off, d]): [0,0,0,330], [−90,50,−90,0], [0,440,0,0], [−90,35,0,420], [90,0,0,0], [−90,0,0,80]. Both give identical T06.
Model convention: q=0 is the L-pose (upper arm vertical, forearm horizontal forward); **positive q2 tilts the arm forward; positive q3 tilts the forearm downward** (opposite to what the FANUC controller may display — sign/offset mapping to controller J-values NOT determined).

**Joint limits used (rad via deg):** J1 ±170; **J2 [−66, +100]** (from drawing arcs 100°/66°, direction still to confirm); J3 ±191.5, J4 ±190, J5 ±120, J6 ±360 = **PLACEHOLDERS** (symmetric). Another source (an unverified summary the user pasted, not produced by me) claims J3 = 244° rear + 139° front (sums to 383°) → possibly q3∈[−244°,+139°] but side/reference (relative to upper arm vs horizontal) unresolved. Treat as unconfirmed until the manual (FANUC mechanical unit manual B-83774EN) or the ROS-Industrial ROS 1 URDF confirms.

### URDF-ready kinematics at the zero pose (derived from the verified DH; axes by right-hand rule about listed axis)
| Joint | origin xyz in parent link frame [m] | axis |
|---|---|---|
| base_link → link1 (J1) | (0, 0, 0.127 + 0) *(frame {0} is 0.127 above mount)* | (0,0,1) |
| link1 → link2 (J2) | (0.050, 0, 0.330) | (0,1,0) |
| link2 → link3 (J3) | (0, 0, 0.440) | (0,1,0) |
| link3 → link4 (J4) | (0, 0, 0.035) | (1,0,0) |
| link4 → link5 (J5) | (0.420, 0, 0) | (0,1,0) |
| link5 → link6 (J6) | (0, 0, 0) | (1,0,0) |
| link6 → flange/tool0 | (0.080, 0, 0) | fixed; tool z = +x at zero |
Acceptance test: URDF FK at the sample pose must reproduce the numbers above (position within <1e-3 mm). Beware joint-frame orientations: use rpy=0 for all joints so frames stay aligned with {0} at zero pose.

### Dynamic parameters (CAD estimate — NOT measured) — **CAD v3 = FINAL (current)**
Engineer's final model (SolidWorks + C# generator): **robot 55.000 kg** (published 55 kg) + **0.409 kg vacuum plate** (adapter + plate + 4 soft cups; total SolidWorks assembly 55.409 kg). **Origin = centre of the underside of the base plate on the J1 axis = MOUNTING SURFACE; J2 axis at Y=457 (127 pedestal + 330).** So conversion is **z0 = Y − 127 mm** (frame {0} is 127 mm above the mounting surface; robot floor = −0.127 m in {0}). All parts solid aluminium 2700 kg/m³ (estimate; real arm hollow + motors). Base (fixed, 12.53 kg) was reduced to reach 55 kg; **moving links 42.469 kg are unchanged from v2** (+0.409 kg plate on link 6 = 42.879 kg).
| Link | CAD part | mass [kg] | COM X,Y,Z [mm] (CAD, mounting-surface origin) |
|---|---|---|---|
| base | 01_BasePlate + 02_BaseHousing | 2.317 + 10.213 | (0,7.5,0), (−3.9,146.3,0) |
| 1 (J1) | 03_Waist | 9.227 | 12.8, 369.6, 0 |
| 2 (J2) | 04_UpperArm (J2–J3) | 20.737 | 50.0, 622.9, 0 |
| 3 (J3) | 05_ElbowHousing | 3.070 | 71.6, 915.8, 0 |
| 4 (J4) | 06_Forearm | 8.157 | 294.9, 932.0, 0 |
| 5 (J5) | 07_WristHousing | 0.995 | 471.6, 932.0, 0 |
| 6 (J6) | 08_ToolFlange | 0.283 | 526.0, 932.0, 0 |
| tool | 09_VacuumGripper | 0.409 | 565.5, 932.9, 0 (TCP = cup-face centre [583, 932, 0] = **33 mm beyond the flange face (x=550)** along the tool axis) |
Inertias: unchanged parts reuse the exact v2 values; wrist/flange/base from the engineer's console (4 s.f., kg·m²; ask for full-digit export); **gripper inertia is a solid-box ESTIMATE (33×112×110 mm)** — ask the engineer for the true tensor. Sign rule (verified): tensor off-diagonals = −(printed Lxy,Lxz,Lyz) (the console prints the same convention as the SolidWorks dialog: Waist Ixy +1.09e-2 matches +1.087e7 g·mm²) — **confirm with the engineer**. Link-6 inertia about J6 now 1.34e-4 (flange) → ≈1.0e-3 kg·m² with the vacuum plate; **motor armature inertia still missing → add as a flagged assumption**.
**v3 results (Python, URDF-checked to 2e-14):** with plate: diag M(q_sample) = [2.677, 6.267, 0.924, 0.0175, 0.0060, 0.0010]; g = [0, −55.30, −24.69, 0.07, −0.48, 0.0002] N·m; peak torque on the example quintic move: [3.80, 70.60, 22.06, 0.14, 0.48, 0.002] N·m (gravity ≈ all of it). Rated-payload stress case (7 kg incl. tool at 100 mm, no plate): g = [0, −100.09, −59.76, 1.57, −10.74, 0]; peaks [7.55, 116.63, 54.74, 3.05, 10.77, ~0]. **Realistic nominal load = vacuum plate + PCB (≈0.45 kg); 7 kg is a stress test only.**
**Tools delivered:** `urdf_tools/make_urdf.py` (`--cad 3` default; builds URDF with joint_1..6, `tool0` (orientation = DH frame 6), `vacuum_plate`, `tcp`; self-tests FK vs DH to 4e-15), `cr7ial_v3.urdf` (placeholder primitive visuals; STL mesh mode via `--meshes DIR`), `check_urdf.m` (importrobot: FK, TCP, massMatrix, gravityTorque), updated `cr7ial_dyn_params.m` (cad_version 3 default, `gripper` option), `ch9`/`ch10` (v3 expected values; ch10 header values are still v2 prototype numbers).
**Sections 9 and 10 of the report still carry the older (59.84 kg) numbers → regenerate after the user re-runs ch9/ch10 on CAD v3.** Control scenarios: S1 nominal (robot+plate); S2 = rated 7 kg payload (known) with controller arm masses −10 %; S3 = S2 + assumed friction [3,3,1.5,0.2,0.2,0.0001].
Previous CAD versions: v1 = 59.84 kg (origin on mounting surface, old part names); v2 = 55.13 kg (origin at {0} level) — both kept in the scripts for comparison.

---

## 4. Known issues / corrections made (be aware; don't repeat)
1. **Statics sign error found and fixed:** τ = Jᵀw holds for the wrench the flange **exerts**; holding a 7 kg payload gives τ = [0, −47.27, −36.94, +1.55, −10.59, 0] N·m. (Earlier text had opposite signs.)
2. Early speed value (250°/s) and power (1 kW) were wrong → 500°/s and 0.5 kW per datasheet.
3. The user ran a **separate/edited copy** of part1/part2 (another assistant's edits: J3 383°/384° citations, asymmetric J3 limits, 33-page build). **My package does not contain those edits**; if the user merges, the statics fix and the corrected control/dynamics sections must be applied to their copy.
4. **Free-motion check discrepancy:** report (Section 9) says peak joint speed 11.3 rad/s over 1 s; the user's MATLAB driver printed 55.85 rad/s (J5) — probably a longer horizon. Energy drift tiny (1e-9 J) so the model is consistent; just make the text consistent.
5. A line in the user's driver, "controller step at t=1 s: |tau_PID| = 2585 N·m", was not produced by my scripts — unverified; peak torques in the study are ≤121 N·m.
6. My first control scenario S2 (payload unknown to the controller) gave 50–80° wrist errors because inertia-scaled wrist gains are tiny vs real geared wrists; redefined (payload known, arm mass −8 %). Documented as a limitation.
7. **J6 inertia in CAD v2 is only 7.7e-6 kg·m²** (the tool flange alone, 39 g) — unrealistically small (no rotating wrist/motor mass in link 6) → J6 gains (Kp≈0.007 N·m/rad) and J6 results are assumption-sensitive; ask the CAD engineer to add the J6 rotating mass.
8. (RESOLVED in CAD v3) CAD v2 geometry quirk: J2 axis is only 330 mm above the CAD origin/baseplate, but the datasheet puts it **457 mm above the mounting surface** (127 mm base height missing, or the origin is not the mounting surface). No effect on our kinematics/dynamics (frame {0} = CAD origin) but matters for meshes, table height and workspace in Gazebo/RViz: place base_link accordingly (robot floor = 0.127 m below {0}). Ask the engineer which is intended; check also assembly COM relative to the base coordinate system (expected from the parts: ≈ [79.1, 425.1, 0] mm).
9. Mass split changed a lot in v2 (LowerArm 20.7 kg = 49 % of moving mass, forearm 8.2 kg, waist 9.2 kg): all solid aluminium, so still an estimate; gravity torques are higher than in v1 (J2 −52.8 vs −40.5 N·m arm only).

---

## 5. WHAT'S LEFT from the original assignment (besides ROS)
- [ ] **Proofread and merge** the report; insert the user's **MATLAB-exported figures** (placeholders `f16_control_errors.pdf`, `f17_control_summary.pdf` exist); add the **abstract** (see §8); add a real **references** list (FANUC datasheets/brochure, Craig, Spong, Siciliano, DeepPCB, etc.).
- [ ] **Open parameters** (flag as assumptions if unresolved): J3–J6 absolute limits, J2 direction, sign/offset mapping to controller J-values, base-frame origin convention, link inertias (CAD estimate), payload COG, friction.
- [ ] Fix the Section 9 free-motion number (item 4 above) and **regenerate Sections 9–10 numbers/tables for CAD v2** (after the user re-runs the updated MATLAB).
- [ ] Optional MATLAB extras not done: 3-D **animation** of the arm following a trajectory; Robotics Toolbox cross-check results (user has `robotics-toolbox-matlab`; their driver has an optional crosscheck; my `rvt_crosscheck.m` API calls were written from memory and unverified).
- [ ] Final packaging: report PDF + source + code repository + short demo video.
- [ ] Unknown: whether the 17 Nov progress submission was already handed in (assume yes).

---

## 6. NEW SCOPE — ROS 2 + PCB inspection & sorting ("PCB Inspector")
### Decisions already made
- Stack: **ROS 2 Jazzy + MoveIt 2 + Gazebo (Harmonic, the usual Jazzy pairing) + RViz**, Python/PyTorch/OpenCV for inspection. (MuJoCo was discussed; user chose Gazebo; `mujoco_ros2_control` exists for Jazzy if ever needed.) **Do the RViz + MoveIt 2 + mock-hardware tier first** (cannot fail), Gazebo second.
- Environment: Jazzy needs **Ubuntu 24.04**. Recommend **bare-metal dual boot** (VirtualBox = no CUDA, software rendering). Fallback: WSL2 (CUDA + WSLg) or Docker. Pretrained weights exist, so training is optional (Colab/Kaggle if needed); inference fits on GTX 1650.
- **No maintained ROS 2 CR-7iA/L package found**: ROS-Industrial `fanuc_cr7ia_support`/`fanuc_cr7ial_moveit_config` are **ROS 1 (catkin, ~2019)**; `moveit_resources_fanuc_*` in ROS 2 is the **M-10iA** (different robot). → **Build our own URDF** from the DH/URDF table in §3 + CAD meshes (SolidWorks STL, decimate) + CAD inertias; generate MoveIt config with the Setup Assistant. ROS 1 package (BSD) may supply meshes/limits — unverified.
- Gripping: **virtual suction** (attach board to flange when close; MoveIt attached collision object + Gazebo detachable-joint or equivalent). Board pose known in sim (optionally ArUco).
- Use the dataset image as the **simulated inspection camera input** (state this in the report; evaluate on held-out data). The 3-D board is only a token being transported.

### Inspection models (from the user's repos — verification status)
| Repo | Claimed | Status |
|---|---|---|
| `fardinhossain007/pcb-defect-detection` | ResNet-18, DeepPCB, 6 classes | **README read (user pasted):** multi-label **classifier**, sigmoid, thr 0.5, reported F1 91.2 % / P 86.2 % / R 98.3 % (self-reported), input resized 224×224 in quick start, **no localization**; quick-start uses a `PCBDefectClassifier` class not shown (src has only `dataset_utils.py`) → reconstruct ResNet-18 + dropout 0.5 + FC(6); weights listed `models/best_model_regularized.pth` (check they're in the repo). Has a text QC-report template. |
| `ParsaVictor/pcb-solder-defect-detection-yolo26` (+ HF **PCB Inspection Suite**) | YOLO26 detector for populated boards | Hugging Face suite verified to exist: **bare-board YOLO26s (test mAP50 ≈ 0.928, 7 classes)** and **solder/assembly YOLO26m (mAP50 ≈ 0.895, 9 classes)** with weights + suggested confidence thresholds (check the quick-start). Solder dataset: 9 classes, **427 of 686 test images have no boxes** (natural PASS samples). Dataset licence "research-use, mixed sources"; YOLO26 weights likely **AGPL-3.0** (verify). |
| `Aman9y/open-aoi` | OpenCV AOI, GOOD/DEFECTIVE/REVIEW concept | **Not verified** (not found in search); architecture reference only. |
| `tangsanli5201/DeepPCB` | 1,500 template/test pairs | Verified: 640×640 aligned pairs with defect boxes; templates are defect-free (PASS samples). Six classes: open, short, mousebite, spur, pin-hole, spurious copper. |
**Design consequence:** use the **YOLO26 detectors for defect location** (main path); keep the ResNet-18 classifier as an optional baseline/ablation. Add a `board_stage` (bare/populated) field so the robot task layer never needs to know which model ran.

### Planned interfaces
- Common result: `InspectionResult {board_id, stage, model_id, verdict ∈ {PASS,DEFECTIVE,REVIEW}, confidence, defects[{class, bbox, score}], image_ref, report_path}`.
- Decision rule: DEFECTIVE if any defect score ≥ τ_hi; PASS if all scores < τ_lo; else REVIEW. Choose thresholds for a **target false-negative rate** on a validation split (missing a defect is the costly error). Report FN rate, REVIEW rate, calibration, per-class AP; **evaluate on held-out images**.
- ROS 2 graph: `board_feeder` (spawns board, publishes image) → `inspection_node` (service/action `/inspect`) → `decision_node` → `sorting_manager` (state machine/BT) → MoveIt 2 (pick → place in ACCEPT / REJECT / REVIEW bin). Custom msg for `InspectionResult`; rosbag for logs.
- Stretch/"research" hooks (only if the core is done): robot **re-presents REVIEW boards at a second viewpoint** (active re-inspection) using our IK/trajectories; compare **computed-torque vs built-in controller** in Gazebo; estimate **cycle time/energy** per sort from the dynamics model; uncertainty-aware routing.

---

## 7. Timeline to 15 Dec (each stage is a valid stopping point)
| Days | Goal |
|---|---|
| 4–5 Dec | Ubuntu 24.04 bare metal, ROS 2 Jazzy, MoveIt 2, Gazebo, NVIDIA driver; smoke tests |
| 6–7 | URDF from §3 → RViz; FK acceptance test; MoveIt config; scripted pick & place into 3 bins (no AI) |
| 8–9 | Inspection interface, adapters for the two model families, decision rule, offline metrics + QC report |
| 10–11 | ROS 2 integration: inspection result drives sorting; record demo (rosbag/video) |
| 12–13 | Gazebo world (conveyor/board/bins/camera, gz_ros2_control); drop if behind |
| 14 | Report additions (ROS + inspection sections), README, demo video |
| 15 | Submit |
Open questions for the user: exactly what is due 15 Dec (report/demo/code?), team size & roles, Ubuntu install route chosen, whether both MATLAB and ROS carry grade weight.

---

## 8. Abstract (given earlier; user pastes manually)
> This report presents the kinematic modeling of the FANUC CR-7*i*A/L, a six-axis collaborative robot with a spherical wrist and a reach of 911 mm. Starting from the manufacturer's specifications, it develops the spatial descriptions and transformations needed to model the arm, and derives forward kinematics using both the standard and modified Denavit–Hartenberg conventions. Closed-form inverse kinematics is obtained by algebraic, geometric, kinematic-decoupling and inverse-transformation methods, giving up to eight solutions per pose. The geometric Jacobian is used for inverse differential kinematics, kinematic singularity analysis (a closed-form determinant identifies elbow, shoulder and wrist singularities) and static force–torque mapping. Joint-space and operational-space trajectory generation is also covered. All derived expressions were verified numerically, and MATLAB implementations are provided as supporting material.

(Update it to mention dynamics, control and the ROS/inspection demo once those are final.)

---

## 9. Files and provenance
Everything needed is now in this repository:

| Where | Contents |
| --- | --- |
| [`coursework/report/`](../coursework/report/) | LaTeX sources, `figs/`, `figs_png/`, `python/` verification scripts, compiled PDF |
| [`../matlab/`](../../matlab/) | numeric model, Simulink assembly, report figures and demo videos |
| [`../cad/`](../../cad/) | SolidWorks parts/assembly, STEP and STL exports, SW2URDF package |
| [`../urdf/cr7ial.urdf`](../../urdf/cr7ial.urdf) | DH dynamics model |
| [`../ros2_ws/`](../../ros2_ws/) | ROS 2 description, MoveIt 2, Gazebo and bringup packages |

Historical packages from the original session (a zip of 49 MATLAB files,
`CR7iAL_Part3_dynamics_only.pdf`, etc.) are **not** committed; the files above
supersede them. `python/dyn.py` in the report folder holds the CAD→link
pipeline.

---

## 10. Getting started (next session)
1. Confirm the environment: Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic.
2. Build `ros2_ws` and validate the description (`display.launch.py` + the §3
   FK acceptance test). The CAD-derived description is already integrated.
3. ~~MoveIt 2: verify the SRDF, kinematics and joint limits~~ **Done.** The
   config is validated: `/compute_fk` matches the DH model and
   `/plan_kinematic_path` reaches the non-singular `home` state.
4. ~~Gazebo Harmonic with `gz_ros2_control`~~ **Done.** `sim.launch.py` runs
   Gazebo + controllers + MoveIt + RViz; a MoveGroup goal executes to `home`
   through the simulated controller (max joint error 0.7°).
5. **Done:** scripted pick-and-place into three bins (`fanuc_cr7ia_l_demo`),
   validated in Gazebo for the `accept` and `review` bins.
6. **Done:** inspection/sorting pipeline (`fanuc_cr7ia_l_pipeline`):
   feeder → OpenCV inspection → decision → sorting manager, validated in
   Gazebo (12 boards sorted, routing matched ground truth).
7. **Next:** the stretch goals of §6 (active re-inspection, cycle-time
   estimation) or a real vision model behind the inspection service.

---

## 11. Additions from the MATLAB/Simulink session (9 Dec 2026)

The MATLAB side is now the numeric reference on this workstation. The ROS side should reuse these numbers instead of re-deriving them.

### 11.1 Corrected CAD URDF is ready - start the ROS 2 URDF from it
- `cad/export/urdf_mesh/urdf/CR7iAL_Assembly_urdf_mesh_corrected.urdf` (joints `joint_1..joint_6`, `tool0`, `tcp`, `vacuum_plate`); the original SolidWorks export is kept beside it for provenance.
- Verified in MATLAB with `importrobot` against the package model: FK 3.5e-9 mm and 7.9e-12 rad, mass matrix 5.5e-6 relative, gravity torque 3.6e-4 N m, inverse dynamics 9.0e-4 N m over 20 states.
- Joint limits are already in the file and match `CR7Robot.data()` exactly (see 11.2); effort 150/300/150/50/50/30 N m, velocity 8.72665 rad/s (500 deg/s, datasheet).
- Mesh URIs are rewritten to `package://fanuc_cr7ia_l_description/meshes/*.STL` in `ros2_ws/src/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf`; all meshes resolve. `Link 1.STL` was renamed `Link1.STL` (same SHA-256) so no URI contains a space.
- `cad/export/urdf_mesh/urdf.rviz` is ready (fixed frame `base_link`, Grid + RobotModel + TF).
- `urdf/cr7ial.urdf` remains the DH dynamics model; `cr7ial_cad.urdf` in the description package is the ROS/Gazebo visuals and planning model.

### 11.2 Joint limits - one set everywhere
From the datasheet drawing via `CR7Robot.data()`, degrees, identical in the corrected URDF:
`J1 +-170, J2 -66..+100, J3 -244..+139, J4 +-190, J5 +-120, J6 +-360`.
The +-191.5 placeholder for J3 in §3 is superseded. MoveIt and Gazebo must use the same values or the demos disagree with the report.

### 11.3 Conventions for cross-checks
- q = 0 is the L-pose (upper arm vertical, forearm forward); the flange is at [550 0 805] mm in frame {0}, tool axis +x0. Frame {0} is 127 mm above the mounting surface, so the flange is 932 mm above the floor at q = 0.
- q = 0 is a wrist singularity (q5 = 0); do not use it as a MoveIt home state. The demo home is [600 0 420] mm.
- Simscape sign mapping, measured: `q_sim = s .* q_pkg` and `tau_sim = s .* tau_pkg` with `s = [-1 +1 +1 -1 +1 -1]`. The plus sign holds the arm to 0.127 deg over 1 s; the opposite sign diverges to 679 deg.

### 11.4 Mass and tooling
- 55.409 kg total = 55.000 kg robot (datasheet) + 0.409 kg vacuum plate (adapter, plate, 4 cups). The plate is tooling, not payload; the TCP is 33 mm beyond the flange face.
- Gazebo inertias are CAD estimates (solid aluminium), not measured - state that in the report.

### 11.5 Simulink PCB demo (same task as the ROS demo)
- `matlab/CR7PcbTrajectory.m` + `matlab/CR7PcbDemo.m`: pick at the feeder -> 5-pass serpentine scan -> place in ACCEPT / REJECT / REVIEW -> home; 13.2 s at 1 kHz.
- Closed loop in `matlab/CR7iAL_Assembly.slx` (inverse-dynamics feedforward + PD, wn = 30 rad/s): max joint error 0.0039 deg, RMS 0.0010 deg, max flange error 0.042 mm, peak torque 116.6 N m (J2), all samples inside the limits, min |sin q5| = 0.49.
- Bin names and task order match the ROS graph in §6, so both demos can be presented as the same pipeline.
- Cell layout is an assumption (no drawing): feeder (640 -260 120) mm, scan plane z = 330 over 440..680 x 160..280, bins at radius 617..710 mm.
- The Mechanics Explorer animation can be recorded with `smwritevideo` (desktop session only) for the demo video.

### 11.6 Checks
- `matlab/CR7SmimportCheck.m` - Simscape import: geometry, Z-up, limits, joint re-zero, closed-loop hold.
- `matlab/CR7Differential.checkurdf(file)` - URDF acceptance pattern (FK, M, gravity, inverse dynamics vs `CR7Dynamics`); point it at `CR7iAL_Assembly_urdf_mesh_corrected.urdf` for an independent check.
