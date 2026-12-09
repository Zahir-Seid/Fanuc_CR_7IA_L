# CAD

SolidWorks source, neutral exports and mesh exports for the FANUC CR-7iA/L
(with the vacuum end-effector plate). These files are the origin of the robot's
geometry, visual meshes, collision meshes and inertials used by the ROS 2
description.

```text
cad/
├── solidworks/        editable parts, assembly, mate map and DataFile
├── step/              neutral STEP exports of every part
├── stl/               STL link meshes (base_link + Link1..Link7)
├── export/
│   └── urdf_mesh/     SW2URDF export package (kept for provenance)
└── images/            renders and screenshots used in documentation
```

## What is here

| Path | Contents |
| --- | --- |
| `solidworks/CR7iAL_Assembly.SLDASM` | top-level assembly |
| `solidworks/0[1-9]_*.SLDPRT` | nine parts: base plate, base housing, waist, upper arm, elbow housing, forearm, wrist housing, tool flange, vacuum gripper |
| `solidworks/CR7iAL_Assembly.xml` | SolidWorks mate/frame map used by the Simscape import (`matlab/CR7SmimportCheck.m`) |
| `solidworks/CR7iAL_Assembly_DataFile.m` | URDF exporter part → link mapping |
| `step/*.STEP` | one STEP export per part |
| `stl/*.STL` | one STL mesh per link; consumed by the ROS 2 description |
| `export/urdf_mesh/` | the original SW2URDF package (URDF, meshes, launch, textures) |

## Model facts (CAD v3)

- Total mass **55.4092 kg** = 55.000 kg robot (datasheet) + 0.4092 kg vacuum
  plate (tooling, not payload).
- J2 axis is **457 mm** above the mounting surface; frame `{0}` is **127 mm**
  above the mounting surface (`base_link` sits at the mounting surface).
- Prescribed zero pose (q = 0): upper arm vertical, forearm forward; flange at
  `[550, 0, 805] mm` in frame `{0}`.
- Inertias are CAD estimates assuming solid aluminium. They are **not**
  measured values and must be reported as such.

## Provenance and the canonical URDF

The SolidWorks assembly was exported with the SW2URDF plugin. That export is
kept **unchanged** in `export/urdf_mesh/` for provenance. The corrected model
used by ROS 2 is:

- `export/urdf_mesh/urdf/CR7iAL_Assembly_urdf_mesh_corrected.urdf` — corrected
  export (re-zeroed joints, base frame at the mounting surface, J6 origin on
  the wrist axis, datasheet limits, `tool0`/`tcp`/`vacuum_plate`), and
- `ros2_ws/src/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf` — the same model
  with ROS 2 package mesh URIs and robot name `fanuc_cr7ia_l`.

`urdf/cr7ial.urdf` at the repository root is the separate **DH dynamics model**
used by MATLAB; do not confuse the two. The two agree on forward kinematics to
**0.0036 mm** at `q = [30, 20, -40, 10, 50, -15]°`.

## Workflow

1. Edit the assembly in `solidworks/`.
2. Export each part to **STEP** into `step/`.
3. Export each link to **STL** into `stl/` and re-run the SW2URDF exporter.
4. Copy the link STLs used by ROS into
   `ros2_ws/src/fanuc_cr7ia_l_description/meshes/`.
5. Re-run the FK acceptance test and `check_urdf`.

## Conventions

- **Units:** model in millimetres; STL exports must import at the correct scale
  because URDF uses metres.
- **Frames:** exported link frames are the CAD part frames. They differ from
  the DH frames by constant transforms; joint axes and `M(q)` are unaffected.
- **Naming:** `LinkN.STL` (no spaces in URIs), `base_link.STL`.

## Size / version control

CAD files are binary and marked as binary in `.gitattributes`. Git LFS is not
enabled. If the repository grows, migrate with:

```bash
sudo apt install git-lfs
git lfs install
git lfs track "*.STEP" "*.STL" "*.SLDPRT" "*.SLDASM"
git add .gitattributes
git add --renormalize .
```
