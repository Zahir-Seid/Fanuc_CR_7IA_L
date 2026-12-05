# CAD

Source models and exports for the FANUC CR-7iA/L.

```text
cad/
├── solidworks/   editable source files (.sldprt/.sldasm)
├── step/         neutral STEP exports (.step/.stp)
├── stl/          mesh exports used for URDF collision/visual geometry
└── images/       renders and screenshots used in documentation
```

## Workflow

1. Edit or maintain the assembly in `solidworks/`.
2. Export the full assembly and each link to **STEP** into `step/`.
3. Export each link as **STL** into `stl/`, then copy the STLs used by the robot
   into `ros2_ws/src/fanuc_cr7ia_l_description/meshes/`.
4. Export a few renders into `images/` for the report and docs.

## Conventions

- **Units:** model in millimetres; export STL with a consistent scale so links
  import at the correct size (URDF uses metres).
- **Frames:** each exported link's origin should coincide with its URDF joint
  frame where possible, to keep the xacro simple.
- **Naming:** `link_1.stl`, `link_2.stl`, … and `fanuc_cr7ia_l.step`.

## Size / version control

CAD files are binary and can be large. `.gitattributes` marks them as binary.
If the repository grows, move them to Git LFS:

```bash
sudo apt install git-lfs
git lfs install
git lfs track "*.step" "*.stp" "*.stl" "*.sldprt" "*.sldasm"
git add .gitattributes
git add --renormalize .
```
