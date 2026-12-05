# MATLAB

Kinematic analysis and validation for the FANUC CR-7iA/L.

```text
matlab/
├── transformations/      homogeneous transform helpers
├── forward-kinematics/   FK implementation
├── inverse-kinematics/   numerical IK
└── validation/           cross-checks (FK↔IK, physics sanity)
```

## Conventions

- Units: metres and radians.
- Frames follow the URDF chain in
  `ros2_ws/src/fanuc_cr7ia_l_description/urdf/`.
- Functions are plain `.m` files so they run without the Robotics System
  Toolbox, although compatible with it.

## Running

From MATLAB, add the folders to the path and call the functions, e.g.:

```matlab
addpath(genpath('matlab'));
q = [0 0 0 0 0 0];
T = fk(q);
```

See `validation/validate_fk_ik.m` for an automated check.
