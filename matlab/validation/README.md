# Validation

`validate_fk_ik.m` runs a round-trip check: pick joint angles, compute the FK
pose, solve IK, and compare the resulting pose.

```matlab
addpath(genpath('matlab'));
validate_fk_ik;
```

Expected output: a table of position/orientation errors and a pass/fail summary.

For ROS 2 cross-checks, compare `fk(q)` against:

```bash
ros2 run tf2_ros tf2_echo base_link tool0
```
