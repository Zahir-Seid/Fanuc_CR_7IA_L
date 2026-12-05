# Validation

Validation ensures the model behaves correctly across the MATLAB and ROS 2
implementations.

## 1. URDF structure

```bash
xacro ros2_ws/src/fanuc_cr7ia_l_description/urdf/fanuc_cr7ia_l.urdf.xacro > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
```

Pass criteria: no errors, a single root link (`base_link`), 6 revolute joints.

## 2. Forward kinematics cross-check

Compare the MATLAB FK (`matlab/forward-kinematics/`) with ROS 2:

```bash
ros2 run tf2_ros tf2_echo base_link tool0
```

Pass criteria: position and orientation agree within a small tolerance
(e.g. 1 mm / 0.1°) for a set of test joint configurations.

## 3. Inverse kinematics

Feed the MATLAB IK solutions back into the FK and into MoveIt 2; compare
resulting poses. Pass criteria: round-trip error below tolerance.

## 4. Motion planning

Plan a known trajectory in MoveIt 2 and verify:

- No collisions in RViz.
- Joint limits respected.
- End-effector reaches the target pose.

## 5. Simulation

In Gazebo, command a trajectory and confirm the joints track the command and
TF updates accordingly.

## Test data

Record the joint configurations and expected end-effector poses in a table so
regressions can be spotted:

| Case | Joint vector (rad) | Expected position (m) | Tolerance |
| --- | --- | --- | --- |
| Home | 0,0,0,0,0,0 | TBD | 1 mm |
| A | TBD | TBD | 1 mm |
| B | TBD | TBD | 1 mm |
