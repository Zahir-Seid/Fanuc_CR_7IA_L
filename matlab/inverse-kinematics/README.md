# Inverse kinematics

`ik_numerical(T_target, q0)` solves for joint angles numerically with
`fminsearch`, using `fk` inside the objective. No Robotics System Toolbox
required.

```matlab
T = fk([0 -0.5 0.8 0 0.6 0]);
[q, err] = ik_numerical(T, zeros(1,6));
```

Limitations:

- Local minimum risk — provide a sensible initial guess `q0`.
- Slower than an analytic solution; suitable for validation and teaching.
- Respects soft joint limits via a penalty term.

For production planning, use MoveIt 2's KDL/IK solver.
