# Forward kinematics

`fk(q)` computes the base → `tool0` transform using the same chain as the URDF.

```matlab
q = [0 -0.5 0.8 0 0.6 0];   % radians
T = fk(q);
p = T(1:3, 4);              % tool0 position
```

Parameters are defined in `fk.m` and mirror
`urdf/common/properties.xacro`. Update both together when CAD measurements
change.
