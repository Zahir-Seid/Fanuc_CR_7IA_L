# Meshes

Place the per-link mesh files used by the URDF here:

```text
base_link.stl
link_1.stl
link_2.stl
link_3.stl
link_4.stl
link_5.stl
link_6.stl
```

They are exported from CAD — see [`../../../cad/`](../../../cad/README.md) for the
export workflow. Reference them from the xacro as:

```xml
<mesh filename="package://fanuc_cr7ia_l_description/meshes/link_2.stl"/>
```

The current xacro uses primitive geometry (cylinders/boxes) as a placeholder
until the measured meshes are available. Keeping meshes inside the package
(rather than symlinking) is required for `ros2 pkg` installation.
