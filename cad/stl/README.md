# STL exports

Link meshes exported from the SolidWorks assembly:

```text
base_link.STL   Link1.STL   Link2.STL   Link3.STL
Link4.STL       Link5.STL   Link6.STL   Link7.STL
```

- These are the canonical exported meshes (`cad/export/urdf_mesh/meshes/`
  keeps the SW2URDF copy; the two are identical).
- The copies consumed by ROS 2 live in
  `ros2_ws/src/fanuc_cr7ia_l_description/meshes/`.
- Names contain no spaces so that `package://` URIs stay valid.
- Units are metres in the URDF interpretation; SolidWorks exports are scaled
  by the exporter. Keep the scale consistent when re-exporting.
