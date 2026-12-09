# Export packages

Generated exports kept for provenance. Treat these as **snapshots**: edit the
SolidWorks assembly in `../solidworks/` and re-export, rather than editing
generated files by hand.

## `urdf_mesh/`

The original SW2URDF export of the assembly, preserved unchanged:

```text
urdf_mesh/
├── urdf/CR7iAL_Assembly_urdf_mesh.urdf            original export
├── urdf/CR7iAL_Assembly_urdf_mesh_corrected.urdf  corrected ROS model
├── urdf/CR7iAL_Assembly_urdf_mesh.csv             exporter joint map
├── meshes/                                        base_link + Link1..Link7 STL
├── textures/                                      exporter textures
├── launch/                                        ROS 1 catkin launch files
├── config/                                        ROS 1 joint-name map
└── urdf.rviz                                      ready RViz view (base_link)
```

The corrected URDF is the source for
`ros2_ws/src/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf`. See
[`../../README.md`](../README.md) for the corrections and model facts.
