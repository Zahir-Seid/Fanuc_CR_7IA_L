# Meshes

Link meshes used by `urdf/cr7ial_cad.urdf`, exported from the SolidWorks
assembly:

```text
base_link.STL
Link1.STL   Link2.STL   Link3.STL   Link4.STL
Link5.STL   Link6.STL   Link7.STL
```

They are copied from [`cad/stl/`](../../../../cad/stl/README.md); the original
SW2URDF export is kept in [`cad/export/urdf_mesh/`](../../../../cad/export/README.md).

Reference them from a URDF as:

```xml
<mesh filename="package://fanuc_cr7ia_l_description/meshes/Link2.STL"/>
```

Names contain no spaces so that `package://` URIs remain valid. Meshes must
live inside the package (no symlinks) so that `ros2 pkg` installs them.
