# SolidWorks source

Editable SolidWorks parts and assembly for the CR-7iA/L model.

| File | Role |
| --- | --- |
| `CR7iAL_Assembly.SLDASM` | top-level assembly |
| `01_BasePlate.SLDPRT` | base plate |
| `02_BaseHousing.SLDPRT` | base housing |
| `03_Waist.SLDPRT` | waist / J1 body |
| `04_UpperArm.SLDPRT` | upper arm (J2–J3) |
| `05_ElbowHousing.SLDPRT` | elbow / J3 housing |
| `06_Forearm.SLDPRT` | forearm (J3–J4) |
| `07_WristHousing.SLDPRT` | wrist housing (J4–J5) |
| `08_ToolFlange.SLDPRT` | tool flange (J6) |
| `09_VacuumGripper.SLDPRT` | vacuum end-effector plate |
| `CR7iAL_Assembly.xml` | SolidWorks mate/frame map used by the Simscape import |
| `CR7iAL_Assembly_DataFile.m` | SW2URDF part → link mapping |

Do not store SW-generated preview/temp files here (covered by `.gitignore`).

Export neutral formats to `../step/`, meshes to `../stl/`, and re-run the
SW2URDF exporter when the geometry changes.
