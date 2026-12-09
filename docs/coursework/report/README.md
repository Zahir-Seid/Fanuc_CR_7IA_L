# Report — Design, Modeling and Simulation of the FANUC CR-7iA/L

LaTeX source, figures and the compiled PDF for the Introduction to Robotics
course report.

## Build

```bash
cd docs/coursework/report
pdflatex CR7iAL_Full.tex
pdflatex CR7iAL_Full.tex      # second pass for references / TOC
```

The `.aux`, `.log`, `.out`, `.toc` and similar files are build artifacts and are
ignored by Git.

## Structure

| Path | Contents |
| --- | --- |
| `CR7iAL_Full.tex` | master document (title page, abstract, parts, appendices) |
| `preamble.tex` | packages, macros, notation |
| `part1_main.tex` | spatial descriptions, frames, forward kinematics |
| `part2_main.tex` | inverse kinematics, Jacobian, singularities, statics, trajectories |
| `part3_main.tex` | rigid-body dynamics |
| `part4_main.tex` | joint control and the PCB demo |
| `appendices.tex` | Appendix A — MATLAB package |
| `appendix_scripts2.tex` | Appendix B — Part 2 methods |
| `appendix_scripts3.tex` | Appendix C — dynamics/control methods |
| `appendix_dynamics.tex` | Appendix D — dynamics tables/derivations |
| `figs/` | vector figures (PDF) used by the document |
| `figs_png/` | raster figures (PNG), including the AASTU logo |
| `python/` | toolbox-free Python verification scripts used to check the maths |
| `CR7iAL_Full.pdf` | compiled report |

## Reproducing the numbers

The report's numerical checks come from `matlab/run_manuscript.m`; the
verification scripts in `python/` re-derive the same results independently.

## Model files referenced by the report

| File | Role |
| --- | --- |
| `urdf/cr7ial.urdf` (repo root) | DH dynamics model used by MATLAB |
| `ros2_ws/src/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf` | CAD-derived ROS/Gazebo model |
| `cad/export/urdf_mesh/` | original and corrected SolidWorks/SW2URDF export |

The two URDFs agree on forward kinematics to **0.0036 mm** at
`q = [30, 20, -40, 10, 50, -15]°`.

## Notes

- The report is licensed under GPLv3 along with the rest of the repository.
- FANUC datasheets/manuals are copyrighted and are **not** included; see
  `docs/external-docs/fanuc.md`.
