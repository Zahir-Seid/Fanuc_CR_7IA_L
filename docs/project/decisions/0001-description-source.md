# 0001. Build the robot description from CAD vs. extend ros-industrial

- **Status:** Proposed
- **Date:** 2026-12-05
- **Deciders:** project author

## Context

The `ros-industrial/fanuc` project ships FANUC support packages. If a
`fanuc_cr7ia` (or CR-7iA/L) description already exists for ROS 2 Jazzy, we could
extend it instead of authoring our own URDF. However, this project is also a
learning exercise in robot modelling and uses a committed CAD model.

## Decision

**Proposed:** build our own `fanuc_cr7ia_l_description` from the CAD model, and
reuse upstream packages only where they accelerate work (e.g. MoveIt setup
assistant conventions). Re-evaluate after checking upstream contents.

## Alternatives considered

| Option | Pros | Cons |
| --- | --- | --- |
| Extend ros-industrial support package | Less work, battle-tested | May not cover the `/L` variant; less learning value; harder to align with our CAD |
| Build from CAD (chosen) | Full control, consistent with CAD, learning value | More effort; must validate inertials and frames |

## Consequences

- We own the URDF and must validate it (`check_urdf`, RViz, MATLAB cross-check).
- If upstream is sufficient, we can vendor/derive from it later.
- Follow-up: confirm whether `ros-industrial/fanuc` supports CR-7iA/L on Jazzy.
