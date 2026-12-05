# Scripts

Helper scripts for development. These are **not** ROS packages.

| Script | Purpose |
| --- | --- |
| `check_urdf.sh` | Expand the xacro and run `check_urdf` |
| `run_ci_locally.sh` | Reproduce the GitHub Actions checks locally |

## Usage

```bash
./scripts/check_urdf.sh
./scripts/run_ci_locally.sh
```

Keep scripts small, idempotent and safe to re-run.
