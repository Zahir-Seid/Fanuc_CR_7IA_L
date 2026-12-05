# 0002. Target ROS 2 Jazzy + Gazebo Harmonic

- **Status:** Accepted
- **Date:** 2026-12-05
- **Deciders:** project author

## Context

ROS 2 Humble (22.04) and Jazzy (24.04) are both LTS. Gazebo Classic is
end-of-life; the current simulator is Gazebo Harmonic (`gz-sim`) integrated via
`ros_gz`. The project is simulation-only.

## Decision

Target **ROS 2 Jazzy** on Ubuntu 24.04 with **Gazebo Harmonic** and **MoveIt 2**,
pinned in the Docker image and CI.

## Alternatives considered

| Option | Pros | Cons |
| --- | --- | --- |
| Humble + Gazebo Classic | Most legacy tutorials | Classic is EOL; migration debt |
| Humble + Harmonic | Stable LTS | Older tooling; course targets 24.04 |
| Jazzy + Harmonic (chosen) | Current LTS, supported simulator stack | Some tutorials lag behind |

## Consequences

- Use `ros_gz_sim` / `ros_gz_bridge`, not `gazebo_ros`.
- Docker image and CI pin Jazzy; document any version-specific steps.
