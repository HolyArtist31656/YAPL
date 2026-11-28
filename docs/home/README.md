---
description: Yet Another Pathing Library — 3-layer composable pathfinding, geometric following, and close-in alignment for WPILib 2027.
icon: route
---

# Yet Another Pathing Library (YAPL)

YAPL separates FRC robot motion into three composable layers—**Global Obstacle Pathfinding** (`BitSetThetaStarPathfinder`), **Geometric Path Following** (`PolylineFollower` with `t_ratio` projection handoff), and **Close-In Polar Alignment** (`PolarDriveToPose`)—backed by a pure state-machine `yapl-core` with thin `yapl-commands2` and `yapl-commands3` wrappers.
