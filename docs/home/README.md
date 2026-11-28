# Yet Another Pathing Library (YAPL)

**YAPL** is a YASS-style FRC 2027 (WPILib `2027.0.0-alpha-8`, Java 25) pathfinding, geometric path-following, and close-in pose-alignment library built on a **pure state-machine (`yapl-core`) engine** with thin, mutually exclusive **Commands v2 (`yapl-commands2`)** and **Commands v3 (`yapl-commands3`)** wrappers.

## Core Design Principles
- **Zero third-party runtime JARs in `yapl-core`**: Runs standalone in pure state-machine robots (Team 4414 style), Commands v2 robots, or Commands v3 coroutine robots.
- **Deterministic BitSet Theta\* pathfinding**: Fast line-of-sight smoothing over static + dynamic obstacle grids (`NavGrid`, `NavGridJsonLoader`).
- **Geometric polyline following + polar close-in alignment**: Combines BLine-inspired projection tracking (`PolylineFollower`), dynamic CBF obstacle filtering (`CbfObstacleFilter`), and tight terminal alignment (`PolarDriveToPose`).
- **Library-agnostic trajectory adapters**: Wrap Choreo, PathPlanner, or BLine paths via `TrajectorySource` & `ExternalTrajectoryAdapters` without pulling external JARs into `yapl-core`.
