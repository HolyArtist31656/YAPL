# Documentation

Welcome to the **YAPL (Yet Another Pathing Library)** documentation for WPILib 2027 (`2027.0.0-alpha-8`, Java 25).

## Architecture Split
| Artifact | Package | Purpose |
| :--- | :--- | :--- |
| `yapl-core` | `yapl.core.*` | Pure-FSM `YaplMotionController`, `NavGrid`, `BitSetThetaStarPathfinder`, `PolylineFollower`, `PolarDriveToPose`, `CbfObstacleFilter`, `AllianceFlipper`, `YaplTelemetry`, `ExternalTrajectoryAdapters`. |
| `yapl-commands2` | `yapl.commands2.*` | Thin WPILib Commands v2 (`Subsystem` / `Command`) factory methods. |
| `yapl-commands3` | `yapl.commands3.*` | Thin WPILib Commands v3 (`Mechanism` / coroutine + `.whenCanceled(...)`) factory methods. |
