---
icon: clock-rotate-left
---

# Changelog

## `v2027.0.0-alpha1` (November 2026)

* Initial WPILib `2027.0.0-alpha-8` (Java 25) release with zero external dependencies.
* Added `YaplMotionController` pure-FSM, `BitSetThetaStarPathfinder`, `PolylineFollower`, `PolarDriveToPose`, and `CbfObstacleFilter`.
* Added `NavGridJsonLoader`, `ExternalTrajectoryAdapters` (Choreo & Blue-origin wrappers), and `YaplTelemetry` WPILib DataLog struct logging.
* Shipped split vendordeps (`yapl-core`, `yapl-commands2`, `yapl-commands3`) with Commands v3 `.whenCanceled(...)` cancellation safety.
