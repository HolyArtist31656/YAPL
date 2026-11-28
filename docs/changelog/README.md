# Changelog

## v2027.0.0-alpha1 (2026-11-27)
- Initial 3-module YASS-style architecture (`yapl-core`, `yapl-commands2`, `yapl-commands3`) targeting WPILib `2027.0.0-alpha-8` and Java 25.
- Added `NavGridJsonLoader` (PathPlanner `navgrid.json` + YACS obstacle rects), `TrajectorySource` & `ExternalTrajectoryAdapters`, optional WPILib `DataLog` struct logging on `YaplTelemetry`, split vendordep manifests with v2/v3 `conflictsWith`, and `.whenCanceled(...)` coroutine safety in `YaplCommands3`.
- Verified 12/12 JUnit 5 + seeded fuzz tests passing in CI.
