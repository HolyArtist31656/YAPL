# External Trajectory Adapters

Use `ExternalTrajectoryAdapters` to wrap third-party trajectories into YAPL's zero-dependency `TrajectorySource`:
- `ExternalTrajectoryAdapters.fromChoreoSampler(totalTimeSec, sampleAtFn)`
- `ExternalTrajectoryAdapters.fromBlueOriginSampler(totalTimeSec, allianceFlipper, blueSampler)`
- `ExternalTrajectoryAdapters.fromPolylineWaypoints(waypoints, startHeading, endHeading, cruiseMps, flipper)`
