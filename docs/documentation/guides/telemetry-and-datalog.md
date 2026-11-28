# Telemetry & WPILib DataLog

`YaplTelemetry` publishes `GoalPose` (`Pose2d.struct`), `State`, `DistanceToGoalMeters`, and `CrossTrackErrorMeters` to NT4 for AdvantageScope, and optionally mirrors every sample to a WPILib `DataLog` (`StructLogEntry<Pose2d>`, `StringLogEntry`, `DoubleLogEntry`) for deterministic offline `.wpilog` replay:

```java
YaplTelemetry telemetry = new YaplTelemetry("YAPL", DataLogManager.getLog());
telemetry.publish(controller.getState(), goalPose, distMeters, cteMeters);
```
