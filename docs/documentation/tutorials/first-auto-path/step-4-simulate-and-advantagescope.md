---
icon: chart-line
---

# Step 4: Simulate & View in AdvantageScope

**Goal:** Watch your robot follow the planned polyline in simulation and log every tick to WPILib DataLog for AdvantageScope replay.

{% stepper %}
{% step %}
### Attach `YaplTelemetry`

Create one `YaplTelemetry` instance and call `publish(...)` inside your periodic loop:

```java
import yapl.core.telemetry.YaplTelemetry;

YaplTelemetry telemetry = new YaplTelemetry(DataLogManager.getLog(), "YAPL");

// Inside drivePeriodic():
telemetry.publish(
    controller.getState(),
    currentGoalPose,
    remainingDistanceMeters,
    polylineFollower.getLastCrossTrackErrorMeters()
);
```
{% endstep %}

{% step %}
### Open the `.wpilog` or live NT4 stream in AdvantageScope

1. Launch your simulation with `.\gradlew.bat simulateJava`.
2. Open **AdvantageScope** and add a **2D Field** (or **3D Field**) tab.
3. Drag your robot's `Pose2d` and `YAPL/GoalPose` onto the field, and plot `YAPL/CrossTrackErrorMeters` and `YAPL/DistanceToGoalMeters` on a Line Graph.
{% endstep %}

{% step %}
### Check your tuning

* **Robot oscillates side-to-side on straightaways?** Lower the cross-track PID `kP` or increase `terminalHandoffRadiusMeters` slightly (e.g. `0.80 m`).
* **Robot slows down too early before the goal?** Increase `maxLinearAccelMps2` or tighten `terminalHandoffRadiusMeters` to `0.55 m`.
{% endstep %}
{% endstepper %}
