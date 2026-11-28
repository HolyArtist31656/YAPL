---
icon: arrows-turn-to-dots
---

# How do I adapt Choreo or external trajectories?

**Goal:** Feed pre-optimized **Choreo** (or custom spline) trajectories through YAPL's `TrajectorySource` interface without adding a hard Choreo dependency to `yapl-core`.

{% code title="ChoreoAdapterExample.java" %}
```java
import java.util.Optional;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.trajectory.ExternalTrajectoryAdapters;
import yapl.core.trajectory.TrajectorySample;
import yapl.core.trajectory.TrajectorySource;

TrajectorySource choreoSource = ExternalTrajectoryAdapters.fromChoreoSampler(
    choreoTrajectory.getTotalTime(),
    (timeSec, flipForRed) -> choreoTrajectory.sampleAt(timeSec, flipForRed)
        .map(s -> new TrajectorySample(
            s.t,
            s.getPose(),
            new ChassisVelocities(s.vx, s.vy, s.omega)
        ))
);
```
{% endcode %}

If you have a Blue-only sampler that does not handle alliance flipping itself, wrap it with `ExternalTrajectoryAdapters.fromBlueOriginSampler(totalTimeSec, allianceFlipper, blueSampler)` and YAPL flips both the pose and velocities for Red automatically.
