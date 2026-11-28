// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;

final class ExternalTrajectoryAdaptersTest {

  @Test
  void polylineAdapterComputesConsistentCruiseSamplesAndAllianceFlip() {
    AllianceFlipper flipper =
        new AllianceFlipper(16.54, 8.21, AllianceFlipper.FlipMode.ROTATIONAL_180);
    TrajectorySource src =
        ExternalTrajectoryAdapters.fromPolylineWaypoints(
            List.of(new Translation2d(1.0, 1.0), new Translation2d(5.0, 1.0)),
            Rotation2d.ZERO,
            Rotation2d.fromDegrees(90.0),
            2.0,
            flipper);

    assertEquals(2.0, src.totalTimeSeconds(), 1e-6);

    TrajectorySample midBlue = src.sampleAt(1.0, false).orElseThrow();
    assertEquals(3.0, midBlue.pose().getX(), 1e-6);
    assertEquals(2.0, midBlue.fieldVelocities().vx, 1e-6);
    assertEquals(45.0, midBlue.pose().getRotation().getDegrees(), 1e-6);

    TrajectorySample midRed = src.sampleAt(1.0, true).orElseThrow();
    assertEquals(16.54 - 3.0, midRed.pose().getX(), 1e-6);
    assertEquals(-2.0, midRed.fieldVelocities().vx, 1e-6);
  }

  @Test
  void choreoSamplerClampsTimestampsAndPreservesSamples() {
    TrajectorySource src =
        ExternalTrajectoryAdapters.fromChoreoSampler(
            3.0,
            (t, red) ->
                Optional.of(
                    new TrajectorySample(
                        t,
                        new Pose2d(red ? 10.0 - t : t, 2.0, Rotation2d.ZERO),
                        new ChassisVelocities(red ? -1.0 : 1.0, 0.0, 0.0))));

    SplittableRandom rng = new SplittableRandom(20270302L);
    for (int i = 0; i < 100; i++) {
      double t = rng.nextDouble(-2.0, 6.0);
      boolean red = rng.nextBoolean();
      TrajectorySample s = src.sampleAt(t, red).orElseThrow();
      assertTrue(s.timestampSeconds() >= 0.0 && s.timestampSeconds() <= 3.0);
      assertTrue(Double.isFinite(s.pose().getX()));
    }
  }
}
