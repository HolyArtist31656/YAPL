// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.control;

import java.util.OptionalDouble;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.MotionConstraints;

/** 6328/4146-inspired polar close-in aligner with continuous convergence hold timer. */
public final class PolarDriveToPose {
  private static final double MIN_DIST_METERS = 1e-6;

  private final double distanceKp;
  private final double headingKp;
  private final double convergenceHoldSeconds;
  private double withinToleranceSeconds;

  public PolarDriveToPose(double distanceKp, double headingKp, double convergenceHoldSeconds) {
    this.distanceKp = distanceKp;
    this.headingKp = headingKp;
    this.convergenceHoldSeconds = Math.max(0.0, convergenceHoldSeconds);
  }

  public static PolarDriveToPose defaultSwerve() {
    return new PolarDriveToPose(3.5, 6.0, 0.10);
  }

  public void reset() {
    withinToleranceSeconds = 0.0;
  }

  public ChassisVelocities calculate(
      Pose2d currentPose,
      Pose2d goalPose,
      MotionConstraints constraints,
      double dtSeconds,
      Supplier<OptionalDouble> rotationOverrideRadPerSec) {
    Translation2d error = goalPose.getTranslation().minus(currentPose.getTranslation());
    double dist = error.getNorm();
    double headingErr = goalPose.getRotation().minus(currentPose.getRotation()).getRadians();

    boolean inTol =
        dist <= constraints.positionToleranceMeters()
            && Math.abs(headingErr) <= constraints.headingToleranceRad();
    if (inTol) {
      withinToleranceSeconds += Math.max(0.0, dtSeconds);
    } else {
      withinToleranceSeconds = 0.0;
    }

    double speed = Math.min(constraints.maxLinearMps(), dist * distanceKp);
    double vx = dist > MIN_DIST_METERS ? (error.getX() / dist) * speed : 0.0;
    double vy = dist > MIN_DIST_METERS ? (error.getY() / dist) * speed : 0.0;

    double omega;
    OptionalDouble override =
        rotationOverrideRadPerSec != null
            ? rotationOverrideRadPerSec.get()
            : OptionalDouble.empty();
    if (override.isPresent() && Double.isFinite(override.getAsDouble())) {
      omega =
          Math.clamp(
              override.getAsDouble(),
              -constraints.maxAngularRadPerSec(),
              constraints.maxAngularRadPerSec());
    } else {
      omega =
          Math.clamp(
              headingErr * headingKp,
              -constraints.maxAngularRadPerSec(),
              constraints.maxAngularRadPerSec());
    }

    return new ChassisVelocities(vx, vy, omega);
  }

  public boolean isArrived() {
    return withinToleranceSeconds >= convergenceHoldSeconds;
  }
}
