// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.nav.Pathfinder;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.safety.CbfObstacleFilter.CircularObstacle;

/**
 * Pure state-machine 3-layer motion controller (Global Pathfinder -> Geometric Polyline Follower ->
 * Polar Close-In Aligner) with CBF obstacle filtering, cross-backend rotation overrides, alliance
 * flipping, and stall timeouts.
 */
public final class YaplMotionController {
  public enum MotionState {
    IDLE,
    FOLLOWING_POLYLINE,
    CLOSE_IN_ALIGN,
    ARRIVED,
    STALLED,
    NO_PATH
  }

  private static final double STALL_PROGRESS_EPSILON_METERS = 0.02;

  private final Pathfinder pathfinder;
  private final PolylineFollower polylineFollower;
  private final PolarDriveToPose closeInAligner;
  private final CbfObstacleFilter cbfFilter;
  private final AllianceFlipper allianceFlipper;
  private final BooleanSupplier shouldFlipAlliance;

  private MotionState state = MotionState.IDLE;
  private Pose2d activeGoal = new Pose2d();
  private MotionConstraints activeConstraints = MotionConstraints.defaultSwerve();
  private Supplier<OptionalDouble> rotationOverride = OptionalDouble::empty;
  private List<CircularObstacle> dynamicObstacles = List.of();

  private double bestDistanceMeters = Double.POSITIVE_INFINITY;
  private double stallTimerSeconds;

  public YaplMotionController(
      Pathfinder pathfinder,
      PolylineFollower polylineFollower,
      PolarDriveToPose closeInAligner,
      CbfObstacleFilter cbfFilter,
      AllianceFlipper allianceFlipper,
      BooleanSupplier shouldFlipAlliance) {
    this.pathfinder = Objects.requireNonNull(pathfinder, "pathfinder must not be null");
    this.polylineFollower =
        Objects.requireNonNull(polylineFollower, "polylineFollower must not be null");
    this.closeInAligner = Objects.requireNonNull(closeInAligner, "closeInAligner must not be null");
    this.cbfFilter = Objects.requireNonNull(cbfFilter, "cbfFilter must not be null");
    this.allianceFlipper =
        Objects.requireNonNull(allianceFlipper, "allianceFlipper must not be null");
    this.shouldFlipAlliance =
        Objects.requireNonNull(shouldFlipAlliance, "shouldFlipAlliance must not be null");
  }

  public void warmup() {
    pathfinder.warmup();
  }

  public void setRotationOverride(Supplier<OptionalDouble> rotationOverrideRadPerSec) {
    this.rotationOverride =
        rotationOverrideRadPerSec != null ? rotationOverrideRadPerSec : OptionalDouble::empty;
  }

  public void clearRotationOverride() {
    this.rotationOverride = OptionalDouble::empty;
  }

  public void setDynamicObstacles(List<CircularObstacle> obstacles) {
    this.dynamicObstacles = obstacles != null ? List.copyOf(obstacles) : List.of();
  }

  public MotionState startPathfindToPose(
      Pose2d currentPose,
      ChassisVelocities currentFieldSpeeds,
      Pose2d blueOriginGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    Objects.requireNonNull(currentFieldSpeeds, "currentFieldSpeeds must not be null");
    Objects.requireNonNull(blueOriginGoal, "blueOriginGoal must not be null");
    this.activeConstraints = Objects.requireNonNull(constraints, "constraints must not be null");
    this.activeGoal =
        shouldFlipAlliance.getAsBoolean() ? allianceFlipper.flip(blueOriginGoal) : blueOriginGoal;
    resetTracking(currentPose);

    double directDist = currentPose.getTranslation().getDistance(activeGoal.getTranslation());
    if (directDist <= activeConstraints.terminalHandoffRadiusMeters()) {
      state = MotionState.CLOSE_IN_ALIGN;
      return state;
    }

    Optional<List<Translation2d>> route =
        pathfinder.findPath(currentPose.getTranslation(), activeGoal.getTranslation());
    if (route.isEmpty()) {
      state = MotionState.NO_PATH;
      return state;
    }

    polylineFollower.setPath(route.get(), activeGoal.getRotation(), currentFieldSpeeds);
    state = MotionState.FOLLOWING_POLYLINE;
    return state;
  }

  public MotionState startDriveToPose(
      Pose2d currentPose, Pose2d blueOriginGoal, MotionConstraints constraints) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    Objects.requireNonNull(blueOriginGoal, "blueOriginGoal must not be null");
    this.activeConstraints = Objects.requireNonNull(constraints, "constraints must not be null");
    this.activeGoal =
        shouldFlipAlliance.getAsBoolean() ? allianceFlipper.flip(blueOriginGoal) : blueOriginGoal;
    resetTracking(currentPose);
    state = MotionState.CLOSE_IN_ALIGN;
    return state;
  }

  public void cancel() {
    state = MotionState.IDLE;
    closeInAligner.reset();
    stallTimerSeconds = 0.0;
  }

  public ChassisVelocities update(Pose2d currentPose, double dtSeconds) {
    Objects.requireNonNull(currentPose, "currentPose must not be null");
    if (!Double.isFinite(dtSeconds) || dtSeconds < 0.0) {
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }

    return switch (state) {
      case IDLE, ARRIVED, STALLED, NO_PATH -> new ChassisVelocities(0.0, 0.0, 0.0);
      case FOLLOWING_POLYLINE -> {
        double distToGoal = currentPose.getTranslation().getDistance(activeGoal.getTranslation());
        if (checkStall(distToGoal, dtSeconds)) {
          state = MotionState.STALLED;
          yield new ChassisVelocities(0.0, 0.0, 0.0);
        }
        if (distToGoal <= activeConstraints.terminalHandoffRadiusMeters()) {
          closeInAligner.reset();
          state = MotionState.CLOSE_IN_ALIGN;
          yield stepCloseIn(currentPose, dtSeconds);
        }
        ChassisVelocities raw =
            polylineFollower.calculate(currentPose, activeConstraints, dtSeconds, rotationOverride);
        yield cbfFilter.filter(
            currentPose.getTranslation(), raw, dynamicObstacles, activeConstraints.maxLinearMps());
      }
      case CLOSE_IN_ALIGN -> stepCloseIn(currentPose, dtSeconds);
    };
  }

  public MotionState getState() {
    return state;
  }

  public boolean isFinished() {
    return switch (state) {
      case ARRIVED, STALLED, NO_PATH, IDLE -> true;
      case FOLLOWING_POLYLINE, CLOSE_IN_ALIGN -> false;
    };
  }

  public Pose2d getActiveGoal() {
    return activeGoal;
  }

  public double getLastCrossTrackErrorMeters() {
    return polylineFollower.getLastCrossTrackErrorMeters();
  }

  private ChassisVelocities stepCloseIn(Pose2d currentPose, double dtSeconds) {
    double distToGoal = currentPose.getTranslation().getDistance(activeGoal.getTranslation());
    if (checkStall(distToGoal, dtSeconds)) {
      state = MotionState.STALLED;
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    ChassisVelocities raw =
        closeInAligner.calculate(
            currentPose, activeGoal, activeConstraints, dtSeconds, rotationOverride);
    if (closeInAligner.isArrived()) {
      state = MotionState.ARRIVED;
      return new ChassisVelocities(0.0, 0.0, 0.0);
    }
    return cbfFilter.filter(
        currentPose.getTranslation(), raw, dynamicObstacles, activeConstraints.maxLinearMps());
  }

  private boolean checkStall(double currentDistance, double dtSeconds) {
    if (activeConstraints.stallTimeoutSeconds() <= 0.0) {
      return false;
    }
    if (currentDistance + STALL_PROGRESS_EPSILON_METERS < bestDistanceMeters) {
      bestDistanceMeters = currentDistance;
      stallTimerSeconds = 0.0;
      return false;
    }
    if (currentDistance <= activeConstraints.positionToleranceMeters()) {
      stallTimerSeconds = 0.0;
      return false;
    }
    stallTimerSeconds += dtSeconds;
    return stallTimerSeconds >= activeConstraints.stallTimeoutSeconds();
  }

  private void resetTracking(Pose2d currentPose) {
    closeInAligner.reset();
    bestDistanceMeters = currentPose.getTranslation().getDistance(activeGoal.getTranslation());
    stallTimerSeconds = 0.0;
  }
}
