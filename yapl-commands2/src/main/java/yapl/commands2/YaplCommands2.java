// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.commands2;

import java.util.Objects;
import org.wpilib.command2.Command;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;
import yapl.core.DriveInterface;
import yapl.core.MotionConstraints;
import yapl.core.YaplMotionController;

/** Thin WPILib Commands v2 wrapper around {@link YaplMotionController}. */
public final class YaplCommands2 {
  private static final double DEFAULT_DT_SECONDS = 0.02;

  private YaplCommands2() {}

  public static Command pathfindToPose(
      YaplMotionController controller,
      DriveInterface drive,
      Subsystem driveSubsystem,
      Pose2d blueOriginGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveSubsystem, "driveSubsystem must not be null");

    double[] lastTime = new double[1];
    return new FunctionalCommand(
        () -> {
          lastTime[0] = Timer.getTimestamp();
          controller.startPathfindToPose(
              drive.poseSupplier().get(),
              drive.fieldSpeedsSupplier().get(),
              blueOriginGoal,
              constraints);
        },
        () -> {
          double now = Timer.getTimestamp();
          double dt = Math.max(1e-3, now - lastTime[0]);
          lastTime[0] = now;
          drive
              .fieldSpeedsConsumer()
              .accept(controller.update(drive.poseSupplier().get(), Math.min(dt, 0.1)));
        },
        interrupted -> {
          controller.cancel();
          drive.stop();
        },
        controller::isFinished,
        driveSubsystem);
  }

  public static Command driveToPose(
      YaplMotionController controller,
      DriveInterface drive,
      Subsystem driveSubsystem,
      Pose2d blueOriginGoal,
      MotionConstraints constraints) {
    Objects.requireNonNull(controller, "controller must not be null");
    Objects.requireNonNull(drive, "drive must not be null");
    Objects.requireNonNull(driveSubsystem, "driveSubsystem must not be null");

    return new FunctionalCommand(
        () -> controller.startDriveToPose(drive.poseSupplier().get(), blueOriginGoal, constraints),
        () ->
            drive
                .fieldSpeedsConsumer()
                .accept(controller.update(drive.poseSupplier().get(), DEFAULT_DT_SECONDS)),
        interrupted -> {
          controller.cancel();
          drive.stop();
        },
        controller::isFinished,
        driveSubsystem);
  }
}
