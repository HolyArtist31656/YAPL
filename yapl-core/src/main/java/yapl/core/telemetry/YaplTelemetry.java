// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructPublisher;
import yapl.core.YaplMotionController.MotionState;

/** Publishes YAPL state, goal pose, distance, and cross-track error to NT4 for AdvantageScope. */
public final class YaplTelemetry implements AutoCloseable {
  private final StructPublisher<Pose2d> goalPosePub;
  private final StringPublisher statePub;
  private final DoublePublisher distancePub;
  private final DoublePublisher ctePub;

  public YaplTelemetry(String tableName) {
    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
    this.goalPosePub = table.getStructTopic("GoalPose", Pose2d.struct).publish();
    this.statePub = table.getStringTopic("State").publish();
    this.distancePub = table.getDoubleTopic("DistanceToGoalMeters").publish();
    this.ctePub = table.getDoubleTopic("CrossTrackErrorMeters").publish();
  }

  public void publish(
      MotionState state, Pose2d goalPose, double distanceMeters, double crossTrackErrorMeters) {
    statePub.set(state.name());
    if (goalPose != null) {
      goalPosePub.set(goalPose);
    }
    distancePub.set(distanceMeters);
    ctePub.set(crossTrackErrorMeters);
  }

  @Override
  public void close() {
    goalPosePub.close();
    statePub.close();
    distancePub.close();
    ctePub.close();
  }
}
