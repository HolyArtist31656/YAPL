// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.telemetry;

import java.util.Objects;
import org.wpilib.datalog.DataLog;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.datalog.StringLogEntry;
import org.wpilib.datalog.StructLogEntry;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructPublisher;
import yapl.core.YaplMotionController.MotionState;

/**
 * Publishes YAPL state, goal pose, distance, and cross-track error to NT4 for AdvantageScope, with
 * optional WPILib {@link DataLog} struct logging for deterministic offline {@code .wpilog} replay.
 */
public final class YaplTelemetry implements AutoCloseable {
  private final StructPublisher<Pose2d> goalPosePub;
  private final StringPublisher statePub;
  private final DoublePublisher distancePub;
  private final DoublePublisher ctePub;

  private final StructLogEntry<Pose2d> goalPoseLog;
  private final StringLogEntry stateLog;
  private final DoubleLogEntry distanceLog;
  private final DoubleLogEntry cteLog;

  public YaplTelemetry(String tableName) {
    this(tableName, null);
  }

  public YaplTelemetry(String tableName, DataLog dataLog) {
    Objects.requireNonNull(tableName, "tableName must not be null");
    NetworkTable table = NetworkTableInstance.getDefault().getTable(tableName);
    this.goalPosePub = table.getStructTopic("GoalPose", Pose2d.struct).publish();
    this.statePub = table.getStringTopic("State").publish();
    this.distancePub = table.getDoubleTopic("DistanceToGoalMeters").publish();
    this.ctePub = table.getDoubleTopic("CrossTrackErrorMeters").publish();

    if (dataLog != null) {
      String prefix = tableName.startsWith("/") ? tableName : "/" + tableName;
      this.goalPoseLog = StructLogEntry.create(dataLog, prefix + "/GoalPose", Pose2d.struct);
      this.stateLog = new StringLogEntry(dataLog, prefix + "/State");
      this.distanceLog = new DoubleLogEntry(dataLog, prefix + "/DistanceToGoalMeters");
      this.cteLog = new DoubleLogEntry(dataLog, prefix + "/CrossTrackErrorMeters");
    } else {
      this.goalPoseLog = null;
      this.stateLog = null;
      this.distanceLog = null;
      this.cteLog = null;
    }
  }

  public void publish(
      MotionState state, Pose2d goalPose, double distanceMeters, double crossTrackErrorMeters) {
    Objects.requireNonNull(state, "state must not be null");
    String stateName = state.name();
    statePub.set(stateName);
    if (goalPose != null) {
      goalPosePub.set(goalPose);
    }
    distancePub.set(distanceMeters);
    ctePub.set(crossTrackErrorMeters);

    if (stateLog != null) {
      stateLog.append(stateName);
      if (goalPose != null) {
        goalPoseLog.append(goalPose);
      }
      distanceLog.append(distanceMeters);
      cteLog.append(crossTrackErrorMeters);
    }
  }

  @Override
  public void close() {
    goalPosePub.close();
    statePub.close();
    distancePub.close();
    ctePub.close();
  }
}
