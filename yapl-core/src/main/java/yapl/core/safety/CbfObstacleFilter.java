// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.safety;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** Zero-solver closed-form Control Barrier Function (CBF) safety filter (Singletary &amp; Ames). */
public final class CbfObstacleFilter {
  private static final double MIN_NORM = 1e-6;

  public record CircularObstacle(Translation2d center, double clearanceRadiusMeters) {
    public CircularObstacle {
      Objects.requireNonNull(center, "center must not be null");
      if (!Double.isFinite(clearanceRadiusMeters) || clearanceRadiusMeters <= 0.0) {
        throw new IllegalArgumentException("clearanceRadiusMeters must be positive");
      }
    }
  }

  private final double alpha;

  public CbfObstacleFilter(double alpha) {
    if (!Double.isFinite(alpha) || alpha <= 0.0) {
      throw new IllegalArgumentException("alpha must be positive");
    }
    this.alpha = alpha;
  }

  public static CbfObstacleFilter defaultFilter() {
    return new CbfObstacleFilter(1.0);
  }

  public ChassisVelocities filter(
      Translation2d robotPos,
      ChassisVelocities desired,
      List<CircularObstacle> obstacles,
      double maxLinearMps) {
    double vx = desired.vx;
    double vy = desired.vy;
    if (obstacles == null || obstacles.isEmpty()) {
      return desired;
    }

    for (CircularObstacle obs : obstacles) {
      double dx = robotPos.getX() - obs.center().getX();
      double dy = robotPos.getY() - obs.center().getY();
      double dist = Math.hypot(dx, dy);
      if (dist < MIN_NORM) {
        continue;
      }
      double nx = dx / dist;
      double ny = dy / dist;
      double h = dist - obs.clearanceRadiusMeters();
      double hDot = nx * vx + ny * vy;
      double psi = hDot + alpha * h;
      if (psi < 0.0) {
        vx -= psi * nx;
        vy -= psi * ny;
      }
    }

    double speed = Math.hypot(vx, vy);
    if (speed > maxLinearMps && speed > MIN_NORM) {
      double scale = maxLinearMps / speed;
      vx *= scale;
      vy *= scale;
    }
    return new ChassisVelocities(vx, vy, desired.omega);
  }
}
