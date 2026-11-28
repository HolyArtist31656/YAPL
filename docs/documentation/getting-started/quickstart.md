# Quickstart

## 1. Pure State-Machine (`yapl-core`)
```java
NavGrid grid = NavGridJsonLoader.fromPath(Path.of("deploy/navgrid.json"));
YaplMotionController controller =
    new YaplMotionController(
        new BitSetThetaStarPathfinder(grid),
        PolylineFollower.defaultSwerve(),
        PolarDriveToPose.defaultSwerve(),
        CbfObstacleFilter.defaultFilter(),
        new AllianceFlipper(16.54, 8.21, AllianceFlipper.FlipMode.ROTATIONAL_180),
        () -> isRedAlliance);

controller.startPathfindToPose(pose, fieldSpeeds, blueGoal, MotionConstraints.defaultSwerve());
// In periodic():
ChassisVelocities cmd = controller.update(currentPose, 0.02);
```

## 2. Commands v3 (`yapl-commands3`)
```java
Command goScore =
    YaplCommands3.pathfindToPose(
        controller, driveInterface, driveMechanism, blueGoal, MotionConstraints.defaultSwerve());
```
`YaplCommands3` attaches `.whenCanceled(...)` before `.named(...)` so the drivetrain always stops immediately if the coroutine is canceled while suspended.
