# NavGrid & JSON Loading

`NavGridJsonLoader` parses both:
1. **PathPlanner `navgrid.json`** (`field_size`, `nodeSizeMeters`, boolean `grid` matrix).
2. **YACS `onshape-field-exporter`** rectangular obstacle lists (`obstacles` with `minX`, `minY`, `maxX`, `maxY`, and optional `inflationMeters`).

```java
NavGrid grid = NavGridJsonLoader.fromPath(Path.of("src/main/deploy/navgrid.json"));
grid.clearDynamicObstacles();
grid.addDynamicCircle(opponentPose.getTranslation(), 0.65);
```
