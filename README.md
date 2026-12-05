# FtcAutoPark

FIRST Tech Challenge library for automated leaving and parking, built for the BIOBUZZ season from team 20373's robot code.

## Modules

- **core** — pure JVM, Java 8. The algorithms, the field model, and the BIOBUZZ preset. No Android, no FTC SDK, no Pedro dependency: it runs in plain JUnit tests.
- **ftc** — Android library. The Pedro Pathing wrapper: pose conversions, waypoint lists to Pedro paths, a follower wrapper, and the BIOBUZZ park/leave helpers. Depends on `core` and Pedro Pathing 3.0.2.

## Coordinates

Published to JitPack as `com.github.shlok-k720.FtcAutoPark:core:0.1.0` and `com.github.shlok-k720.FtcAutoPark:ftc:0.1.0` (group `com.github.shlok-k720.FtcAutoPark`, see `gradle.properties` — keep `VERSION_NAME` in step with the git tag).

## Usage — core

```java
RobotConfig config = new RobotConfig();
config.setBotWidth(17.0);
config.setBotLength(17.0);

Waypoint start = new Waypoint(24.0, 72.0, 0.0);
Waypoint end = new Waypoint(120.0, 72.0, 0.0);
Obstacle[] obstacles = BiobuzzField.obstacles();

// A* over a 6 in cell grid (the 20373 park algorithm).
PathResult astar = new AStarParkAlgorithm().calculatePathToPark(config, start, end, obstacles);
// Dijkstra over a visibility graph on a 3x3 lattice (the algorithm A* replaced).
PathResult dijkstra = new DijkstraParkAlgorithm().calculatePathToPark(config, start, end, obstacles);

for (Waypoint w : astar.getPath()) {
    // drive to w.x, w.y, facing w.heading
}

// Leave: shortest move off the wall (3 points when the robot does not park).
PathResult leave = new LeaveZoneAlgorithm()
        .calculatePathToLeave(config, start, BiobuzzField.perimeter());
```

Obstacles are raw JTS footprints — the algorithms inflate them by the robot's half-diagonal plus 1.0 in of clearance themselves, the same inflation the 20373 `Field` builds. `BiobuzzField` is the season preset: the two hive bases and the four flowers on the 144x144 in field. `FieldPerimeter` carries the field bounds plus a customizable wall buffer (BIOBUZZ defaults to 3.0 in).

## Usage — ftc (Pedro)

```java
// You own the Follower (built from your Localizer, Drivetrain, Algorithm);
// the library only wraps it.
ParkFollower parkFollower = new ParkFollower(follower);

// One call: A* park path on the BIOBUZZ field, converted to a single
// Pedro path, and followed. Then update() every loop until atEnd().
BiobuzzPark.followPark(parkFollower, config, start, end);
// Or leave instead:
BiobuzzPark.followLeave(parkFollower, config, start);

// The pieces, if you want them separately:
Pose pedroPose = PoseConversions.toPedro(waypoint);
Waypoint waypoint = PoseConversions.toWaypoint(pedroPose);
Path path = ParkPaths.toPedroPath(pathResult.getPath()); // one segment, tangent heading
parkFollower.follow(pathResult);
```

`ParkPaths.toPedroPath` mirrors the team's `Field.transitPath`: one path over a `CompoundCurve` of straight legs, so the follower decelerates once globally instead of braking at every corner, with tangent heading by default (pass your own `Interpolator` for anything else). `ParkFollower.atEnd()` is Pedro's `atParametricEnd()`, the team's park completion check. `BiobuzzPark` throws `NoRouteException` when there is no route (or nothing to leave).

## What is ported from the 20373 codebase

- `AStarParkAlgorithm` — `AStarPathfinder` (grid A*, octile heuristic, line-of-sight verified legs, string-pulling smoothing).
- `DijkstraParkAlgorithm` — the old `DijkstraPathfinder` (visibility graph over start, goal, and the 18/72/126 lattice; obstacle corners deliberately not nodes).
- `LeaveZoneAlgorithm` — `LeaveZone` (clamp the centre into the clear region; heading preserved).
- `BiobuzzField` — `FieldCoordinates` hive bases and flowers, and `Field`'s inflation rule.
- `ParkPaths` — `Field.transitPath` (single `CompoundCurve` path, tangent heading).
- `ParkFollower.atEnd()` — the team's park completion check (`atParametricEnd()`).

The A* grid and the Dijkstra lattice assume the 144 in field; threading a field size through `ParkAlgorithm` is a future step, not in 0.1.0. The library does not build your `Follower` — that needs your robot's localizer, drivetrain, and algorithm.

## Building

Gradle 8.9, AGP 8.7.0, Kotlin 2.1.20, Java 8 — the same proven versions as FTCUtils and BehaviorArchitectures. `./gradlew :core:test :ftc:testDebugUnitTest` runs the unit tests (JUnit 5, no robot needed). Tag `v0.1.0` to publish it on JitPack.
