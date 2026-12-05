# FtcAutoPark

FIRST Tech Challenge library for automated leaving and parking, built for the BIOBUZZ season from team 20373's robot code.

## Modules

- **core** — pure JVM, Java 8. The algorithms, the field model, and the BIOBUZZ preset. No Android, no FTC SDK, no Pedro dependency: it runs in plain JUnit tests. The `follow` folder inside core holds the target-following planners (see below).
- **ftc** — Android library. The Pedro Pathing wrapper: pose conversions, waypoint lists to Pedro paths, the BIOBUZZ park/leave helpers, and the Pedro path builders for the `follow` planners. Depends on `core` and Pedro Pathing 3.0.2.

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
// A* park path on the BIOBUZZ field, as a single Pedro path. Follow it
// with your own Follower (built from your Localizer, Drivetrain,
// Algorithm); atParametricEnd() is the team's park completion check.
Path path = BiobuzzPark.parkPath(config, start, end);
follower.follow(path);
// Or leave instead:
Path leave = BiobuzzPark.leavePath(config, start);
follower.follow(leave);

// The pieces, if you want them separately:
Pose pedroPose = PoseConversions.toPedro(waypoint);
Waypoint waypoint = PoseConversions.toWaypoint(pedroPose);
Path path = ParkPaths.toPedroPath(pathResult.getPath()); // one segment, tangent heading
```

`ParkPaths.toPedroPath` mirrors the team's `Field.transitPath`: one path over a `CompoundCurve` of straight legs, so the follower decelerates once globally instead of braking at every corner, with tangent heading by default (pass your own `Interpolator` for anything else). `BiobuzzPark` throws `NoRouteException` when there is no route (or nothing to leave).

## Usage — follow (target following)

Two planners in `core/.../follow/` (compared in detail in
`core/src/main/java/com/rmsftc/autopark/follow/README.md`):

```java
// IntakeBallPath — balls the camera sees right now, at unknown positions.
// Detections in, ordered ball waypoints out; the mount and area scale are
// placeholders until calibrated (see the follow README).
IntakeBallPath.CameraMount mount = new IntakeBallPath.CameraMount(6.0, 35.0, 0.0, 0.0);
PathResult balls = IntakeBallPath.generateIntakePath(
        robotPose, detections, mount, 3, new IntakeBallPath.Tunables());
Path ballPath = IntakeBallPedroPath.toPedroPath(balls);
follower.follow(ballPath);

// Weaver — targets whose field positions are already known, with obstacle
// avoidance, heading policies, and visited/unvisited accounting.
// Ported from Skeleton-Army/Marrow (MIT).
WeaverResult woven = Weaver.builder()
        .start(robotPose)
        .targets(targets)          // Waypoints; NaN heading = no heading
        .end(destination)
        .obstacles(BiobuzzField.obstacles())
        .generate();
follower.follow(WeaverPedroPath.toPath(woven));
// woven.getVisitedTargets() / woven.getUnvisitedTargets()
```

`IntakeBallPath` is the redesigned 20373 vision intake planner (not the v1
file — its estimator, frame transform, and sequencer were all wrong; see the
follow README). `Weaver` is a faithful port of Marrow's weaver package
(`WeaverResult` is Marrow's `PathResult` renamed — the library already has
one); its `Point`/`Zone` types stay package-private internals and the public
boundary uses the library's `Waypoint` and `Obstacle`.

## What is ported from the 20373 codebase

- `AStarParkAlgorithm` — `AStarPathfinder` (grid A*, octile heuristic, line-of-sight verified legs, string-pulling smoothing).
- `DijkstraParkAlgorithm` — the old `DijkstraPathfinder` (visibility graph over start, goal, and the 18/72/126 lattice; obstacle corners deliberately not nodes).
- `LeaveZoneAlgorithm` — `LeaveZone` (clamp the centre into the clear region; heading preserved).
- `BiobuzzField` — `FieldCoordinates` hive bases and flowers, and `Field`'s inflation rule.
- `ParkPaths` — `Field.transitPath` (single `CompoundCurve` path, tangent heading).
- `IntakeBallPath` (redesigned) — the 20373 vision-guided pollen intake planner: camera detections → estimated ball positions → score-sequenced waypoints, with the corrected area scale (3.1), explicit `pitchDownDegrees`, lens offset, longest-sequence fallback, and 9 in field clamp. Its Pedro path builder is `IntakeBallPedroPath` (through/adaptive Bézier, not `ParkPaths` — line legs cut corners past balls).
- `Weaver` — Marrow's Bézier route generator through known field targets (MIT, Skeleton-Army/Marrow): builder, `TargetOrderer` (greedy + 2-opt, exhaustive to 7), `ObstacleAvoider`, `HeadingPolicy` FREE/LOCKED with turnaround paths, visited/unvisited results. Its Pedro converter is `WeaverPedroPath`.

The A* grid and the Dijkstra lattice assume the 144 in field; threading a field size through `ParkAlgorithm` is a future step, not in 0.1.0. The library does not build your `Follower` — that needs your robot's localizer, drivetrain, and algorithm.

## Building

Gradle 8.9, AGP 8.7.0, Kotlin 2.1.20, Java 8 — the same proven versions as FTCUtils and BehaviorArchitectures. `./gradlew :core:test :ftc:testDebugUnitTest` runs the unit tests (JUnit 5, no robot needed). Tag `v0.1.0` to publish it on JitPack.
