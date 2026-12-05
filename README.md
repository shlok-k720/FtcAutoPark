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

Obstacles are raw JTS footprints — the algorithms inflate them by the robot's half-diagonal plus 1.0 in of clearance themselves, the same inflation the 20373 `Field` builds. `BiobuzzField` is the season preset: the two hive bases and the four flowers on the 141.5x141.5 in field, plus (in autonomous) the alliance midline — see `BiobuzzField.allObstacles(auto)`. The perimeter is a bounds, not an obstacle: the follow planners clamp the route inside it. `FieldPerimeter` carries the field bounds plus a customizable wall buffer (BIOBUZZ defaults to 3.0 in).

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

Three planners in `core/.../follow/` (compared in detail in
`core/src/main/java/com/rmsftc/autopark/follow/README.md`):

```java
// IntakeBallPath — balls the camera sees right now, at unknown positions.
// Detections in, ordered ball waypoints out; the mount and area scale are
// placeholders until calibrated (see the follow README). Pass the field's
// obstacles to drop balls inside a hive or across the midline in auto.
IntakeBallPath.CameraMount mount = new IntakeBallPath.CameraMount(6.0, 35.0, 0.0, 0.0);
PathResult balls = IntakeBallPath.generateIntakePath(
        robotPose, detections, mount, 3, new IntakeBallPath.Tunables(),
        BiobuzzField.allObstacles(true));
Path ballPath = IntakeBallPedroPath.toPedroPath(balls);
follower.follow(ballPath);

// TargetRoutePlanner and WeaverRoutePlanner — targets whose field
// positions are already known, behind one interface: FollowAlgorithm.
// Greedy park legs, or one smooth Bézier curve with obstacle avoidance
// and an intake standoff. The midline is just an obstacle:
// BiobuzzField.allObstacles(true) in auto, (false) in teleop.
FollowAlgorithm legs = new TargetRoutePlanner(); // A* legs by default; pass a DijkstraParkAlgorithm for lattice legs
FollowResult route = legs.follow(config, robotPose, targets, BiobuzzField.allObstacles(true));
follower.follow(FollowPedroPath.toPath(route));
// route.getUnvisitedTargets() — blocked targets, skipped not dropped

FollowAlgorithm woven = new WeaverRoutePlanner(4.0, 12.0); // clearance, intake width
FollowResult smooth = woven.follow(config, robotPose, targets, BiobuzzField.allObstacles(true));
follower.follow(FollowPedroPath.toPath(smooth));
// smooth.getVisitedTargets() / smooth.getUnvisitedTargets()
// smooth.getControlPoints() — the Bézier chain, empty for the leg planner
```

`IntakeBallPath` is the redesigned 20373 vision intake planner (not the v1
file — its estimator, frame transform, and sequencer were all wrong; see the
follow README). The two lean planners replace the full Weaver port Shlok
removed on Dec 5: `TargetRoutePlanner` sequences targets with park legs,
`WeaverRoutePlanner` reimplements Weaver's ordering, capture points, and
visibility-graph avoidance lean on JTS.

## What is ported from the 20373 codebase

- `AStarParkAlgorithm` — `AStarPathfinder` (grid A*, octile heuristic, line-of-sight verified legs, string-pulling smoothing).
- `DijkstraParkAlgorithm` — the old `DijkstraPathfinder` (visibility graph over start, goal, and the 18/72/126 lattice; obstacle corners deliberately not nodes).
- `LeaveZoneAlgorithm` — `LeaveZone` (clamp the centre into the clear region; heading preserved).
- `BiobuzzField` — `FieldCoordinates` hive bases and flowers, and `Field`'s inflation rule.
- `ParkPaths` — `Field.transitPath` (single `CompoundCurve` path, tangent heading).
- `IntakeBallPath` (redesigned) — the 20373 vision-guided pollen intake planner: camera detections → estimated ball positions → score-sequenced waypoints, with the corrected area scale (3.1), explicit `pitchDownDegrees`, lens offset, longest-sequence fallback, and 9 in field clamp. Its Pedro path builder is `IntakeBallPedroPath` (through/adaptive Bézier, not `ParkPaths` — line legs cut corners past balls).
- `TargetRoutePlanner` — known targets, sequenced with park legs: greedy nearest-neighbour ordering, each leg routed by a `ParkAlgorithm` (A* by default, Dijkstra on request), unreachable targets reported in `getUnvisitedTargets()`. Implements `FollowAlgorithm`; its Pedro converter is `FollowPedroPath` (delegates to `ParkPaths`).
- `WeaverRoutePlanner` — known targets, one smooth Bézier curve: a slim reimplementation of Marrow's Weaver algorithm on JTS (MIT, Skeleton-Army/Marrow) — brute-force ordering to 7 targets, else greedy + 2-opt, intake capture points, visibility-graph avoidance around JTS-buffered obstacles, visited/unvisited results. Implements `FollowAlgorithm` (clearance / intake width are constructor arguments, no `Config`); its Pedro converter is `FollowPedroPath` (translates the cubic chain).

The A* grid and the Dijkstra lattice still assume the 144 in field while the field itself is 141.5x141.5 — threading a field size through `ParkAlgorithm` is a future step, not in 0.1.0. Until it lands, a park leg can plan up to 2.5 in outside the real boundary, and the follow planners' field clamp is what keeps follow routes in-field. The library does not build your `Follower` — that needs your robot's localizer, drivetrain, and algorithm.

## Building

Gradle 8.9, AGP 8.7.0, Kotlin 2.1.20, Java 8 — the same proven versions as FTCUtils and BehaviorArchitectures. `./gradlew :core:test :ftc:testDebugUnitTest` runs the unit tests (JUnit 5, no robot needed). Tag `v0.1.0` to publish it on JitPack.
