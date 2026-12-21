# FtcAutoPark

FIRST Tech Challenge library for automated leaving and parking, built for the BIOBUZZ season from team 20373's robot code.

## Modules

- **core** — pure JVM, Java 8. The algorithms, the field model, and the BIOBUZZ preset. No Android, no FTC SDK, no Pedro dependency: it runs in plain JUnit tests. The `follow` folder inside core holds the target-following planners (see below).
- **ftc** — Android library. The Pedro Pathing wrapper: pose conversions, waypoint lists to Pedro paths, the BIOBUZZ park/leave helpers, and the Pedro path builders for the `follow` planners. Depends on `core` and Pedro Pathing 3.0.2.

## Coordinates

Published to JitPack as `com.github.shlok-k720.FtcAutoPark:core:v0.3.1` and `com.github.shlok-k720.FtcAutoPark:ftc:v0.3.1` (group `com.github.shlok-k720.FtcAutoPark`, see `gradle.properties` — keep `VERSION_NAME` in step with the git tag).

## Usage — core

```java
RobotConfig config = new RobotConfig();
config.setBotWidth(17.0);
config.setBotLength(17.0);

Waypoint start = new Waypoint(24.0, 72.0, 0.0);
Waypoint end = new Waypoint(120.0, 72.0, 0.0);
Obstacle[] obstacles = BiobuzzField.obstacles();

// A* over a 24x24 cell grid (the 20373 park algorithm).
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

```java
// Zone targeting (core): the park target inside a loading zone.
ParkZone red = BiobuzzField.redLoadingZone(); // x 0-12, y 96-120
Waypoint target = red.parkTarget(config, start, 3.0); // innerVal 3 in, heading 0
// Blue is the point-mirror in the 141.5 frame: x 129.5-141.5, y 21.5-45.5.
ParkZone blue = BiobuzzField.blueLoadingZone();
```

## Usage — ftc (Pedro)

Poses in, paths out: the ftc module speaks Pedro `Pose` everywhere.
`AutoPark` is the facade to use — see below. The static helpers are
Pose-clean too (`BiobuzzPark`, `ParkPaths`, `IntakeBallPedroPath` take
`Pose`s / pose lists); the one core-typed entry point left is
`FollowPedroPath.toPath(FollowResult)` — by design, since a plain pose
list is `ParkPaths.toPedroPath` and the cubic chain only exists inside
a `FollowResult`, whose visited/unvisited targets `AutoPark` re-exposes
as Poses.

```java
// A* park path on the BIOBUZZ field, as a single Pedro path. Follow it
// with your own Follower (built from your Localizer, Drivetrain,
// Algorithm); atParametricEnd() is the team's park completion check.
AutoPark park = AutoPark.biobuzz(() -> currentPose, config);
Path toPark = park.parkPath(new Pose(120.0, 72.0, 0.0));
follower.follow(toPark);
// Or park into the loading zone (innerVal 3 in — the 20373 starting value):
Path toZone = park.parkPathToZone(BiobuzzField.redLoadingZone(), 3.0);
follower.follow(toZone);
// Or leave instead:
Path leave = park.leavePath();
follower.follow(leave);
```

`ParkPaths.toPedroPath` mirrors the team's `Field.transitPath`: one path over a `CompoundCurve` of straight legs, so the follower decelerates once globally instead of braking at every corner, with tangent heading by default (pass your own `Interpolator` for anything else). `BiobuzzPark` throws `NoRouteException` when there is no route (or nothing to leave).

## Usage — AutoPark (path-only facade)

`AutoPark` is the instance version of the above: it holds the config, algorithms, obstacles, perimeter and a pose supplier, and builds Pedro paths from the current pose. It is path-only — it never drives. Follow the returned path with your own Follower; `atParametricEnd()` is the team's park completion check.

```java
AutoPark park = AutoPark.biobuzz(() -> currentPose, config); // A* + LeaveZone + TargetRoutePlanner, BIOBUZZ field
Path toPark = park.parkPath(new Pose(120.0, 72.0, 0.0));
Path toParkDijkstra = park.parkPath(new Pose(120.0, 72.0, 0.0), new DijkstraParkAlgorithm());
Path leave = park.leavePath();
Path route = park.routePath(targets); // unreachable targets are reported, not dropped
follower.follow(toPark);
```

The pose results are available for inspection before conversion (`parkPoses(end)`, `leavePoses()`, `routeResult(targets)`), and `park.getLastUnvisitedTargets()` / `getLastVisitedTargets()` expose the last route's targets even when the conversion throws. `park.intakePath(poses)` converts a pose list to a smooth Pedro path; ball estimation stays in `IntakeBallPath` — there is no detections-based overload here. `BiobuzzPark` stays as-is as the static helpers; `AutoPark` is the facade over the same converters (`ParkPaths`, `FollowPedroPath`, `IntakeBallPedroPath`).

Zone targeting — `innerVal` is back, as `parkPathToZone(zone, innerVal)`:

```java
// Into the red loading zone, trailing face 3 in inside the boundary
// (the 20373 starting value — Robot.moveToParkZone uses 3,
// "TODO TUNE INNER VAL", was 8).
Path toZone = park.parkPathToZone(BiobuzzField.redLoadingZone(), 3.0);
Path toZoneDijkstra = park.parkPathToZone(BiobuzzField.blueLoadingZone(), 3.0,
        new DijkstraParkAlgorithm());
// Or just the target, without a path (heading 0, wall-clamped):
Pose target = park.parkTarget(BiobuzzField.redLoadingZone(), 3.0);
```

The target is the closest boundary point plus the inward direction (toward the zone centroid) times (`innerVal` + body extent), capped at the centroid and wall-clamped to the 141.5 in field — the 20373 `Field.generatePathToLoadingZoneShortest` math, ported as core `ParkZone`. The target is an exact port, but the route to it is this library's own planner (A* by default), not 20373's clearance-checked transit path, so the two do not produce identical paths. If the robot already overlaps the zone there is no path: `parkTarget` / `parkPathToZone` throw `NoRouteException`. The blue zone is the point-mirror of red in the 141.5 frame (x 129.5–141.5, y 21.5–45.5), matching the live 20373 code exactly (Dec 5, 2026 migration, 6e9ff80); see `BiobuzzField.blueLoadingZone()`. The old `generatePathToPark(double innerVal)` stays dropped: a bare double never had a zone to aim at, and the zone is now an explicit argument.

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
Path ballPath = IntakeBallPedroPath.toPedroPath(
        PoseConversions.toPedro(balls.getPath()));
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

## Logging

The planners log straight to FTCUtils' `Logger` under this library's
typed label, `com.rmsftc.autopark.logging.AutoParkLogType.AUTOPARK` — there is
no autopark `Log` wrapper to wire up (the same pattern
BehaviorArchitectures' modules use). Core depends on FTCUtils'
lightweight `:logger` module (`com.github.shlok-k720.FTCUtils:logger`)
as an `api` dependency — `AutoParkLogType` implements FTCUtils'
`LogType` in core's public API and you pass it to
`Logger.enableType(...)`, so consumers need that type on their
compile classpath; the ftc module gets it through core. You receive
it transitively either way; nothing else to add.

Quiet by default: `WARN`/`ERROR` bypass the type filter, so a
no-route warning shows up in whatever Logger sink you already have
attached (telemetry, file, logcat) with zero setup — even if you
never enable the type, and even after `disableType(...)` below. That
bypass is only the type filter: a global or per-type minimum level
above `WARN` (e.g. `LogLevel.ERROR`) still drops warnings. The
`DEBUG` one-line plan summaries stay off until you opt in, e.g. in your OpMode's init:

```java
import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;

Logger.enableType(AutoParkLogType.AUTOPARK); // DEBUG plan summaries too
```

```kotlin
import com.rmsftc.autopark.logging.AutoParkLogType
import com.rmsftc.utils.logger.Logger

Logger.enableType(AutoParkLogType.AUTOPARK)
```

What you get: a `WARN` whenever a planner gives up or drops something
— no park route, with the reason (start/end inside an inflated
obstacle, no reachable cell, search exhausted, trapped); a follow
target skipped as unreachable, blocked, or across an un-routable
barrier; a `NoRouteException` about to be thrown by the ftc module —
and a `DEBUG` one-line summary of each successful plan (waypoint and
visited counts). Nothing logs per search node or per detection, so it
can stay on during a match. Silence the summaries again with
`Logger.disableType(AutoParkLogType.AUTOPARK)` (warnings still pass —
see the bypass note above), or keep warnings only with
`Logger.setMinimumLevel(AutoParkLogType.AUTOPARK, LogLevel.WARN)`.

## What is ported from the 20373 codebase

- `AStarParkAlgorithm` — `AStarPathfinder` (grid A*, octile heuristic, line-of-sight verified legs, string-pulling smoothing).
- `DijkstraParkAlgorithm` — the old `DijkstraPathfinder` (visibility graph over start, goal, and the 18/70.75/123.5 lattice; obstacle corners deliberately not nodes).
- `LeaveZoneAlgorithm` — `LeaveZone` (clamp the centre into the clear region; heading preserved).
- `BiobuzzField` — `FieldCoordinates` hive bases and flowers, and `Field`'s inflation rule.
- `ParkZone` — `Field.generatePathToLoadingZoneShortest`: the park target inside an axis-aligned zone (closest boundary point + inward direction × (`innerVal` + body extent), capped at the centroid, wall-clamped to the 141.5 in field, end heading 0; already-overlapping throws). `BiobuzzField.redLoadingZone()` / `blueLoadingZone()` are the BIOBUZZ presets — red x 0–12, y 96–120; blue its point-mirror in the 141.5 frame, x 129.5–141.5, y 21.5–45.5, matching the live 20373 code (see `BiobuzzField.blueLoadingZone()`).
- `ParkPaths` — `Field.transitPath` (single `CompoundCurve` path, tangent heading).
- `IntakeBallPath` (redesigned) — the 20373 vision-guided pollen intake planner: camera detections → estimated ball positions → score-sequenced waypoints, with the corrected area scale (3.1), explicit `pitchDownDegrees`, lens offset, longest-sequence fallback, and 9 in field clamp. Its Pedro path builder is `IntakeBallPedroPath` (through/adaptive Bézier, not `ParkPaths` — line legs cut corners past balls).
- `TargetRoutePlanner` — known targets, sequenced with park legs: greedy nearest-neighbour ordering, each leg routed by a `ParkAlgorithm` (A* by default, Dijkstra on request), unreachable targets reported in `getUnvisitedTargets()`. Implements `FollowAlgorithm`; its Pedro converter is `FollowPedroPath` (delegates to `ParkPaths`).
- `WeaverRoutePlanner` — known targets, one smooth Bézier curve: a slim reimplementation of Marrow's Weaver algorithm on JTS (MIT, Skeleton-Army/Marrow) — brute-force ordering to 7 targets, else greedy + 2-opt, intake capture points, visibility-graph avoidance around JTS-buffered obstacles, visited/unvisited results. Implements `FollowAlgorithm` (clearance / intake width are constructor arguments, no `Config`); its Pedro converter is `FollowPedroPath` (translates the cubic chain).

The A* grid (24 cells per side, each 141.5 / 24 ≈ 5.90 in) and the Dijkstra lattice (18 / 70.75 / 123.5) are built for the real 141.5x141.5 field, so a park leg no longer plans outside the boundary. Threading a field size through `ParkAlgorithm` is still a future step, not in v0.2.0 — the size is a constant in each algorithm. The library does not build your `Follower` — that needs your robot's localizer, drivetrain, and algorithm.

## Building

Gradle 8.9, AGP 8.7.0, Kotlin 2.1.20, Java 8 — the same proven versions as FTCUtils and BehaviorArchitectures. `./gradlew :core:test :ftc:testDebugUnitTest` runs the unit tests (JUnit 5, no robot needed). Tag `v0.3.1` to publish it on JitPack.
