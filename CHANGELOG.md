# Changelog

## [Unreleased]

## [0.1.0] — 2026-12-05

Initial implementation.

- `AStarParkAlgorithm`: A* park algorithm ported from the 20373 codebase's `AStarPathfinder` (6 in cell grid, octile heuristic, line-of-sight verified legs, string-pulling smoothing).
- `DijkstraParkAlgorithm`: Dijkstra park algorithm ported from the 20373 codebase's old `DijkstraPathfinder` (visibility graph over start, goal, and the 18/72/126 lattice).
- `LeaveZoneAlgorithm`: leave algorithm ported from the 20373 codebase's `LeaveZone`, with the field and wall buffer as a `FieldPerimeter` parameter instead of hardcoded constants.
- `Obstacle` wraps a JTS `Geometry` (rect / circle / polygon factories); `BiobuzzField` is the BIOBUZZ preset (two hive bases, four flowers, 144x144 field, 3 in wall margin).
- ftc module: Pedro Pathing 3.0.2 wrapper — `PoseConversions` (Waypoint <-> Pedro Pose), `ParkPaths` (waypoint list to a single Pedro path, `CompoundCurve` of lines, tangent heading, as in `Field.transitPath`), `BiobuzzPark` (park/leave paths on the BIOBUZZ field, `NoRouteException` when there is no route).
- `follow` folder (core + ftc): `IntakeBallPath` — the redesigned 20373 vision-guided pollen intake planner (detections → estimated ball waypoints; corrected 3.1 area scale, explicit `pitchDownDegrees`, lens offset, longest-sequence fallback, 9 in field clamp) with `IntakeBallPedroPath` (through/adaptive Bézier Pedro builder); `Weaver` — faithful port of Marrow's Bézier route generator through known targets (builder, `TargetOrderer`, `ObstacleAvoider`, `HeadingPolicy` FREE/LOCKED, visited/unvisited `WeaverResult`, `WeaverPedroPath` converter). See `core/.../follow/README.md` for the comparison, the v1-vs-redesign note, and the calibration TODOs.
- Gradle aligned to the proven versions (Gradle 8.9, AGP 8.7.0, Kotlin 2.1.20, Java 1.8), JitPack publishing for `core` and `ftc`, JUnit 5 unit tests for both modules.
