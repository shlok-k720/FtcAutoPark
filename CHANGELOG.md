# Changelog

## [Unreleased]

## [0.1.0] — 2026-12-05

Initial implementation.

- `AStarParkAlgorithm`: A* park algorithm ported from the 20373 codebase's `AStarPathfinder` (6 in cell grid, octile heuristic, line-of-sight verified legs, string-pulling smoothing).
- `DijkstraParkAlgorithm`: Dijkstra park algorithm ported from the 20373 codebase's old `DijkstraPathfinder` (visibility graph over start, goal, and the 18/72/126 lattice).
- `LeaveZoneAlgorithm`: leave algorithm ported from the 20373 codebase's `LeaveZone`, with the field and wall buffer as a `FieldPerimeter` parameter instead of hardcoded constants.
- `Obstacle` wraps a JTS `Geometry` (rect / circle / polygon factories); `BiobuzzField` is the BIOBUZZ preset (two hive bases, four flowers, 144x144 field, 3 in wall margin).
- ftc module: Pedro Pathing 3.0.2 wrapper — `PoseConversions` (Waypoint <-> Pedro Pose), `ParkPaths` (waypoint list to a single Pedro path, `CompoundCurve` of lines, tangent heading, as in `Field.transitPath`), `BiobuzzPark` (park/leave paths on the BIOBUZZ field, `NoRouteException` when there is no route).
- `follow` folder (core + ftc): `IntakeBallPath` — the redesigned 20373 vision-guided pollen intake planner (detections → estimated ball waypoints; corrected 3.1 area scale, explicit `pitchDownDegrees`, lens offset, longest-sequence fallback, 9 in field clamp) with `IntakeBallPedroPath` (through/adaptive Bézier Pedro builder); `TargetRoutePlanner` — known targets sequenced with park legs (greedy nearest-neighbour, either park algorithm, unreachable targets reported) with `TargetRoutePedroPath`; `WeaverRoutePlanner` — slim reimplementation of Marrow's Weaver algorithm on JTS (brute-force ordering to 7 targets, else greedy + 2-opt, intake capture points, visibility-graph avoidance) with `WeaverRoutePedroPath`. The full Weaver port landed earlier the same day and was removed by Shlok (`93e093a`); these two lean planners replace it. See `core/.../follow/README.md` for the comparison, the v1-vs-redesign note, and the calibration TODOs.
- Gradle aligned to the proven versions (Gradle 8.9, AGP 8.7.0, Kotlin 2.1.20, Java 1.8), JitPack publishing for `core` and `ftc`, JUnit 5 unit tests for both modules.
