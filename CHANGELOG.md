# Changelog

## [Unreleased]

## [0.1.0] — 2026-12-05

Initial implementation (core module only; the ftc module is a Gradle stub).

- `AStarParkAlgorithm`: A* park algorithm ported from the 20373 codebase's `AStarPathfinder` (6 in cell grid, octile heuristic, line-of-sight verified legs, string-pulling smoothing).
- `DijkstraParkAlgorithm`: Dijkstra park algorithm ported from the 20373 codebase's old `DijkstraPathfinder` (visibility graph over start, goal, and the 18/72/126 lattice).
- `LeaveZoneAlgorithm`: leave algorithm ported from the 20373 codebase's `LeaveZone`, with the field and wall buffer as a `FieldPerimeter` parameter instead of hardcoded constants.
- `Obstacle` wraps a JTS `Geometry` (rect / circle / polygon factories); `BiobuzzField` is the BIOBUZZ preset (two hive bases, four flowers, 144x144 field, 3 in wall margin).
- Gradle aligned to the proven versions (Gradle 8.9, AGP 8.7.0, Kotlin 2.1.20, Java 1.8), JitPack publishing for `core`, JUnit 5 core tests.
