# Following targets: IntakeBallPath vs Weaver

Two ways to drive through targets, in the same `follow` folder, for different
jobs. `IntakeBallPath` plans from what the camera sees right now;
`Weaver` plans from targets whose field positions are already known.

## The two planners at a glance

| | IntakeBallPath (redesigned) | Weaver (ported from Marrow) |
|---|---|---|
| **Inputs** | Live camera detections (`BallDetection`: confidence, area, tx, ty, optional label) + robot field pose + `CameraMount` + `Tunables` | Known target positions (`Waypoint`s) + start + optional end + `Obstacle`s + `PathConfig` |
| **Core output** | `PathResult`: ordered waypoints (robot pose first, then one per ball, capture-point shifted) | `WeaverResult`: `PathRoute` of Bézier curves + visited / unvisited targets |
| **FTC output** | `IntakeBallPedroPath.toPedroPath(result)` — one Pedro `Path` | `WeaverPedroPath.toPath(result)` — one Pedro `Path` |
| **Sequencing** | Score-based DP over estimated balls (quality − turn − gap), longest achievable sequence as fallback | `TargetOrderer`: greedy nearest + 2-opt sweeps; exhaustive search up to the brute-force limit (7); `ordered()` / `maxTargets()`; unvisited targets reported, never silently dropped |
| **Obstacles** | None — only the 9 in field clamp | Full `ObstacleAvoider`: tangent detours around zones, endpoint relief, smoothing |
| **Heading** | Tangent throughout (drive facing the direction of travel) | Per-target `HeadingPolicy`: `FREE` (arrive from any direction) or `LOCKED` (arrive at the stored heading, with an arc `TurnaroundPath` when the heading demands it) |
| **Intake** | `intakeOffsetInches` (default 0.0, unmeasured): aim the intake mouth, not the robot centre, at each ball | `PathConfig.intakeWidth` (0 = stop with the centre on each target): the generator checks the intake swath covers each target (`isCapturedByIntake`) |
| **Test status** | 16 core unit tests + 4 ftc tests here (see below) | 21 Weaver test files + 4 zone test files = 25 files, 243 tests, all passing here |

## IntakeBallPath — detections in, waypoints out

`IntakeBallPath.generateIntakePath(robotPose, detections, mount, numBalls, tunables)`
returns a `PathResult` (a `SimplePathResult`; empty, never null, when no ball
is achievable). The core half does estimation + sequencing; the smooth Pedro
path is built in the ftc module by `IntakeBallPedroPath`.

- **Estimation.** Each detection is projected into the field: forward distance
  from ty first (trig against the lens height and the explicit
  `pitchDownDegrees`, positive = tilted down), falling back to the area
  estimator (`areaDistanceScale / sqrt(area)`, scale 3.1), and lateral offset
  from tx (`lateral = -forward * tan(tx)` — tx > 0 is the camera's right,
  Pedro positive lateral is left). The lens forward/lateral offset is applied
  in the robot frame before the field transform. Detections are filtered by
  confidence, area, forward/lateral bounds, label (optional `acceptLabels`),
  and NaN rejection, then deduped (2.5 in merge, best quality wins) and
  sorted by forward distance.
- **Sequencing.** A dynamic program over the candidates, in forward order:
  score = quality − turn penalty − gap penalty (gap 0.01/in). The fallback is
  the longest achievable sequence, not a single ball, so equal-forward balls
  (the garden-cluster case) can both be collected. Captures are shifted by
  `intakeOffsetInches` along the approach direction.
- **Field clamp.** Every ball waypoint is clamped 9 in inside the 144 in
  field, so a noisy detection cannot send the robot into a wall. No flower
  keep-outs (known limit).
- **Pedro path (`IntakeBallPedroPath`).** Two branches, same as the redesign:
  the through interpolating Bézier for gentle geometry (ball-to-ball spacing
  gate only — max turn 70°, max spacing ratio 1.8), the adaptive-handle
  CompoundCurve for sharp or uneven geometry. Both produce one segment with
  tangent heading. `ParkPaths` is deliberately NOT reused here: its straight
  line legs cut corners past balls and kink headings; intake needs the curves.

## Weaver — known targets in, a route out

`Weaver.builder().start(...).targets(...).end(...).obstacles(...).generate()`
returns a `WeaverResult` (renamed from Marrow's `PathResult`, which clashes
with the library's `PathResult`). The route is a `PathRoute` of `PathCurve`
Bézier segments; `WeaverPedroPath.toPath(result)` converts it to a Pedro
`Path` (via `AtomicPath`/`CompoundPath`).

- **Sequencing.** `TargetOrderer` orders by repeatedly taking the nearest
  target, then runs 2-opt sweeps; for small sets (up to the brute-force limit,
  7) it searches every reachable order and keeps the longest, then cheapest.
  `ordered()` keeps the caller's target order; `maxTargets(n)` visits at most
  n and reports the rest as unvisited (`getUnvisitedTargets()`). A
  `ReachabilityCheck` callback decides whether two targets are directly
  reachable (obstacle-aware).
- **Obstacles.** `ObstacleAvoider.avoid` reroutes the Bézier route around
  zones with tangent detours and endpoint relief, then smooths it. Zones are
  Marrow's `Point`/`Zone` types, kept as package-private internals: the
  geometry needs them (NaN-heading convention, signed distance-to-boundary,
  footprint-vs-zone distance, corner sampling) and they have no equivalent in
  `Waypoint`/`Obstacle`. The public boundary uses library types: `Waypoint`
  for points (NaN heading = no heading) and `Obstacle` for zones, converted
  by the new `ObstacleZones` (JTS Polygon → `PolygonZone`,
  MultiPolygon/GeometryCollection → `CompositeZone`, a JTS buffer disc →
  `CircleZone` via a strict detector; no-area geometries and polygons with
  holes are rejected, not silently dropped). Caller identity is preserved:
  `getVisitedTargets()` returns the caller's original `Waypoint` objects.
- **Heading.** `FREE` targets are reached from any direction; `LOCKED`
  targets must be reached at their stored heading, and Weaver inserts an arc
  `TurnaroundPath` when the heading demands a reversal. `PathConfig` carries
  `intakeWidth`, robot size, clearance, `excludeBlockedTargets`, smoothing,
  and turn-cost weight.
- **Provenance.** Every ported file carries a header noting it is ported from
  Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army) and
  what changed. Marrow has no `RectangleZone` (the empty pre-fetched file was
  a 404 body); `CompositeZone` was missing from the pre-fetched set and was
  fetched from Marrow directly.

## The intake offset is shared

The redesign's `intakeOffsetInches` was borrowed from Weaver: aim the mouth,
not the centre, at each ball. Weaver expresses it as the intake width
(`PathConfig.intakeWidth`, checked by `isCapturedByIntake`); IntakeBallPath
expresses it as a forward shift of each ball waypoint
(`Tunables.intakeOffsetInches`). Both default to centre-on-target (0.0) and
both are unmeasured until the robot is calibrated.

## When to use which

- **IntakeBallPath** — balls you see right now with a camera, at unknown
  positions. The estimator + sequencer is the point. Single-frame detections,
  no persistence or replanning: call it again on fresh detections when the
  scene changes.
- **Weaver** — targets you already know (scouted or fixed field positions),
  especially when obstacles, locked headings, or a visit budget (`maxTargets`,
  unvisited accounting) matter. The route generator is the point.
- **Together** — the hybrid the Dec 4 notes sketch: Weaver for the known
  route to a standoff near the balls, IntakeBallPath for the final camera
  chase (the last ~24 in), where the camera is more accurate than the map.

## v1 vs the redesign (why the port is the redesign, not v1)

v1 (`library/IntakeBallPath` on `origin/old`) was never run anywhere, and its
estimator, frame transform, and sequencer were all wrong in compounding ways
(Dec 4 analysis). What changed, each verified, not assumed:

- **Frame.** v1's `InvertedFTCCoordinates` round-trip does NOT round-trip: a
  ball 20 in ahead of a robot at (40, 10) lands at (100, 114) — the
  field-mirrored point, ~85 in away. The redesign works directly in the Pedro
  frame, `lateral = -forward * tan(tx)`, pinned by a physical test.
- **Area scale.** v1's `18.0 / sqrt(area)` is ~6x too large for a 2.8 in ball
  (correct constant ≈ 3.1 from the ball diameter and a ~60x45° FOV). With
  18.0 a ball 12 in away reads as 70 in (rejected) and a ball 6 in away reads
  as 36 in (the robot drives ~30 in past it). v1's test pins the wrong scale
  (`18.0 / Math.sqrt(0.40)`, `AREA_DISTANCE_SCALE / Math.sqrt(0.25)`), so it
  passes while the robot behaviour is wrong.
- **Pitch sign.** v1's trig only worked if the mount angle was signed
  negative-down, which nothing documented — entering "20° down" as +20
  silently dropped every ball. The redesign takes an explicit
  `pitchDownDegrees` (positive = tilted down).
- **Lens offset** (new): the lens position on the robot is applied in the
  robot frame before the field transform.
- **Sequencer.** Fallback is now the longest achievable sequence (v1 fell
  back to a single ball); equal-forward balls can both be collected;
  gap penalty 0.04 → 0.01/in.
- **Curve gate** now measures ball-to-ball spacing only (v1's gate included
  the long robot→first-ball leg, so the smooth branch almost never ran).
- **Field clamp** (9 in margin), **label filter**, **NaN rejection** (all new).
  Dead pass-1 sort and the empty-path no-arg overload deleted.
- **Pedro API.** v1 used the Pedro 2.x API (`com.pedropathing.geometry.Pose`,
  `PathBuilder`, `PathChain`), which does not exist in Pedro 3.0.2. The
  redesign targets the Pedro 3.x `Path` API.

## Test status, honestly

- **Weaver:** 25 test files ported (21 Weaver + 4 zone), 243 tests, all
  passing in this repo's harness. Two tests changed shape, not behaviour: the
  `CompositeZone` cases in `ObstacleAvoiderTest` and
  `ObstacleAvoiderEndpointReliefTest` pass the same union as two `Obstacle`s
  (the avoider flattens composites identically).
- **IntakeBallPath:** the redesign's 18 unit tests are adapted here as 16
  core unit tests + 4 ftc tests for the Pedro path builder. The Limelight
  `DetectorResult` adapter test was dropped (it needs FTC SDK + org.json);
  the 3 RobotTestRig sim tests were not portable and were not carried over.
  The sim test in the worktree proves the robot is driven over the balls
  (closest approach < 2 in each); it does **not** prove a ball would be
  collected — nothing here deploys the ramp, runs the roller, or confirms a
  collection. Arrival is not intake.
- **What neither proves:** the camera mount (6 in up, pitched down 35°,
  centred) and the area scale (3.1) are placeholders, not measurements.

## Calibration TODOs (carried from the Dec 4 notes — do these before trusting either on the robot)

1. Measure the real intake-base mount: lens height, pitch-down, and lens
   forward/lateral offset from the robot centre. Update the mounts in the
   tests (all three worktree test files carry the same placeholder).
2. Calibrate the area scale from measured (area, distance) pairs for the real
   camera + detector; the 3.1 default is derived from an assumed ~60x45° FOV.
3. Measure centre-to-ramp-leading-edge and set `intakeOffsetInches`
   (currently 0.0 = centre over ball).
4. Run Sim #8 in ftcsim on the Mac and watch the 3D view; then a real-robot
   run with the intake running, checking each ball is actually collected (not
   just driven over).
5. Known limits to address after that: the trig estimator is ill-conditioned
   at a low mount (±1° ty error swings a 24 in estimate by ±30% when the lens
   is ~1.6 in above the ball centre) — calibrate the area estimator for
   close-in work and fuse rather than hard-switch; single-frame detections
   with no persistence/freshness/replanning; ~180° reversals degenerate in
   the adaptive builder; no flower keep-outs; no per-ball slow-down/stop.
