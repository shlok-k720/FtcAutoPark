# Following targets: IntakeBallPath vs the two lean planners

Three ways to drive through targets, in the same `follow` folder, for
different jobs. `IntakeBallPath` plans from what the camera sees right
now; the two lean planners plan from targets whose field positions are
already known.

The lean planners replace the Weaver port Shlok removed on Dec 5 (43
files, `93e093a`): a full port of Marrow's Weaver was too much framework
for this library. The replacement is two small implementations, one or
two as the job needs — they are drastically different, so there are two:

- `TargetRoutePlanner` — a single implementation parameterized by the
  park algorithm, so it works with both A* and Dijkstra (that is the
  "single/double"): order the targets, route each leg with a park
  algorithm, concatenate the legs.
- `WeaverRoutePlanner` — a slim reimplementation of Weaver's algorithm
  on JTS ("modify Weaver slightly"): order the targets, shift each to an
  intake capture point, join them with one smooth Bézier chain, reroute
  the chain around obstacles with a visibility graph.

## The three planners at a glance

| | IntakeBallPath (redesigned) | TargetRoutePlanner | WeaverRoutePlanner (slim Weaver) |
|---|---|---|---|
| **Inputs** | Live camera detections (`BallDetection`: confidence, area, tx, ty, optional label) + robot field pose + `CameraMount` + `Tunables` | Known target positions (`Waypoint`s) + start + `Obstacle`s + a `ParkAlgorithm` for the legs | Known target positions (`Waypoint`s) + start + `Obstacle`s + a small `Config` (clearance, intake width, ordering weights) |
| **Core output** | `PathResult`: ordered waypoints (robot pose first, then one per ball, capture-point shifted) | `TargetRouteResult implements PathResult`: concatenated leg waypoints + unvisited targets | `WeaverRouteResult implements PathResult`: sampled waypoints + Bézier control points + visited / unvisited targets |
| **FTC output** | `IntakeBallPedroPath.toPedroPath(result)` — one Pedro `Path` | `TargetRoutePedroPath.toPedroPath(result)` — delegates to `ParkPaths` | `WeaverRoutePedroPath.toPedroPath(result)` — control points to `AtomicPath`/`CompoundPath` |
| **Sequencing** | Score-based DP over estimated balls (quality − turn − gap), longest achievable sequence as fallback | Greedy nearest-neighbour from the current position (documented as greedy, not optimal) | Brute-force cheapest permutation for 7 or fewer targets, otherwise greedy nearest + 2-opt; cost is distance + `turnCostWeight` × turn angle |
| **Obstacles** | None — only the 9 in field clamp | The park algorithms' own inflation (JTS union + buffer, mitre joins) | Visibility graph around JTS-buffered obstacles, with a shortest-path (A*) search — genuinely different routing from the park algorithms' grid / lattice search |
| **Heading** | Tangent throughout (drive facing the direction of travel) | From the legs, as the park algorithms emit them | Tangent throughout; each target is approached heading along the travel direction |
| **Intake** | `intakeOffsetInches` (default 0.0, unmeasured): aim the intake mouth, not the robot centre, at each ball | None — legs go dead-on to each target | `intakeWidthIn` (default 0.0): each non-last target is approached to a capture point up to half the intake width off the travel line, so the ball lands centred in front of the intake; the last target is dead-on |
| **Path shape** | Smooth Bézier through the balls | Straight line legs, joined at the targets | One smooth Bézier chain through the capture points |
| **Test status** | 16 core unit tests + 4 ftc tests here (see below) | 6 core unit tests + 2 ftc tests | 6 core unit tests + 2 ftc tests |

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

## TargetRoutePlanner — known targets in, park legs out

`TargetRoutePlanner.plan(config, start, targets, obstacles)` (or the
overload taking a `ParkAlgorithm`, defaulting to `new AStarParkAlgorithm()`)
returns a `TargetRouteResult`. One implementation, both park algorithms:
pass a `DijkstraParkAlgorithm` and the same entry point routes the same
legs through the lattice instead of the grid.

- **Sequencing.** Greedy nearest-neighbour from the current position, by
  JTS distance. Greedy, not optimal: the nearest target can sit behind a
  wall and cost a long detour. Ordering by routed leg length instead of
  straight-line distance would fix that, and is not built — the lean
  planner stays lean; use `WeaverRoutePlanner` when ordering quality
  matters.
- **Legs.** Each leg is routed by the given park algorithm
  (`calculatePathToPark`), and the waypoint lists are concatenated with
  the duplicate joint waypoint dropped. Headings come from the legs.
- **Unreachable targets.** A leg with fewer than 2 waypoints means no
  route (both park algorithms return an empty path when trapped), so the
  target is skipped and reported in `getUnvisitedTargets()` — the rest of
  the route still runs. One blocked ball never kills the whole route, and
  no target is silently dropped. A target within 0.5 in of the current
  position counts as visited with no movement.
- **Pedro path (`TargetRoutePedroPath`).** Delegates to
  `ParkPaths.toPedroPath` — the route is line-leg waypoints, which is
  exactly what `ParkPaths` converts. No duplicated logic. Throws
  `NoRouteException` when the route has fewer than 2 waypoints.

## WeaverRoutePlanner — known targets in, one smooth curve out

`WeaverRoutePlanner.plan(config, start, targets, obstacles, new Config())`
returns a `WeaverRouteResult`. This is Weaver's algorithm (Marrow,
https://github.com/Skeleton-Army/Marrow, MIT, Copyright (c) 2025 Skeleton
Army), reimplemented lean on JTS — the code is rewritten, not ported, and
the file header carries the attribution.

- **Sequencing.** Brute-force cheapest permutation for 7 or fewer targets,
  otherwise greedy nearest + 2-opt improvement (8 passes, accept a
  reversal only if it lowers the cost). Cost is distance plus
  `turnCostWeight` (default 10.0) times the turn angle, so a route that
  keeps going straight beats one that turns a lot.
- **Intake capture.** Each non-last target is shifted to its capture
  point: the point nearest the target where the target lands on the intake
  line — along the travel direction, within half the intake width
  sideways — clamped to `intakeWidthIn / 2`. If the shifted point is
  blocked, the raw target is used. The last target is always dead-on.
  With `intakeWidthIn = 0` every target is dead-on.
- **Curve.** One smooth Bézier chain through the capture points: a Hermite
  chain with handles one third of each span, sharing each keypoint's
  heading, so it is C1-continuous by construction. No separate smoothing
  pass — re-fitting an already-continuous chain added nothing.
- **Obstacles.** A visibility graph, not the park algorithms' search:
  boundary samples around each JTS-buffered obstacle (a fan of samples
  around each rectangle corner, 24 radial samples for dense rings like a
  buffered circle), connected by line-of-sight edges, searched with A*.
  Clearance is the footprint radius in the direction of the obstacle
  (halfWidth·|cos| + halfHeight·|sin|) plus clearance plus padding, and
  the padding inflates by 0.5 in for up to 10 attempts. Endpoints inside
  an obstacle's clearance are forgiven against that obstacle (endpoint
  relief). The keypoints stay fixed while the chain is rerouted.
- **Blocked targets.** A target is blocked when the robot's footprint at
  it, grown by the clearance, intersects an obstacle; it is reported in
  `getUnvisitedTargets()` and the rest still run, same as
  `TargetRoutePlanner`.
- **What was dropped from Weaver:** the Point/Zone hierarchy (JTS
  `Coordinate`/`Geometry` instead — the library's `Obstacle` already wraps
  a JTS geometry), HeadingPolicy, TurnaroundPath, sweep grouping, the
  builder facade, and PathConfig's many knobs (one nested `Config` with
  four fields). Targets are always approached heading along the travel
  direction; ~180° reversals may hook, a documented known limit shared
  with the redesign's adaptive builder.
- **Pedro path (`WeaverRoutePedroPath`).** Translates the planner's cubic
  chain directly — each cubic becomes an `AtomicPath` around a
  `BezierCurve` with tangent heading, joined into a `CompoundPath` —
  derived from Marrow's `PedroPathingConverter`. It does NOT rebuild
  curves from waypoints the way `IntakeBallPedroPath` does: the planner
  already computed the curves, so the converter translates them.
  Throws `NoRouteException` when the result has no cubic chain.

## The intake offset is shared

The redesign's `intakeOffsetInches` was borrowed from Weaver: aim the mouth,
not the centre, at each ball. Weaver expresses it as the intake width
(`PathConfig.intakeWidth`, checked by `isCapturedByIntake`); IntakeBallPath
expresses it as a forward shift of each ball waypoint
(`Tunables.intakeOffsetInches`); `WeaverRoutePlanner` expresses it as the
capture-point shift (`Config.intakeWidthIn`). All default to
centre-on-target (0.0) and all are unmeasured until the robot is calibrated.
`TargetRoutePlanner` has no standoff — its legs go dead-on.

## When to use which

- **IntakeBallPath** — balls you see right now with a camera, at unknown
  positions. The estimator + sequencer is the point. Single-frame detections,
  no persistence or replanning: call it again on fresh detections when the
  scene changes.
- **TargetRoutePlanner** — targets you already know, when the route is
  simple and you want the same park routing the autos use, in the smallest
  possible code. One implementation, either park algorithm. Greedy ordering
  is the price of staying lean.
- **WeaverRoutePlanner** — targets you already know, when ordering quality,
  a smooth curve, or obstacle avoidance around the hives matters. The
  route generator is the point, and the intake standoff is built in.
- **Together** — the hybrid the Dec 4 notes sketch: either lean planner
  for the known route to a standoff near the balls, IntakeBallPath for the
  final camera chase (the last ~24 in), where the camera is more accurate
  than the map.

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

- **IntakeBallPath:** the redesign's 18 unit tests are adapted here as 16
  core unit tests + 4 ftc tests for the Pedro path builder. The Limelight
  `DetectorResult` adapter test was dropped (it needs FTC SDK + org.json);
  the 3 RobotTestRig sim tests were not portable and were not carried over.
  The sim test in the worktree proves the robot is driven over the balls
  (closest approach < 2 in each); it does **not** prove a ball would be
  collected — nothing here deploys the ramp, runs the roller, or confirms a
  collection. Arrival is not intake.
- **TargetRoutePlanner:** 6 core unit tests + 2 ftc tests. The ordering test
  pins greedy nearest-first; the hive test pins skip-and-report.
- **WeaverRoutePlanner:** 6 core unit tests + 2 ftc tests. The ordering test
  pins a case where 2-opt beats greedy (316.8 → 264.7, the exhaustive
  optimum); the avoidance test pins a detour around the west hive that
  never enters it.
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
