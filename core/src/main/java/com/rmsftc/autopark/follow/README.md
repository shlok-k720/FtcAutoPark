# Following targets: one interface, two planners, one camera chase

Three ways to drive through targets, in the same `follow` folder, for
different jobs. `IntakeBallPath` plans from what the camera sees right
now; the two lean planners plan from targets whose field positions are
already known. All three speak the same result shape, and the two lean
planners share one interface.

The lean planners replace the Weaver port Shlok removed on Dec 5 (43
files, `93e093a`): a full port of Marrow's Weaver was too much framework
for this library. The replacement is two small implementations, one or
two as the job needs — they are drastically different, so there are two.

## The interface: `FollowAlgorithm`

```java
@FunctionalInterface
public interface FollowAlgorithm {
    FollowResult follow(RobotConfig config, Waypoint start,
                        List<Waypoint> targets, Obstacle[] obstacles);
}
```

The method is called `follow`, not `plan`: the old static planners were
named `plan`, but the job here is following targets — the interface and
the folder are both called "follow", and `algorithm.follow(...)` reads
as the question it answers. The implementation does the planning;
driving the returned route is still the caller's Follower's job.

The contract, in the interface javadoc — every implementation must
hold it:

- The route goes through every reachable target, in visit order, and
  never through an obstacle.
- A target no route can reach is reported in
  `FollowResult.getUnvisitedTargets()`, never silently dropped and never
  fatal to the rest of the route.
- The result is never null; an empty route is a `FollowResult` with an
  empty path.

One result type, `FollowResult` (`getPath()` + `getVisitedTargets()` +
`getUnvisitedTargets()` + `getControlPoints()`), replaces the two old
result types (`TargetRouteResult`, `WeaverRouteResult`). The control
points are the cubic chain for the smooth planner and an empty list for
the leg sequencer. One ftc converter, `FollowPedroPath.toPath(result)`,
replaces the two old converters: control points present → the Bézier
chain (the Weaver approach); absent → the `ParkPaths` line path.

```java
FollowAlgorithm algorithm = new TargetRoutePlanner();          // legs, either park algorithm
FollowAlgorithm algorithm = new WeaverRoutePlanner();           // one smooth curve
FollowAlgorithm algorithm = new WeaverRoutePlanner(4.0, 12.0); // clearance, intake width
FollowResult result = algorithm.follow(config, start, targets, BiobuzzField.allObstacles(true));
Path path = FollowPedroPath.toPath(result); // throws NoRouteException when there is nothing to follow
```

## Obstacles: hive + midline (in auto); the perimeter is a clamp

The midline is just another `Obstacle` — no new bounds type, no
interface change. The perimeter is not an obstacle at all: it is a
bounds, enforced by a clamp (below). One call, correct by default:

```java
BiobuzzField.allObstacles(true)  // autonomous: hives + flowers + midline
BiobuzzField.allObstacles(false) // teleop: hives + flowers (no midline — the robot may cross)
```

- **The field is 141.5x141.5 in**, not 144. `BiobuzzField.perimeter()`
  is (0, 0, 141.5, 141.5); the flowers sit flush against the walls, so
  the north and east flowers moved with the boundary (far edge 141.5,
  near edge 136.6 — the 4.9 in depth from the team's
  `FieldCoordinates` is unchanged); west and south flowers are
  unchanged. The hives are centred on the field centre (70.75 ± 24 in:
  west 43.75–49.75, east 91.75–97.75, y 50–94), per Shlok — in the 144
  frame the wall-based and centre-based rules agreed, in the 141.5
  frame they diverge by 1.25 in and the centre rule wins.
- **The midline is vertical, x = 70.75.** Verified from the 20373
  codebase: the red hive goals sit west (x 60) and the blue ones east
  (x 84), the red loading zone is west (x 0–12) and the blue one east
  (x 132–144), and a `PathPoses` comment says the under-hive corridor
  "stays west of the x=72 midpoint" — the alliances split west/east,
  so the midline is the vertical line through the field centre.
  `BiobuzzField.midline()` is a 1 in wide rect centred on 70.75,
  running the full height of the field. It is still a plain obstacle,
  so the planners inflate it like any other — a dead band of roughly
  ±14 in around x = 70.75 in auto. Open question whether the midline
  should become a bounds like the walls (a clamp to the start's side
  instead of an inflated obstacle).
- **The perimeter is a bounds, not an obstacle.** There is no wall
  obstacle: the planners inflate every obstacle by the robot's
  half-diagonal plus clearance, which is right for a hive base but
  wrong for a wall — a wall obstacle used to block every start and
  target within ~14 in of the boundary, including the team's own
  poses. Instead both planners clamp the finished route into
  [margin, 141.5 − margin] (`FieldClamp`, one shared helper),
  margin = half the robot's largest side (9.0 in for the default
  18x18 config — the same 9 in as `IntakeBallPath`'s clamp) — as
  close as the robot's centre can physically get to a wall. A target
  within the margin is visited at its clamped point. Why a clamp is
  enough: the field is convex, so any straight segment between two
  in-field points stays in-field — the visibility graph and the park
  legs cannot exit the field on their own; the clamp only corrects
  waypoints that are themselves outside the field or closer than
  half-width to a wall (the park grid still assumes 144, so a leg can
  stray up to 2.5 in outside the real boundary). For the smooth
  planner the control points are clamped too: a Bézier curve is a
  convex combination of its control points, so a chain whose control
  points are all inside the box stays inside it.
- **The park grid still assumes 144.** `AStarParkAlgorithm` (6 in grid,
  24 cells per side) and `DijkstraParkAlgorithm` (lattice 18/72/126)
  were not changed in this refactor — that is a separate fix to their
  tested grid code. Until it lands, a park leg can plan up to 2.5 in
  outside the real 141.5 boundary; the follow planners' field clamp
  corrects that.

## Why `Tunables` stays and `Config` is gone

Shlok asked why there are so many `private static final ___` and
subclasses, especially `Tunables` and `Config`. The two are different
kinds of thing:

- **`IntakeBallPath.Tunables` stays.** It is the camera-calibration
  surface: 19 numbers (area scale, gates, score weights, curve params,
  intake offset, field margin) that MUST be tuned on the robot — the
  area scale and the mount are placeholders until measured (see the
  calibration TODOs). Twenty calibration numbers cannot be method
  parameters, and hiding them behind a constructor would pretend they
  are set once and forgotten. Every field is used (16 in core, 3 only
  in the ftc curve gate), so nothing was removed.
- **`WeaverRoutePlanner.Config` is gone.** Its four fields were two
  different kinds of thing: `clearanceIn` and `intakeWidthIn` are real
  caller choices, now the two constructor arguments
  (`new WeaverRoutePlanner()` = clearance 4.0, intake width 0.0);
  `turnCostWeight` (10.0) and `bruteForceOrderLimit` (7) are algorithm
  internals, now fixed private constants with a comment saying they are
  tuned internals, not user knobs.
- **The constants collapsed 17 → 7.** The 10 single-use sampling
  densities and iteration caps (segment checks, smooth samples,
  samples per cubic, corner samples, 2-opt passes and cap, inflate
  attempts, dense-ring vertices, tangent baseline, already-there
  distance) are inlined where they are used, literal plus a short
  comment where the number needs explaining. The 7 that remain are
  used in more than one place or carry meaning: `FACTORY` (the shared
  JTS factory), `MAX_BRUTE_FORCE_ORDER_LIMIT` (7) and
  `TURN_COST_WEIGHT` (10.0) (the ordering design decisions),
  `RADIAL_SAMPLES` (24), `GRADIENT_EPS` (1e-3), `SEED_PAD` (0.75),
  `EPSILON` (1e-9). The nested `EndpointRelief` class is gone too —
  the relief is now a plain `double[]` of margin caps.
- **`CameraMount` stays** — a real input value type (lens height,
  pitch, lens offset). `DetectionCandidate` (package-private) stays.

## The three planners at a glance

| | IntakeBallPath (redesigned) | TargetRoutePlanner | WeaverRoutePlanner (slim Weaver) |
|---|---|---|---|
| **Inputs** | Live camera detections (`BallDetection`: confidence, area, tx, ty, optional label) + robot field pose + `CameraMount` + `Tunables` (+ optional `Obstacle[]`) | Known target positions (`Waypoint`s) + start + `Obstacle`s + a `ParkAlgorithm` for the legs (constructor, default A*) | Known target positions (`Waypoint`s) + start + `Obstacle`s + clearance / intake width (constructor, defaults 4.0 / 0.0) |
| **Core output** | `PathResult`: ordered waypoints (robot pose first, then one per ball, capture-point shifted) | `FollowResult implements PathResult`: concatenated leg waypoints + visited / unvisited targets, no control points | `FollowResult implements PathResult`: sampled waypoints + Bézier control points + visited / unvisited targets |
| **FTC output** | `IntakeBallPedroPath.toPedroPath(result)` — one Pedro `Path` | `FollowPedroPath.toPath(result)` — delegates to `ParkPaths` | `FollowPedroPath.toPath(result)` — control points to `AtomicPath`/`CompoundPath` |
| **Sequencing** | Score-based DP over estimated balls (quality − turn − gap), longest achievable sequence as fallback | Greedy nearest-neighbour from the current position (documented as greedy, not optimal) | Brute-force cheapest permutation for 7 or fewer targets, otherwise greedy nearest + 2-opt; cost is distance + turn weight (10.0) × turn angle |
| **Obstacles** | The `Obstacle[]` overload drops balls estimated inside a grown obstacle (1.0 in margin) or across one from the robot; plus the 9 in field clamp | The park algorithms' own inflation (JTS union + buffer, mitre joins); legs that cannot be routed are skipped and reported; the finished route is clamped into [margin, 141.5 − margin] (`FieldClamp`) | Visibility graph around JTS-buffered obstacles, with a shortest-path (A*) search — genuinely different routing from the park algorithms' grid / lattice search; legs with no route are dropped and reported, and the final chain is validated with a straight-leg fallback; control points and sampled waypoints are clamped into [margin, 141.5 − margin] (`FieldClamp`) |
| **Heading** | Tangent throughout (drive facing the direction of travel) | From the legs, as the park algorithms emit them | Tangent throughout; each target is approached heading along the travel direction |
| **Intake** | `intakeOffsetInches` (default 0.0, unmeasured): aim the intake mouth, not the robot centre, at each ball | None — legs go dead-on to each target | `intakeWidthIn` (default 0.0): each non-last target is approached to a capture point up to half the intake width off the travel line, so the ball lands centred in front of the intake; the last target is dead-on |
| **Path shape** | Smooth Bézier through the balls | Straight line legs, joined at the targets | One smooth Bézier chain through the capture points |
| **Test status** | 19 core unit tests + 4 ftc tests here (see below) | 10 core unit tests (ftc tests in `FollowPedroPathTest`) | 10 core unit tests (ftc tests in `FollowPedroPathTest`) |

## IntakeBallPath — detections in, waypoints out

`IntakeBallPath.generateIntakePath(robotPose, detections, mount, numBalls, tunables)`
returns a `PathResult` (a `SimplePathResult`; empty, never null, when no ball
is achievable). The core half does estimation + sequencing; the smooth Pedro
path is built in the ftc module by `IntakeBallPedroPath`. The overload
taking an `Obstacle[]` (existing callers are unaffected — it delegates
with no obstacles) filters detections before sequencing.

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
- **Obstacles.** With the `Obstacle[]` overload, an estimated ball is
  dropped when its position falls inside an obstacle grown by 1.0 in of
  estimation slack, or when the straight line from the robot to it
  crosses a grown obstacle — so a ball inside a hive base, or across the
  midline in autonomous, never makes the route. The margin is 1.0 in
  deliberately: any larger margin would drop legitimate balls resting
  against a wall (their centre sits only 2.4 in from the wall face: 1 in
  of wall plus the 1.4 in ball radius), while 1.0 in still catches a
  hive ball and a cross-midline ball. The straight-line check is an
  approximation: a ball hidden behind an obstacle from the current pose
  is skipped for this frame and reappears on the next frame as the
  robot moves. Pass `BiobuzzField.allObstacles(auto)`.
- **Sequencing.** A dynamic program over the candidates, in forward order:
  score = quality − turn penalty − gap penalty (gap 0.01/in). The fallback is
  the longest achievable sequence, not a single ball, so equal-forward balls
  (the garden-cluster case) can both be collected. Captures are shifted by
  `intakeOffsetInches` along the approach direction.
- **Field clamp.** Every ball waypoint is clamped 9 in inside the 141.5 in
  field, so a noisy detection cannot send the robot into a wall.
- **Pedro path (`IntakeBallPedroPath`).** Two branches, same as the redesign:
  the through interpolating Bézier for gentle geometry (ball-to-ball spacing
  gate only — max turn 70°, max spacing ratio 1.8), the adaptive-handle
  CompoundCurve for sharp or uneven geometry. Both produce one segment with
  tangent heading. `ParkPaths` is deliberately NOT reused here: its straight
  line legs cut corners past balls and kink headings; intake needs the curves.

## TargetRoutePlanner — known targets in, park legs out

`new TargetRoutePlanner().follow(config, start, targets, obstacles)`
(or `new TargetRoutePlanner(new DijkstraParkAlgorithm())` for the
lattice legs) returns a `FollowResult`. One implementation, both park
algorithms: pass a `DijkstraParkAlgorithm` and the same entry point
routes the same legs through the lattice instead of the grid. The
default constructor uses `new AStarParkAlgorithm()`.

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
- **Pedro path (`FollowPedroPath`).** With no control points the converter
  delegates to `ParkPaths.toPedroPath` — the route is line-leg waypoints,
  which is exactly what `ParkPaths` converts. No duplicated logic. Throws
  `NoRouteException` when the route has fewer than 2 waypoints.

## WeaverRoutePlanner — known targets in, one smooth curve out

`new WeaverRoutePlanner().follow(config, start, targets, obstacles)`
returns a `FollowResult`. This is Weaver's algorithm (Marrow,
https://github.com/Skeleton-Army/Marrow, MIT, Copyright (c) 2025 Skeleton
Army), reimplemented lean on JTS — the code is rewritten, not ported, and
the file header carries the attribution. `new WeaverRoutePlanner
(clearanceIn, intakeWidthIn)` overrides the 4.0 / 0.0 defaults.

- **Sequencing.** Brute-force cheapest permutation for 7 or fewer targets,
  otherwise greedy nearest + 2-opt improvement (8 passes, accept a
  reversal only if it lowers the cost). Cost is distance plus the turn
  weight (10.0, a fixed tuned internal) times the turn angle, so a route
  that keeps going straight beats one that turns a lot.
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
  relief, now plain margin-cap arrays, not a class). The keypoints stay
  fixed while the chain is rerouted.
- **Blocked targets.** A target is blocked when the robot's footprint at
  it, grown by the clearance, intersects an obstacle; it is reported in
  `getUnvisitedTargets()` and the rest still run, same as
  `TargetRoutePlanner`. A keypoint whose leg from the previous keypoint
  cannot be routed at all — no direct line, no visibility-graph detour,
  which is exactly the midline case (it spans the full height) — is
  dropped the same way, instead of the old behaviour of returning the
  original chain straight across the barrier. And the rerouted chain is validated
  before it is returned: if the fitted curve still clips an obstacle,
  the planner falls back to straight legs between the visibility-graph
  waypoints, whose every segment was verified clear.
- **What was dropped from Weaver:** the Point/Zone hierarchy (JTS
  `Coordinate`/`Geometry` instead — the library's `Obstacle` already wraps
  a JTS geometry), HeadingPolicy, TurnaroundPath, sweep grouping, the
  builder facade, and PathConfig's many knobs (the nested `Config` is
  gone — see above). Targets are always approached heading along the
  travel direction; ~180° reversals may hook, a documented known limit
  shared with the redesign's adaptive builder.
- **Pedro path (`FollowPedroPath`).** With control points present the
  converter translates the planner's cubic chain directly — each cubic
  becomes an `AtomicPath` around a `BezierCurve` with tangent heading,
  joined into a `CompoundPath` — derived from Marrow's
  `PedroPathingConverter`. It does NOT rebuild curves from waypoints the
  way `IntakeBallPedroPath` does: the planner already computed the
  curves, so the converter translates them. Throws `NoRouteException`
  when the result has no cubic chain.

## The intake offset is shared

The redesign's `intakeOffsetInches` was borrowed from Weaver: aim the mouth,
not the centre, at each ball. Weaver expresses it as the intake width
(`PathConfig.intakeWidth`, checked by `isCapturedByIntake`); IntakeBallPath
expresses it as a forward shift of each ball waypoint
(`Tunables.intakeOffsetInches`); `WeaverRoutePlanner` expresses it as the
capture-point shift (constructor `intakeWidthIn`). All default to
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
  core unit tests + 4 ftc tests for the Pedro path builder, plus 3 core
  obstacle tests (hive ball dropped, midline ball dropped in auto, wall
  ball kept). The Limelight `DetectorResult` adapter test was dropped (it
  needs FTC SDK + org.json); the 3 RobotTestRig sim tests were not portable
  and were not carried over. The sim test in the worktree proves the robot
  is driven over the balls (closest approach < 2 in each); it does **not**
  prove a ball would be collected — nothing here deploys the ramp, runs the
  roller, or confirms a collection. Arrival is not intake.
- **TargetRoutePlanner:** 10 core unit tests (6 original + midline
  blocks a cross-field route in auto, the same route is allowed in
  teleop and stays in-field, a near-wall target is visited at its
  clamped point, near-wall targets stay within the default 9 in
  margin). The ordering test pins greedy nearest-first; the hive test
  pins skip-and-report. The ftc converter tests live in
  `FollowPedroPathTest`.
- **WeaverRoutePlanner:** 10 core unit tests (6 original + midline
  blocks a cross-field route in auto, the same route is allowed in
  teleop and stays in-field, a near-wall start is tolerated via
  endpoint relief, a near-wall target is visited at its clamped point
  with waypoints and control points inside the margin). The ordering
  test pins the exhaustive optimum (264.7 — brute force for 5 targets,
  the old Config-forced 2-opt case is gone); the avoidance test pins a
  detour around the west hive that never enters it. The ftc converter
  tests live in `FollowPedroPathTest`.
- **`BiobuzzField`:** 3 core unit tests — the hives are centred on the
  field centre (70.75 ± 24 in), `allObstacles(false)` has no walls,
  `allObstacles(true)` adds the midline and still has no walls.
- **`FollowPedroPath`:** 4 ftc tests — the sequencer result becomes one
  line-leg segment, the smooth result follows the cubic chain (2 segments,
  joint at the first target), and both empty results throw
  `NoRouteException`.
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
   the adaptive builder; no per-ball slow-down/stop. (Flower keep-outs are
   covered now: pass the flowers as obstacles to the `Obstacle[]` overload
   and balls estimated inside one are dropped.)
