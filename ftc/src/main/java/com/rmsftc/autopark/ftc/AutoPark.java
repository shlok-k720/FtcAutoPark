package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.algorithms.AStarParkAlgorithm;
import com.rmsftc.autopark.algorithms.ParkAlgorithm;
import com.rmsftc.autopark.follow.FollowAlgorithm;
import com.rmsftc.autopark.follow.FollowResult;
import com.rmsftc.autopark.follow.IntakeBallPath;
import com.rmsftc.autopark.follow.TargetRoutePlanner;
import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;
import com.rmsftc.autopark.leave.algorithms.LeaveAlgorithm;
import com.rmsftc.autopark.leave.algorithms.LeaveZoneAlgorithm;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.ParkZone;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.Collections;
import java.util.List;
import java.util.function.Supplier;

/**
 * Path-only facade over the FtcAutoPark planners: it builds Pedro
 * {@link Path}s, it never drives them.
 *
 * <p>Poses in, paths out: every public pose here is a Pedro
 * {@link Pose} — the core's {@link Waypoint} never crosses this
 * class's public surface. The localizer supplies Poses, every method
 * takes Poses (or lists of them), and every pose returned is a Pose.
 * Conversion happens at the boundary, in this class only, through
 * {@link PoseConversions} (headings are radians on both sides, so it
 * is a straight copy). The core stays Pedro-free: its algorithms, its
 * {@link ParkZone}, and its result types all work in Waypoints.
 *
 * <p>Every method returns a single Pedro path (one segment, tangent
 * heading, via {@link ParkPaths} / {@link FollowPedroPath} /
 * {@link IntakeBallPedroPath}) for the caller's own Follower to follow
 * with {@code follower.follow(path)} — the team's park completion check
 * is {@code atParametricEnd()}. There is no {@code follow()},
 * {@code update()}, {@code isFinished()} or {@code stop()} here, and no
 * Follower import: the library cannot build your Follower (it needs your
 * localizer, drivetrain and algorithm), and the earlier
 * {@code ParkFollower} wrapper was deleted on purpose. If following ever
 * belongs in the library, it belongs behind a minimal follower interface,
 * not by taking Pedro's Follower type — the 20373 follower is a vendored
 * copy, not upstream's class.
 *
 * <p>Methods with no explicit start read the current pose once from the
 * {@code localizer} supplied at construction. The pose results are
 * exposed too ({@link #parkPoses}, {@link #leavePoses},
 * {@link #routeResult}) so a caller can inspect a route before
 * converting it to a path.
 *
 * <p>Unvisited targets are never silently dropped: a route call records
 * its {@link FollowResult} and {@link #getLastUnvisitedTargets()} /
 * {@link #getLastVisitedTargets()} expose it afterwards, even when the
 * conversion itself throws {@link NoRouteException} because the route
 * came out empty.
 *
 * <p>Zone targeting — {@code innerVal} is back, as
 * {@link #parkPathToZone(ParkZone, double)}: it ports the 20373
 * {@code Field.generatePathToLoadingZoneShortest} through core
 * {@link ParkZone#parkTarget}. The target is the closest boundary
 * point plus the inward direction (toward the zone centroid) times
 * ({@code innerVal} + body extent), capped at the centroid and
 * wall-clamped to the 141.5 in field, end heading 0. The target is
 * an exact port, but the route to it is this library's own planner,
 * not 20373's clearance-checked transit path, so the two do not
 * produce identical paths. The 20373 call
 * site ({@code Robot.moveToParkZone}) uses {@code innerVal = 3}
 * ("TODO TUNE INNER VAL", was 8) — 3 in is the starting value here
 * too. Already in the zone, there is no path: the core throws and
 * this class rethrows it as {@link NoRouteException} ("Robot already
 * overlaps the loading zone; no park path is required").
 *
 * <p>One seam remains, inside a core result type rather than in this
 * class's own signatures: {@link #routeResult} and
 * {@link #getLastRoute()} return the core {@link FollowResult}, whose
 * visited/unvisited lists are Waypoints — the {@code getLast*}
 * accessors below re-expose them as Poses. {@code FollowPedroPath}
 * takes that result type on purpose (a plain pose list is
 * {@code ParkPaths.toPedroPath}; the cubic chain only exists inside a
 * {@code FollowResult}), and the rest of the ftc converters —
 * {@code BiobuzzPark}, {@code ParkPaths}, {@code IntakeBallPedroPath} —
 * are Pose-clean now.
 *
 * <p>Dropped / renamed in this pass. {@code
 * generatePathToPark(double innerVal)} stays dropped — superseded by
 * {@link #parkPathToZone(ParkZone, double)}, which carries the zone
 * the bare double never had. The Waypoint surface is gone with it:
 * {@code parkWaypoints} is now {@link #parkPoses} (returns a pose
 * list, not a core {@link PathResult}), {@code leaveWaypoints} is now
 * {@link #leavePoses}, {@code routeWaypoints} is now
 * {@link #routeResult}, and {@code intakePath} takes a pose list
 * instead of a core {@link PathResult} (a core result converts via
 * {@code PoseConversions.toPedro(result.getPath())}, or use
 * {@code IntakeBallPedroPath} directly).
 */
public class AutoPark {
    public final ParkAlgorithm parkAlgorithm;
    public final LeaveAlgorithm leaveAlgorithm;
    public final FollowAlgorithm followAlgorithm;
    public FieldPerimeter fieldPerimeter;
    public Obstacle[] obstacles;
    public RobotConfig robotConfig;
    public Supplier<Pose> localizer;

    private FollowResult lastRoute;

    public AutoPark(Supplier<Pose> localizer, ParkAlgorithm parkAlgorithm, LeaveAlgorithm leaveAlgorithm, FollowAlgorithm followAlgorithm, FieldPerimeter fieldPerimeter, Obstacle[] obstacles, RobotConfig robotConfig) {
        if (localizer == null) {
            throw new NullPointerException("localizer");
        }
        if (parkAlgorithm == null) {
            throw new NullPointerException("parkAlgorithm");
        }
        if (leaveAlgorithm == null) {
            throw new NullPointerException("leaveAlgorithm");
        }
        if (followAlgorithm == null) {
            throw new NullPointerException("followAlgorithm");
        }
        if (fieldPerimeter == null) {
            throw new NullPointerException("fieldPerimeter");
        }
        if (robotConfig == null) {
            throw new NullPointerException("robotConfig");
        }
        this.localizer = localizer;
        this.parkAlgorithm = parkAlgorithm;
        this.leaveAlgorithm = leaveAlgorithm;
        this.followAlgorithm = followAlgorithm;
        this.fieldPerimeter = fieldPerimeter;
        this.obstacles = obstacles == null ? new Obstacle[0] : obstacles;
        this.robotConfig = robotConfig;
    }

    /**
     * BIOBUZZ preset: A* park, LeaveZone leave, TargetRoutePlanner follow,
     * on the 141.5x141.5 field with its 3 in perimeter and hive/flower
     * obstacles. The follow route does not include the alliance midline —
     * pass {@link BiobuzzField#allObstacles(boolean)} via the full
     * constructor if the route must stay on one side in autonomous.
     */
    public static AutoPark biobuzz(Supplier<Pose> localizer, RobotConfig robotConfig) {
        return new AutoPark(localizer,
                new AStarParkAlgorithm(),
                new LeaveZoneAlgorithm(),
                new TargetRoutePlanner(),
                BiobuzzField.perimeter(),
                BiobuzzField.obstacles(),
                robotConfig);
    }

    // -- Park ----------------------------------------------------------------

    /** Park path from the current pose to {@code end} (A* by default). */
    public Path parkPath(Pose end) {
        return parkPath(localizer.get(), end, parkAlgorithm);
    }

    /** Park path from the current pose to {@code end} with the given algorithm. */
    public Path parkPath(Pose end, ParkAlgorithm algorithm) {
        return parkPath(localizer.get(), end, algorithm);
    }

    /** Park path from {@code start} to {@code end} (A* by default). */
    public Path parkPath(Pose start, Pose end) {
        return parkPath(start, end, parkAlgorithm);
    }

    /**
     * Park path from {@code start} to {@code end} with the given algorithm.
     *
     * @throws NoRouteException when the planner returns fewer than 2 waypoints.
     */
    public Path parkPath(Pose start, Pose end, ParkAlgorithm algorithm) {
        return ParkPaths.toPedroPath(parkPoses(start, end, algorithm));
    }

    /** Park poses from the current pose to {@code end} (A* by default). */
    public List<Pose> parkPoses(Pose end) {
        return parkPoses(localizer.get(), end, parkAlgorithm);
    }

    /**
     * Park poses from {@code start} to {@code end} with the given algorithm.
     *
     * @throws NoRouteException when the planner returns fewer than 2 waypoints.
     */
    public List<Pose> parkPoses(Pose start, Pose end, ParkAlgorithm algorithm) {
        return PoseConversions.toPedro(parkCore(start, end, algorithm).getPath());
    }

    /** Core waypoint result behind {@link #parkPath(Pose, Pose, ParkAlgorithm)}. */
    private PathResult parkCore(Pose start, Pose end, ParkAlgorithm algorithm) {
        if (start == null) {
            throw new NullPointerException("start");
        }
        if (end == null) {
            throw new NullPointerException("end");
        }
        if (algorithm == null) {
            throw new NullPointerException("algorithm");
        }
        PathResult result = algorithm.calculatePathToPark(robotConfig,
                PoseConversions.toWaypoint(start), PoseConversions.toWaypoint(end), obstacles);
        if (result == null || result.getPath() == null || result.getPath().size() < 2) {
            Logger.warn(AutoParkLogType.AUTOPARK, "AutoPark", "no body-clear park route from " + start + " to " + end);
            throw new NoRouteException("No body-clear park route from " + start + " to " + end);
        }
        return result;
    }

    // -- Zone park -----------------------------------------------------------

    /**
     * The park target in {@code zone} from the current pose: the centre
     * Pose (heading 0) from {@link ParkZone#parkTarget}. The centre
     * penetrates {@code innerVal + halfExtent} past the boundary, so
     * the trailing face — the face opposite the inward direction —
     * penetrates {@code innerVal} (the face that entered first is
     * {@code innerVal + 2 * halfExtent} in). The 20373 starting value
     * is 3 in.
     *
     * @throws NoRouteException when the robot already overlaps the zone.
     */
    public Pose parkTarget(ParkZone zone, double innerVal) {
        return parkTarget(localizer.get(), zone, innerVal);
    }

    /**
     * The park target in {@code zone} from {@code start}.
     *
     * @throws NoRouteException when the robot already overlaps the zone.
     */
    public Pose parkTarget(Pose start, ParkZone zone, double innerVal) {
        return PoseConversions.toPedro(zoneTargetCore(start, zone, innerVal));
    }

    /**
     * Park path from the current pose into {@code zone} (A* by default):
     * the target from {@link #parkTarget(ParkZone, double)}, then
     * {@link #parkPath(Pose)} to it. The target is an exact port of the
     * 20373 math, but the route to it is this library's own planner,
     * not 20373's clearance-checked transit path, so the two do not
     * produce identical paths.
     *
     * @throws NoRouteException when the robot already overlaps the zone,
     *         or the planner finds no route to the target.
     */
    public Path parkPathToZone(ParkZone zone, double innerVal) {
        return parkPathToZone(zone, innerVal, parkAlgorithm);
    }

    /**
     * Park path from the current pose into {@code zone} with the given algorithm.
     *
     * @throws NoRouteException when the robot already overlaps the zone,
     *         or the planner finds no route to the target.
     */
    public Path parkPathToZone(ParkZone zone, double innerVal, ParkAlgorithm algorithm) {
        Pose start = localizer.get();
        return parkPath(start, parkTarget(start, zone, innerVal), algorithm);
    }

    /**
     * Core zone target behind {@link #parkTarget(Pose, ParkZone, double)}.
     * The core throws plain {@link IllegalStateException} (it is
     * Pedro-free; {@link NoRouteException} lives in this module) with
     * the 20373 message — rethrown as {@link NoRouteException}, same message.
     */
    private Waypoint zoneTargetCore(Pose start, ParkZone zone, double innerVal) {
        if (start == null) {
            throw new NullPointerException("start");
        }
        if (zone == null) {
            throw new NullPointerException("zone");
        }
        try {
            return zone.parkTarget(robotConfig, PoseConversions.toWaypoint(start), innerVal);
        } catch (IllegalStateException alreadyOverlapping) {
            Logger.warn(AutoParkLogType.AUTOPARK, "AutoPark", "no zone park target from " + start + ": "
                    + alreadyOverlapping.getMessage());
            throw new NoRouteException(alreadyOverlapping.getMessage());
        }
    }

    // -- Leave ---------------------------------------------------------------

    /** Leave path from the current pose, via the leave algorithm. */
    public Path leavePath() {
        return leavePath(localizer.get());
    }

    /**
     * Leave path from {@code start}.
     *
     * @throws NoRouteException when the robot is already clear and there is nothing to leave.
     */
    public Path leavePath(Pose start) {
        return ParkPaths.toPedroPath(leavePoses(start));
    }

    /** Leave poses from the current pose, via the leave algorithm. */
    public List<Pose> leavePoses() {
        return leavePoses(localizer.get());
    }

    /**
     * Leave poses from {@code start}.
     *
     * @throws NoRouteException when the robot is already clear and there is nothing to leave.
     */
    public List<Pose> leavePoses(Pose start) {
        return PoseConversions.toPedro(leaveCore(start).getPath());
    }

    /** Core waypoint result behind {@link #leavePath(Pose)}. */
    private PathResult leaveCore(Pose start) {
        if (start == null) {
            throw new NullPointerException("start");
        }
        PathResult result = leaveAlgorithm.calculatePathToLeave(robotConfig,
                PoseConversions.toWaypoint(start), fieldPerimeter);
        if (result == null || result.getPath() == null || result.getPath().size() < 2) {
            Logger.warn(AutoParkLogType.AUTOPARK, "AutoPark", "robot is already clear of the walls at " + start
                    + "; nothing to leave");
            throw new NoRouteException(
                    "Robot is already clear of the walls at " + start + "; nothing to leave");
        }
        return result;
    }

    // -- Follow (route through targets) --------------------------------------

    /** Route path from the current pose through {@code targets}. */
    public Path routePath(List<Pose> targets) {
        return routePath(localizer.get(), targets);
    }

    /**
     * Route path from {@code start} through {@code targets}.
     *
     * @throws NoRouteException when the route is empty (no targets, or none reachable).
     *         Check {@link #getLastUnvisitedTargets()} afterwards for which
     *         targets were skipped.
     */
    public Path routePath(Pose start, List<Pose> targets) {
        return FollowPedroPath.toPath(routeResult(start, targets));
    }

    /** Core route result behind {@link #routePath(List)}. */
    public FollowResult routeResult(List<Pose> targets) {
        return routeResult(localizer.get(), targets);
    }

    /**
     * Core route result behind {@link #routePath(Pose, List)}.
     * Records the result for {@link #getLastUnvisitedTargets()} even when
     * the route is empty.
     */
    public FollowResult routeResult(Pose start, List<Pose> targets) {
        if (start == null) {
            throw new NullPointerException("start");
        }
        if (targets == null) {
            throw new NullPointerException("targets");
        }
        lastRoute = followAlgorithm.follow(robotConfig, PoseConversions.toWaypoint(start),
                PoseConversions.toWaypoints(targets), obstacles);
        return lastRoute;
    }

    /** The last route's visited targets, in visit order; empty before any route call. */
    public List<Pose> getLastVisitedTargets() {
        return lastRoute == null
                ? Collections.emptyList()
                : PoseConversions.toPedro(lastRoute.getVisitedTargets());
    }

    /** The last route's unreachable targets; empty before any route call. */
    public List<Pose> getLastUnvisitedTargets() {
        return lastRoute == null
                ? Collections.emptyList()
                : PoseConversions.toPedro(lastRoute.getUnvisitedTargets());
    }

    /** The last route result, or null before any route call. */
    public FollowResult getLastRoute() {
        return lastRoute;
    }

    // -- Intake --------------------------------------------------------------

    /**
     * Smooth Pedro path through {@code waypoints} (see
     * {@link IntakeBallPath}), with default tunables.
     *
     * @throws NoRouteException when the list has fewer than 2 poses.
     */
    public Path intakePath(List<Pose> waypoints) {
        return intakePath(waypoints, new IntakeBallPath.Tunables());
    }

    /**
     * Smooth Pedro path through {@code waypoints}, with the given tunables.
     * This only converts — ball estimation stays in
     * {@link IntakeBallPath}; there is no detections-based overload here.
     *
     * @throws NoRouteException when the list has fewer than 2 poses.
     */
    public Path intakePath(List<Pose> waypoints, IntakeBallPath.Tunables tunables) {
        if (waypoints == null || waypoints.size() < 2) {
            Logger.warn(AutoParkLogType.AUTOPARK, "AutoPark", "no intake route: got "
                    + (waypoints == null ? 0 : waypoints.size()) + " pose(s)");
            throw new NoRouteException("No intake route: got "
                    + (waypoints == null ? 0 : waypoints.size()) + " pose(s)");
        }
        return IntakeBallPedroPath.toPedroPath(waypoints, tunables);
    }
}
