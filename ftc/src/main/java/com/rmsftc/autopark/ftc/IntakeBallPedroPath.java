package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.follow.IntakeBallPath;
import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;
import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.CompoundCurve;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import java.util.ArrayList;
import java.util.List;

/**
 * FTC/Pedro half of the vision-guided pollen intake: builds the smooth Pedro
 * {@link Path} the follower drives from a pose list — the robot pose
 * followed by the ordered ball poses, as {@link IntakeBallPath} produces
 * them (convert a core result with
 * {@code PoseConversions.toPedro(result.getPath())}). The redesign's
 * through/adaptive Bézier logic lives here — it needs Pedro types — while
 * all estimation and sequencing stays in the Pedro-free core.
 *
 * <p>Where {@link ParkPaths} fits and where it doesn't: {@code ParkPaths}
 * joins the poses with straight line-of-sight legs
 * ({@code Paths.line(...)} per leg, one {@link CompoundCurve}), which is the
 * right shape for park transit — corners are fine there, and the single
 * segment still brakes only once, at the end. It does not fit the intake
 * run: straight legs cut corners, so the robot would swing wide of a ball
 * sitting at a corner instead of passing over it, and every leg change is a
 * heading kink the follower has to chase. The intake path therefore uses
 * the redesign's two smooth builders instead, chosen by the ball-to-ball
 * curve gate:
 * <ul>
 *   <li>Gentle, evenly-spaced geometry: one interpolating Bézier through
 *   every pose ({@code Paths.through(...)}), which passes exactly
 *   through each ball pose.</li>
 *   <li>Sharp or unevenly-spaced geometry: explicit cubic Bézier segments
 *   with smoothed tangents and turn-shrunk handles, joined as one
 *   {@link CompoundCurve}, so the curve does not overshoot a ball after a
 *   sharp turn.</li>
 * </ul>
 * Both produce a single {@link Path} with one segment, so Foresight brakes
 * once, at the final endpoint — the same single-brake property ParkPaths
 * provides for transit. Heading is tangent throughout, applied by the
 * builders, never left to the caller.
 *
 * <p>Pedro 3.0.2 notes. There is no {@code PathBuilder} / {@code PathChain}
 * in 3.0.2, so both builders are expressed with the 3.0.2 API, as in the
 * redesign. A path without a heading interpolator cannot resolve segments,
 * so {@code .tangent()} is applied by the builders.
 */
public final class IntakeBallPedroPath {

    private IntakeBallPedroPath() {
    }

    /** Pose list -> a single smooth Pedro path with tangent heading, using default tunables. */
    public static Path toPedroPath(List<Pose> poses) {
        return toPedroPath(poses, new IntakeBallPath.Tunables());
    }

    /**
     * Pose list -> a single smooth Pedro path with tangent heading.
     *
     * @throws IllegalArgumentException if the list is null or has fewer than 2 poses.
     */
    public static Path toPedroPath(List<Pose> poses, IntakeBallPath.Tunables tunables) {
        if (poses == null || poses.size() < 2) {
            throw new IllegalArgumentException(
                    "A Pedro intake path needs at least 2 poses, got "
                            + (poses == null ? 0 : poses.size()));
        }
        if (tunables == null) tunables = new IntakeBallPath.Tunables();
        // The curve gate measures x/y geometry only, so it runs on the
        // Waypoint form; the builders take the Poses.
        List<Waypoint> waypoints = PoseConversions.toWaypoints(poses);
        if (shouldUseThroughPath(waypoints, tunables)) {
            return buildThroughPath(poses);
        }
        return buildAdaptiveHandlePath(poses, tunables);
    }

    /**
     * Curve gate: the smooth interpolating branch runs when the largest turn
     * is gentle and the ball-to-ball spacing is even. The gate measures
     * ball-to-ball spacing only — the long robot → first-ball leg must not
     * veto the smooth curve (it is not a ball gap).
     */
    static boolean shouldUseThroughPath(List<Waypoint> waypoints, IntakeBallPath.Tunables t) {
        if (maxTurnAngle(waypoints) > t.curveThroughMaxTurnRadians) return false;
        if (waypoints.size() < 3) return true;
        // Ball-to-ball spacing only: the long robot -> first-ball leg is
        // waypoints[0] -> waypoints[1], so the ball legs start at index 1.
        List<Waypoint> ballLegs = waypoints.subList(1, waypoints.size());
        return maxSpacingRatio(ballLegs) <= t.curveThroughMaxSpacingRatio;
    }

    /** One interpolating Bézier through every waypoint (single segment). */
    static Path buildThroughPath(List<Pose> waypoints) {
        return Paths.through(waypoints.toArray(new Pose[0])).tangent();
    }

    /**
     * Explicit cubic Bézier per leg, joined as one CompoundCurve (single
     * segment, so one brake at the final endpoint). Tangents are the
     * smoothed waypoint directions; handle lengths shrink on sharp turns so
     * the curve does not overshoot the ball.
     */
    static Path buildAdaptiveHandlePath(List<Pose> waypoints, IntakeBallPath.Tunables t) {
        double[][] tangents = smoothTangents(waypoints);
        double[] handleLengths = adaptiveHandleLengths(waypoints, t.adaptiveHandleFraction);
        List<Curve> segments = new ArrayList<>();
        for (int i = 0; i < waypoints.size() - 1; i++) {
            Pose start = waypoints.get(i);
            Pose end = waypoints.get(i + 1);
            double segmentDistance = start.distance(end);
            if (segmentDistance < 1e-6) continue;

            Pose control1 = addScaled(start, tangents[i], handleLengths[i]);
            Pose control2 = addScaled(end, tangents[i + 1], -handleLengths[i + 1]);

            segments.add(new BezierCurve(start, control1, control2, end));
        }

        if (segments.isEmpty()) {
            // Every leg was degenerate (coincident poses): the caller
            // gets null, so say why instead of failing silently later.
            Logger.warn(AutoParkLogType.AUTOPARK, "IntakeBallPedroPath", "no intake path: all " + (waypoints.size() - 1)
                    + " leg(s) are degenerate (coincident poses)");
            return null;
        }
        return Paths.path(new CompoundCurve(segments)).tangent();
    }

    // -- Pure-math helpers, ported from the teamcode MathUtils the redesign
    // used, re-expressed on Waypoints (gate) / Pose direction pairs
    // (adaptive builder). No teamcode types involved. --

    private static final double EPSILON = 1e-6;

    private static double[] normalizedDirection(double x1, double y1, double x2, double y2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        double magnitude = Math.hypot(dx, dy);
        if (magnitude < EPSILON) return new double[] {1.0, 0.0};
        return new double[] {dx / magnitude, dy / magnitude};
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    /** Largest heading change at any interior waypoint, radians. */
    static double maxTurnAngle(List<Waypoint> waypoints) {
        if (waypoints.size() < 3) return 0.0;
        double maxTurn = 0.0;
        for (int index = 1; index < waypoints.size() - 1; index++) {
            double[] previousDirection = normalizedDirection(
                    waypoints.get(index - 1).x, waypoints.get(index - 1).y,
                    waypoints.get(index).x, waypoints.get(index).y);
            double[] nextDirection = normalizedDirection(
                    waypoints.get(index).x, waypoints.get(index).y,
                    waypoints.get(index + 1).x, waypoints.get(index + 1).y);
            double dot = clamp(previousDirection[0] * nextDirection[0]
                    + previousDirection[1] * nextDirection[1], -1.0, 1.0);
            maxTurn = Math.max(maxTurn, Math.acos(dot));
        }
        return maxTurn;
    }

    /** Longest leg / shortest leg over the given waypoints; 1.0 when fewer than 3. */
    static double maxSpacingRatio(List<Waypoint> waypoints) {
        if (waypoints.size() < 3) return 1.0;
        double minDistance = Double.POSITIVE_INFINITY;
        double maxDistance = 0.0;
        for (int index = 0; index < waypoints.size() - 1; index++) {
            double leg = Math.hypot(
                    waypoints.get(index + 1).x - waypoints.get(index).x,
                    waypoints.get(index + 1).y - waypoints.get(index).y);
            if (leg < EPSILON) continue;
            minDistance = Math.min(minDistance, leg);
            maxDistance = Math.max(maxDistance, leg);
        }
        if (!Double.isFinite(minDistance) || minDistance < EPSILON) return Double.POSITIVE_INFINITY;
        return maxDistance / minDistance;
    }

    /** Smoothed unit tangent direction at each waypoint, as [x, y] pairs. */
    static double[][] smoothTangents(List<Pose> waypoints) {
        if (waypoints.size() < 2) {
            throw new IllegalArgumentException("Need at least two waypoints");
        }
        double[][] tangents = new double[waypoints.size()][];
        for (int index = 0; index < waypoints.size(); index++) {
            if (index == 0) {
                tangents[index] = normalizedDirection(
                        waypoints.get(0).x(), waypoints.get(0).y(),
                        waypoints.get(1).x(), waypoints.get(1).y());
            } else if (index == waypoints.size() - 1) {
                tangents[index] = normalizedDirection(
                        waypoints.get(index - 1).x(), waypoints.get(index - 1).y(),
                        waypoints.get(index).x(), waypoints.get(index).y());
            } else {
                double[] incoming = normalizedDirection(
                        waypoints.get(index - 1).x(), waypoints.get(index - 1).y(),
                        waypoints.get(index).x(), waypoints.get(index).y());
                double[] outgoing = normalizedDirection(
                        waypoints.get(index).x(), waypoints.get(index).y(),
                        waypoints.get(index + 1).x(), waypoints.get(index + 1).y());
                tangents[index] = normalizedDirection(
                        0.0, 0.0, incoming[0] + outgoing[0], incoming[1] + outgoing[1]);
            }
        }
        return tangents;
    }

    /** Handle length at each waypoint: leg fraction, shrunk on sharp turns. */
    static double[] adaptiveHandleLengths(List<Pose> waypoints, double maxHandleFraction) {
        if (waypoints.size() < 2) {
            throw new IllegalArgumentException("Need at least two waypoints");
        }
        double[] lengths = new double[waypoints.size()];
        for (int index = 0; index < waypoints.size(); index++) {
            if (index == 0) {
                lengths[index] = waypoints.get(0).distance(waypoints.get(1)) * maxHandleFraction;
            } else if (index == waypoints.size() - 1) {
                lengths[index] = waypoints.get(index - 1).distance(waypoints.get(index)) * maxHandleFraction;
            } else {
                Pose previous = waypoints.get(index - 1);
                Pose current = waypoints.get(index);
                Pose next = waypoints.get(index + 1);
                double previousDistance = previous.distance(current);
                double nextDistance = current.distance(next);
                double[] previousDirection = normalizedDirection(
                        previous.x(), previous.y(), current.x(), current.y());
                double[] nextDirection = normalizedDirection(
                        current.x(), current.y(), next.x(), next.y());
                double dot = clamp(previousDirection[0] * nextDirection[0]
                        + previousDirection[1] * nextDirection[1], -1.0, 1.0);
                double turnScale = Math.sqrt(Math.max(0.0, (1.0 + dot) / 2.0));
                lengths[index] = Math.min(previousDistance, nextDistance) * maxHandleFraction * turnScale;
            }
        }
        return lengths;
    }

    private static Pose addScaled(Pose pose, double[] direction, double scale) {
        return new Pose(
                pose.x() + direction[0] * scale,
                pose.y() + direction[1] * scale);
    }
}
