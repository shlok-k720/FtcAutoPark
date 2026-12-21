package com.rmsftc.autopark.ftc;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.rmsftc.autopark.follow.FollowResult;
import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;
import com.rmsftc.autopark.util.Waypoint;

import java.util.ArrayList;
import java.util.List;

/**
 * Converts a {@link FollowResult} into a Pedro {@link Path} the caller's
 * {@link Follower} can follow. Which conversion runs depends on what the
 * planner produced:
 *
 * <ul>
 *   <li>Control points present (the smooth-curve planner,
 *   {@code WeaverRoutePlanner}) — the planner already computed the cubic
 *   chain, so it is translated directly: each cubic becomes an
 *   {@link AtomicPath} around a {@link BezierCurve}, joined with tangent
 *   heading, and a multi-cubic chain becomes a {@link CompoundPath}.
 *   Derived from Marrow's PedroPathingConverter (MIT, Copyright (c)
 *   2025 Skeleton Army): the same control-points to Bézier translation,
 *   re-expressed on the library's result type. The sampled waypoints are
 *   not used here; they exist so the result is also a plain
 *   {@code PathResult}.</li>
 *   <li>No control points (the leg sequencer,
 *   {@code TargetRoutePlanner}) — the route is line-leg waypoints, which
 *   is exactly what {@link ParkPaths#toPedroPath} converts: one path,
 *   one segment, tangent heading.</li>
 * </ul>
 *
 * <p>Replaces the two converters it merges ({@code TargetRoutePedroPath},
 * {@code WeaverRoutePedroPath}); the single {@link FollowResult} type
 * carries both shapes.
 *
 * <p>There is deliberately no Pose-based overload here. A plain pose
 * list is exactly what {@link ParkPaths#toPedroPath} converts, so a
 * {@code toPath(List<Pose>)} would only duplicate it; and the cubic
 * chain only exists inside a {@link FollowResult}, whose visited and
 * unvisited targets {@code AutoPark} already re-exposes as Poses
 * ({@code getLastVisitedTargets()} / {@code getLastUnvisitedTargets()}).
 * {@link FollowResult} itself stays a core type — its waypoint and
 * control-point lists are Waypoints, as the core is Pedro-free.
 */
public final class FollowPedroPath {

    private FollowPedroPath() {
    }

    /**
     * @throws NoRouteException when the result holds nothing to follow
     * (fewer than 2 waypoints and no cubic chain — no targets, or none
     * reachable).
     */
    public static Path toPath(FollowResult result) {
        if (result == null) {
            throw new NullPointerException("result");
        }
        List<Waypoint> controlPoints = result.getControlPoints();
        if (controlPoints != null && !controlPoints.isEmpty()) {
            return toBezierPath(controlPoints);
        }
        if (result.getPath().size() < 2) {
            Logger.warn(AutoParkLogType.AUTOPARK, "FollowPedroPath", "no route to follow: the route has "
                    + result.getPath().size() + " waypoint(s), "
                    + result.getUnvisitedTargets().size() + " unvisited target(s)");
            throw new NoRouteException(
                    "No route to follow: the route has " + result.getPath().size() + " waypoint(s)");
        }
        return ParkPaths.toPedroPath(PoseConversions.toPedro(result.getPath()));
    }

    private static Path toBezierPath(List<Waypoint> controlPoints) {
        if (controlPoints.size() < 4 || (controlPoints.size() - 1) % 3 != 0) {
            Logger.error(AutoParkLogType.AUTOPARK, "FollowPedroPath", "control points are not a cubic chain: "
                    + controlPoints.size() + " point(s)");
            throw new NoRouteException(
                    "No route to follow: control points are not a cubic chain");
        }
        List<Path> segments = new ArrayList<>();
        for (int i = 0; i + 3 < controlPoints.size(); i += 3) {
            List<Vector2D> points = new ArrayList<>(4);
            for (int k = 0; k < 4; k++) {
                Waypoint controlPoint = controlPoints.get(i + k);
                points.add(Vector2D.cartesian(controlPoint.x, controlPoint.y));
            }
            segments.add(new AtomicPath(new BezierCurve(points)).tangent());
        }
        if (segments.size() == 1) {
            return segments.get(0);
        }
        return new CompoundPath(segments.toArray(new Path[0]));
    }
}
