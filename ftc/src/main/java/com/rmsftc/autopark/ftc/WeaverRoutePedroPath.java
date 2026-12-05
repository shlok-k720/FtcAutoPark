package com.rmsftc.autopark.ftc;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.rmsftc.autopark.follow.WeaverRouteResult;
import com.rmsftc.autopark.util.Waypoint;

import java.util.ArrayList;
import java.util.List;

/**
 * Converts a {@link WeaverRouteResult} into a Pedro {@link Path} the
 * caller's {@link Follower} can follow. Derived from Marrow's
 * PedroPathingConverter (MIT, Copyright (c) 2025 Skeleton Army): the
 * same control-points to Bézier translation, re-expressed on the
 * library's result type.
 *
 * <p>Unlike {@link TargetRoutePedroPath}, this does NOT rebuild curves
 * from waypoints: the planner already computed the cubic chain, so the
 * converter translates it directly — each cubic becomes an
 * {@link AtomicPath} around a {@link BezierCurve}, joined with tangent
 * heading, and a multi-cubic chain becomes a {@link CompoundPath}.
 * The sampled waypoints are not used here; they exist so the result is
 * also a plain {@code PathResult}.
 */
public final class WeaverRoutePedroPath {

    private WeaverRoutePedroPath() {
    }

    public static Path toPedroPath(WeaverRouteResult result) {
        if (result == null) {
            throw new NullPointerException("result");
        }
        List<Waypoint> controlPoints = result.getControlPoints();
        if (controlPoints == null || controlPoints.size() < 4
                || (controlPoints.size() - 1) % 3 != 0) {
            throw new NoRouteException(
                    "No weaver route to follow: control points are not a cubic chain");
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
