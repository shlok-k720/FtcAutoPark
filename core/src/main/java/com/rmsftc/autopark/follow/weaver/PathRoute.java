/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/main/java/com/skeletonarmy/marrow/weaver/PathRoute.java
 * Public API uses the library's Waypoint; the route still runs on the internal Point type. Adds package-private Point-based accessors used by the generator and avoider.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/** An ordered set of {@link PathCurve} segments forming one continuous route. */
public class PathRoute {
    private final List<PathCurve> segments;

    /** Creates a route from at least one segment. */
    public PathRoute(List<PathCurve> segments) {
        if (segments == null || segments.isEmpty()) {
            throw new IllegalArgumentException("A route needs at least one segment");
        }

        this.segments = new ArrayList<>(segments);
    }

    public List<PathCurve> getSegments() {
        return Collections.unmodifiableList(segments);
    }

    public int getSegmentCount() {
        return segments.size();
    }

    /** Evaluates the route at {@code globalT}, clamped to {@code [0, segmentCount]}. */
    public Waypoint get(double globalT) {
        return getPoint(globalT).toWaypoint();
    }

    /** Evaluates the route at {@code globalT}; same package only. */
    Point getPoint(double globalT) {
        int segmentCount = segments.size();
        double clamped = Math.max(0, Math.min(globalT, segmentCount));
        int segmentIndex = Math.min((int) clamped, segmentCount - 1);

        return segments.get(segmentIndex).getPoint(clamped - segmentIndex);
    }

    /** Evaluates the route with {@code 0} at the start and {@code 1} at the end. */
    public Waypoint getNormalized(double t) {
        return get(t * segments.size());
    }

    /** Returns the tangent heading at {@code globalT}, clamped to the route. */
    public double getHeading(double globalT) {
        int segmentCount = segments.size();
        double clamped = Math.max(0, Math.min(globalT, segmentCount));
        int segmentIndex = Math.min((int) clamped, segmentCount - 1);

        return segments.get(segmentIndex).getHeading(clamped - segmentIndex);
    }

    /** Samples every segment, omitting the point shared between consecutive segments. */
    public List<Waypoint> sample(int pointsPerSegment) {
        List<Waypoint> points = new ArrayList<>();

        for (Point point : samplePoints(pointsPerSegment)) {
            points.add(point.toWaypoint());
        }

        return points;
    }

    /** Samples every segment; same package only. */
    List<Point> samplePoints(int pointsPerSegment) {
        List<Point> points = new ArrayList<>();

        for (int i = 0; i < segments.size(); i++) {
            List<Point> segmentPoints = segments.get(i).samplePoints(pointsPerSegment);

            for (int j = i == 0 ? 0 : 1; j < segmentPoints.size(); j++) {
                points.add(segmentPoints.get(j));
            }
        }

        return points;
    }

    public double approxLength(int samplesPerSegment) {
        double total = 0;

        for (PathCurve segment : segments) {
            total += segment.approxLength(samplesPerSegment);
        }

        return total;
    }

    public List<List<Waypoint>> toControlPointLists() {
        List<List<Waypoint>> controlPointLists = new ArrayList<>();

        for (PathCurve segment : segments) {
            controlPointLists.add(segment.getControlPoints());
        }

        return controlPointLists;
    }

    @Override
    public String toString() {
        return String.format(Locale.ROOT, "PathRoute(segmentCount=%d, segments=%s)", getSegmentCount(), segments);
    }
}
