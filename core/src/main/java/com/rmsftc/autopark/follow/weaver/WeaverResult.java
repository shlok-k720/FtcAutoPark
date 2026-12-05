/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/main/java/com/skeletonarmy/marrow/weaver/PathResult.java
 * Renamed from Marrow's PathResult: the library already has com.rmsftc.autopark.util.PathResult (a Kotlin interface with List<Waypoint> getPath()). Holds Waypoints instead of Points; the visited/unvisited lists return the caller's original Waypoint objects.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/** The generated route and the metadata produced alongside it. */
public final class WeaverResult {
    private final PathRoute path;
    private final List<Double> segmentEndHeadingsRad;
    private final List<Waypoint> visitedTargets;
    private final List<Waypoint> unvisitedTargets;

    WeaverResult(
            PathRoute path,
            List<Double> segmentEndHeadingsRad,
            List<Waypoint> visitedTargets,
            List<Waypoint> unvisitedTargets) {
        this.path = path;
        this.segmentEndHeadingsRad = segmentEndHeadingsRad;
        this.visitedTargets = new ArrayList<>(visitedTargets);
        this.unvisitedTargets = new ArrayList<>(unvisitedTargets);
    }

    public PathRoute getPath() {
        return path;
    }

    /** Returns the targets the route visits, in visit order. */
    public List<Waypoint> getVisitedTargets() {
        return Collections.unmodifiableList(visitedTargets);
    }

    /** Returns targets that were blocked or exceeded the target limit. */
    public List<Waypoint> getUnvisitedTargets() {
        return Collections.unmodifiableList(unvisitedTargets);
    }

    public List<PathCurve> getSegments() {
        return path.getSegments();
    }

    public List<Waypoint> getControlPoints(int segmentIndex) {
        return path.getSegments().get(segmentIndex).getControlPoints();
    }

    /**
     * Returns the heading to hold when the route finishes, in radians. The list holds a single
     * value, not one entry per segment.
     */
    public List<Double> getSegmentEndHeadingsRad() {
        return Collections.unmodifiableList(segmentEndHeadingsRad);
    }

    @Override
    public String toString() {
        return String.format(
                Locale.ROOT,
                "WeaverResult(skippedTargets=%d, segmentEndHeadingsRad=%s, visitedTargets=%s, path=%s)",
                unvisitedTargets.size(),
                segmentEndHeadingsRad,
                visitedTargets,
                path);
    }
}
