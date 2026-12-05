package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.Waypoint;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The result of a {@link FollowAlgorithm}: the route, and which targets
 * it did and did not visit. One result type for both implementations —
 * the sequencer and the smooth-curve planner used to have one each
 * ({@code TargetRouteResult}, {@code WeaverRouteResult}) with the same
 * two lists; the only difference is the control points.
 *
 * <p>{@link #getPath()} is the route as waypoints, usable anywhere a
 * plain {@link PathResult} works. {@link #getControlPoints()} is the
 * Bézier chain behind it — every third point is a keypoint (the start,
 * then one capture point per visited target) — and is empty for the
 * sequencer, whose route is straight line legs with no curves.
 * Control-point headings are {@code NaN}: they are positions only.
 */
public final class FollowResult implements PathResult {

    private final List<Waypoint> path;
    private final List<Waypoint> controlPoints;
    private final List<Waypoint> visitedTargets;
    private final List<Waypoint> unvisitedTargets;

    public FollowResult(List<Waypoint> path, List<Waypoint> controlPoints,
                        List<Waypoint> visitedTargets, List<Waypoint> unvisitedTargets) {
        this.path = Collections.unmodifiableList(new ArrayList<>(path));
        this.controlPoints = Collections.unmodifiableList(new ArrayList<>(controlPoints));
        this.visitedTargets = Collections.unmodifiableList(new ArrayList<>(visitedTargets));
        this.unvisitedTargets = Collections.unmodifiableList(new ArrayList<>(unvisitedTargets));
    }

    /** Same, with no control points (a line-leg route, not a curve). */
    public FollowResult(List<Waypoint> path, List<Waypoint> visitedTargets,
                        List<Waypoint> unvisitedTargets) {
        this(path, Collections.emptyList(), visitedTargets, unvisitedTargets);
    }

    @Override
    public List<Waypoint> getPath() {
        return path;
    }

    /** The cubic chain's control points (keypoints at every third index), or empty. */
    public List<Waypoint> getControlPoints() {
        return controlPoints;
    }

    /** Targets the route visits, in visit order (the caller's objects). */
    public List<Waypoint> getVisitedTargets() {
        return visitedTargets;
    }

    /** Targets no route could reach, in the order they were attempted. */
    public List<Waypoint> getUnvisitedTargets() {
        return unvisitedTargets;
    }
}
