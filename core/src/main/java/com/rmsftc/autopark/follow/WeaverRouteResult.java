package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.Waypoint;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The result of {@link WeaverRoutePlanner#plan}: the smooth route through
 * the targets, its Bézier control points, and which targets were and
 * were not visited.
 *
 * <p>{@link #getPath()} is the route sampled into waypoints (16 per cubic,
 * tangent headings), so the result is a plain {@link PathResult} usable
 * anywhere a waypoint list works. {@link #getControlPoints()} is the
 * cubic chain itself — every third point is a keypoint (the start, then
 * one capture point per visited target) — for the ftc Bézier converter.
 * Control-point headings are {@code NaN}: they are positions only.
 */
public final class WeaverRouteResult implements PathResult {

    private final List<Waypoint> path;
    private final List<Waypoint> controlPoints;
    private final List<Waypoint> visitedTargets;
    private final List<Waypoint> unvisitedTargets;

    public WeaverRouteResult(List<Waypoint> path, List<Waypoint> controlPoints,
                             List<Waypoint> visitedTargets, List<Waypoint> unvisitedTargets) {
        this.path = Collections.unmodifiableList(new ArrayList<>(path));
        this.controlPoints = Collections.unmodifiableList(new ArrayList<>(controlPoints));
        this.visitedTargets = Collections.unmodifiableList(new ArrayList<>(visitedTargets));
        this.unvisitedTargets = Collections.unmodifiableList(new ArrayList<>(unvisitedTargets));
    }

    @Override
    public List<Waypoint> getPath() {
        return path;
    }

    /** The cubic chain's control points (keypoints at every third index). */
    public List<Waypoint> getControlPoints() {
        return controlPoints;
    }

    /** Targets the route visits, in visit order (the caller's objects). */
    public List<Waypoint> getVisitedTargets() {
        return visitedTargets;
    }

    /** Targets no leg could reach, in the order they were attempted. */
    public List<Waypoint> getUnvisitedTargets() {
        return unvisitedTargets;
    }
}
