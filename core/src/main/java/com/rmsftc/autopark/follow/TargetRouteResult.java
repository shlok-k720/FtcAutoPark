package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.Waypoint;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The result of {@link TargetRoutePlanner#plan}: the concatenated route
 * through the targets, plus the targets no leg could reach.
 *
 * <p>Unvisited targets are reported, never silently dropped: a route can
 * still be worth driving even when one ball is blocked. The visit order
 * is the order the targets appear as leg endpoints in {@link #getPath()}.
 */
public final class TargetRouteResult implements PathResult {

    private final List<Waypoint> path;
    private final List<Waypoint> unvisitedTargets;

    public TargetRouteResult(List<Waypoint> path, List<Waypoint> unvisitedTargets) {
        this.path = Collections.unmodifiableList(new ArrayList<>(path));
        this.unvisitedTargets = Collections.unmodifiableList(new ArrayList<>(unvisitedTargets));
    }

    @Override
    public List<Waypoint> getPath() {
        return path;
    }

    /** Targets no leg could reach, in the order they were attempted. */
    public List<Waypoint> getUnvisitedTargets() {
        return unvisitedTargets;
    }
}
