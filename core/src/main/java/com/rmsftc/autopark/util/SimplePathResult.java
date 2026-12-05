package com.rmsftc.autopark.util;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** A {@link PathResult} backed by a fixed list of waypoints. */
public final class SimplePathResult implements PathResult {

    private final List<Waypoint> path;

    public SimplePathResult(List<Waypoint> path) {
        this.path = Collections.unmodifiableList(new ArrayList<>(path));
    }

    /** A result with no route (the robot is trapped). */
    public static SimplePathResult empty() {
        return new SimplePathResult(Collections.emptyList());
    }

    public static SimplePathResult of(List<Waypoint> path) {
        return new SimplePathResult(path);
    }

    @Override
    public List<Waypoint> getPath() {
        return path;
    }
}
