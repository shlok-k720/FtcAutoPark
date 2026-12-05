/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/main/java/com/skeletonarmy/marrow/weaver/WeaverBuilder.java
 * Public API uses the library's Waypoint for poses/targets and Obstacle for obstacles, converting to the internal Point/Zone types at generate() time. The result's visited/unvisited lists return the caller's original Waypoint objects.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.Waypoint;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Locale;
import java.util.function.Function;

/**
 * Fluent builder for path generation requests.
 *
 * <p>A start pose and at least one target or destination are required. When both are supplied,
 * the targets are visited first and the route ends at the destination. Targets are
 * {@link HeadingPolicy#FREE} unless a different policy is supplied.
 *
 * <p>Poses and targets are the library's {@link Waypoint}s, with headings in radians.
 * A heading of {@code Double.NaN} means "no heading": the start faces its first target
 * and a target may be reached from any direction. A {@link HeadingPolicy#LOCKED} target
 * needs a real heading.
 */
public class WeaverBuilder {
    private Point startPose;
    private Point destinationPose;
    private HeadingPolicy destinationHeadingPolicy = HeadingPolicy.FREE;
    private final List<TargetSpec> targets = new ArrayList<>();
    private final List<Obstacle> obstacles = new ArrayList<>();
    private boolean reorder = true;
    private int maxTargets = 0;
    private HeadingPolicy defaultHeadingPolicy = HeadingPolicy.FREE;

    /** Maps each target's internal point back to the caller's waypoint. */
    private final IdentityHashMap<Point, Waypoint> targetWaypoints = new IdentityHashMap<>();

    /** Sets the robot's start pose. */
    public WeaverBuilder start(Waypoint start) {
        Point point = start == null ? null : Point.from(start);

        if (point != null) {
            TargetSpec.requireFinitePose(point);
        }

        this.startPose = point;
        return this;
    }

    public WeaverBuilder defaultHeadingPolicy(HeadingPolicy policy) {
        if (policy == null) {
            throw new IllegalArgumentException("Heading policy is required");
        }

        this.defaultHeadingPolicy = policy;
        return this;
    }

    public WeaverBuilder targets(List<Waypoint> newTargets) {
        return targets(newTargets, defaultHeadingPolicy);
    }

    public WeaverBuilder targets(List<Waypoint> newTargets, HeadingPolicy policy) {
        this.targets.clear();
        this.targetWaypoints.clear();
        return addTargets(newTargets, policy);
    }

    public WeaverBuilder targets(Waypoint... newTargets) {
        return targets(newTargets == null ? null : Arrays.asList(newTargets));
    }

    public <T> WeaverBuilder targets(Iterable<T> source, Function<T, Waypoint> toWaypoint) {
        return targets(source, toWaypoint, defaultHeadingPolicy);
    }

    public <T> WeaverBuilder targets(Iterable<T> source, Function<T, Waypoint> toWaypoint, HeadingPolicy policy) {
        this.targets.clear();
        this.targetWaypoints.clear();
        return addTargets(source, toWaypoint, policy);
    }

    public WeaverBuilder addTarget(Waypoint target) {
        return addTarget(target, defaultHeadingPolicy);
    }

    public WeaverBuilder addTarget(Waypoint target, HeadingPolicy policy) {
        Point point = target == null ? null : Point.from(target);
        this.targets.add(new TargetSpec(point, policy));

        if (point != null) {
            targetWaypoints.put(point, target);
        }

        return this;
    }

    public WeaverBuilder addTargets(List<Waypoint> newTargets) {
        return addTargets(newTargets, defaultHeadingPolicy);
    }

    public WeaverBuilder addTargets(List<Waypoint> newTargets, HeadingPolicy policy) {
        if (newTargets != null) {
            for (Waypoint target : newTargets) {
                addTarget(target, policy);
            }
        }

        return this;
    }

    public <T> WeaverBuilder addTargets(Iterable<T> source, Function<T, Waypoint> toWaypoint) {
        return addTargets(source, toWaypoint, defaultHeadingPolicy);
    }

    /** Adds a target for each element produced by {@code source}. */
    public <T> WeaverBuilder addTargets(Iterable<T> source, Function<T, Waypoint> toWaypoint, HeadingPolicy policy) {
        if (toWaypoint == null) {
            throw new IllegalArgumentException("A point converter is required");
        }

        if (source != null) {
            for (T element : source) {
                addTarget(toWaypoint.apply(element), policy);
            }
        }

        return this;
    }

    /** Keeps targets in insertion order instead of letting the weaver reorder them. */
    public WeaverBuilder ordered() {
        this.reorder = false;
        return this;
    }

    /** Caps the number of targets visited; {@code 0} or less visits all of them. */
    public WeaverBuilder maxTargets(int maxTargets) {
        this.maxTargets = maxTargets;
        return this;
    }

    public WeaverBuilder end(Waypoint destination) {
        return end(destination, defaultHeadingPolicy);
    }

    public WeaverBuilder end(Waypoint destination, HeadingPolicy policy) {
        Point point = destination == null ? null : Point.from(destination);
        TargetSpec.validate(point, policy);

        this.destinationPose = point;
        this.destinationHeadingPolicy = policy;
        return this;
    }

    /** Replaces the obstacle list; null clears it. */
    public WeaverBuilder obstacles(List<Obstacle> newObstacles) {
        if (newObstacles != null) {
            for (Obstacle obstacle : newObstacles) {
                if (obstacle == null) {
                    throw new IllegalArgumentException("Obstacle must not be null");
                }
            }
        }

        this.obstacles.clear();

        if (newObstacles != null) {
            this.obstacles.addAll(newObstacles);
        }

        return this;
    }

    /** Replaces the obstacle list; null clears it. */
    public WeaverBuilder obstacles(Obstacle... newObstacles) {
        return obstacles(newObstacles == null ? null : Arrays.asList(newObstacles));
    }

    /** Adds one obstacle. */
    public WeaverBuilder addObstacle(Obstacle obstacle) {
        if (obstacle == null) {
            throw new IllegalArgumentException("Obstacle must not be null");
        }

        this.obstacles.add(obstacle);
        return this;
    }

    /** Builds the path for the current settings. */
    public WeaverResult generate() {
        if (startPose == null) {
            throw new IllegalStateException("Start Point is required");
        }

        if (targets.isEmpty() && destinationPose == null) {
            throw new IllegalStateException("Either targets or a destination must be set");
        }

        return WeaverGenerator.generate(
                startPose,
                destinationPose,
                targets,
                destinationHeadingPolicy,
                ObstacleZones.toZones(obstacles),
                reorder,
                maxTargets,
                Weaver.getConfig(),
                point -> {
                    Waypoint original = targetWaypoints.get(point);
                    return original == null ? point.toWaypoint() : original;
                });
    }

    /** Alias for {@link #generate()}. */
    public WeaverResult build() {
        return generate();
    }

    @Override
    public String toString() {
        return String.format(
                Locale.ROOT,
                "WeaverBuilder(startPose=%s, destinationPose=%s, targets=%s, obstacles=%s, reorder=%s, "
                        + "maxTargets=%d, defaultHeadingPolicy=%s)",
                startPose,
                destinationPose,
                targets,
                obstacles,
                reorder,
                maxTargets,
                defaultHeadingPolicy);
    }
}
