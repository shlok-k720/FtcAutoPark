/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/ObstacleAvoiderShortestPathTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;
import org.locationtech.jts.geom.Coordinate;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests the route the visibility-graph search chooses around obstacles. These pin
 * the output of the shortest-path search (A* with lazy line-of-sight, distant-margin
 * skip) so a routing regression shows up here.
 */
public class ObstacleAvoiderShortestPathTest {

    /** Waypoint has no distanceTo; the ported tests measure distance this way. */
    private static double distance(Waypoint a, Waypoint b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    /**
     * Reroutes a straight line that is blocked by an asymmetric barrier: the line at
     * {@code y = 0} crosses the barrier, which reaches from {@code y = -2} to
     * {@code y = 8}. Going below it is much shorter, so the search must pick that side.
     */
    @Test
    public void generate_blockedLine_takesTheNearerDetour() {
        // Arrange
        Obstacle barrier = Obstacle.polygon(new Coordinate(40, -2), new Coordinate(60, -2), new Coordinate(60, 8), new Coordinate(40, 8));
        Weaver.setConfig(
                new PathConfig().robotWidth(2).robotHeight(2).clearance(1).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .end(new Waypoint(100, 0, Double.NaN))
                .obstacles(barrier);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert: clear, reaches the endpoint, and takes the short way under the barrier.
        assertTrue(WeaverGenerator.isPathClear(actual, Collections.singletonList(barrier), Weaver.getConfig()));

        List<Waypoint> samples = actual.sample(40);
        assertTrue(distance(samples.get(samples.size() - 1), new Waypoint(100, 0, Double.NaN)) < 0.5);
        assertTrue(actual.approxLength(40) < 110.0, "detour length " + actual.approxLength(40));

        for (Waypoint sample : samples) {
            if (sample.x > 40 && sample.x < 60) {
                assertTrue(sample.y < 8, "passed above the barrier at " + sample);
            }
        }
    }

    /** A far obstacle is irrelevant, so the straight route is kept unchanged. */
    @Test
    public void generate_distantObstacle_keepsTheStraightRoute() {
        // Arrange
        Weaver.setConfig(
                new PathConfig().robotWidth(16).robotHeight(16).clearance(2).smoothing(false));
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(0, 0, 0)).end(new Waypoint(60, 0, Double.NaN));
        List<Waypoint> expected = builder.generate().getPath().getSegments().get(0).getControlPoints();

        // Act
        builder.addObstacle(Obstacle.circle(-100, -100, 3));
        List<Waypoint> actual = builder.generate().getPath().getSegments().get(0).getControlPoints();

        // Assert
        assertEquals(expected.size(), actual.size());

        for (int i = 0; i < expected.size(); i++) {
            assertEquals(expected.get(i).x, actual.get(i).x, 1e-9);
            assertEquals(expected.get(i).y, actual.get(i).y, 1e-9);
        }
    }
}
