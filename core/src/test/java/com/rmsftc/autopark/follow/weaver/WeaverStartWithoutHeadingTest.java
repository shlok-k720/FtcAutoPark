/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverStartWithoutHeadingTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests intake mode from a start pose with no heading.
 */
public class WeaverStartWithoutHeadingTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    private static boolean isFinite(Waypoint point) {
        return !Double.isNaN(point.x)
                && !Double.isInfinite(point.x)
                && !Double.isNaN(point.y)
                && !Double.isInfinite(point.y);
    }

    private static void assertFiniteControlPoints(PathRoute route) {
        for (PathCurve segment : route.getSegments()) {
            for (Waypoint controlPoint : segment.getControlPoints()) {
                assertTrue(isFinite(controlPoint), controlPoint.toString());
            }
        }
    }

    @Test
    public void generate_startWithoutHeading_returnsFinitePath() {
        // Arrange
        Weaver.setConfig(new PathConfig().smoothing(false));
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(0, 0, Double.NaN)).addTarget(new Waypoint(30, 0, Double.NaN));

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertFiniteControlPoints(actual);
        assertEquals(0.0, actual.getHeading(0.0), 1e-9);
    }

    @Test
    public void generate_startWithoutHeading_ordersTargetsByDistance() {
        // Arrange
        Waypoint far = new Waypoint(100, 0, Double.NaN);
        Waypoint near = new Waypoint(10, 0, Double.NaN);
        Waypoint middle = new Waypoint(50, 0, Double.NaN);
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(0, 0, Double.NaN)).targets(far, near, middle);

        // Act
        List<Waypoint> actual = builder.generate().getVisitedTargets();

        // Assert
        assertEquals(Arrays.asList(near, middle, far), actual);
    }

    @Test
    public void generate_startWithoutHeadingAndGreedyOrdering_visitsEveryTarget() {
        // Arrange: more targets than the brute-force limit, so the greedy orderer runs.
        List<Waypoint> targets = new ArrayList<>();

        for (int i = 1; i <= 6; i++) {
            targets.add(new Waypoint(10 * i, 0, Double.NaN));
        }

        Weaver.setConfig(new PathConfig().bruteForceOrderLimit(3));
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(0, 0, Double.NaN)).targets(targets);

        // Act
        List<Waypoint> actual = builder.generate().getVisitedTargets();

        // Assert
        assertEquals(targets, actual);
    }

    @Test
    public void generate_startWithoutHeadingAndGreedyTargetLimit_visitsLimit() {
        // Arrange: more targets than the brute-force limit, so greedy selection runs.
        List<Waypoint> targets = new ArrayList<>();

        for (int i = 1; i <= 6; i++) {
            targets.add(new Waypoint(10 * i, 0, Double.NaN));
        }

        Weaver.setConfig(new PathConfig().bruteForceOrderLimit(3));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(0, 0, Double.NaN)).targets(targets).maxTargets(4);

        // Act
        List<Waypoint> actual = builder.generate().getVisitedTargets();

        // Assert
        assertEquals(targets.subList(0, 4), actual);
    }

    @Test
    public void generate_startWithoutHeadingAndNoReachableTarget_reportsFiniteHeading() {
        // Arrange: the only target sits inside an obstacle, so it is excluded and no
        // target is reachable. The stationary route must still report a finite heading.
        Weaver.setConfig(new PathConfig().excludeBlockedTargets(true));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, Double.NaN))
                .addTarget(new Waypoint(30, 0, Double.NaN))
                .obstacles(Obstacle.circle(30, 0, 5));

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertTrue(actual.getVisitedTargets().isEmpty());
        assertFalse(Double.isNaN(actual.getSegmentEndHeadingsRad().get(0)));
    }

    @Test
    public void generate_startWithoutHeadingAndFirstTargetOnTheStart_returnsFinitePath() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(13).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, Double.NaN))
                .targets(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN))
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertFiniteControlPoints(actual);
    }
}
