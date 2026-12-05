/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/PathCurveDerivativeTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Arrays;
import org.junit.jupiter.api.Test;

/**
 * Tests that {@link PathCurve#derivative(double)} is the derivative of {@link PathCurve#get(double)}.
 */
public class PathCurveDerivativeTest {

    private static void assertMatchesFiniteDifference(PathCurve curve, double t) {
        double step = 1e-6;
        Waypoint before = curve.get(t - step);
        Waypoint after = curve.get(t + step);
        Waypoint actual = curve.derivative(t);

        assertEquals((after.x - before.x) / (2 * step), actual.x, 1e-3);
        assertEquals((after.y - before.y) / (2 * step), actual.y, 1e-3);
    }

    @Test
    public void derivative_singleCubic_matchesFiniteDifference() {
        // Arrange
        PathCurve curve =
                new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 5, Double.NaN), new Waypoint(20, -5, Double.NaN), new Waypoint(30, 0, Double.NaN)));

        // Act and assert
        assertMatchesFiniteDifference(curve, 0.3);
    }

    @Test
    public void derivative_twoCubicChain_matchesFiniteDifference() {
        // Arrange
        PathCurve curve = new PathCurve(Arrays.asList(
                new Waypoint(0, 0, Double.NaN),
                new Waypoint(10, 0, Double.NaN),
                new Waypoint(20, 10, Double.NaN),
                new Waypoint(30, 10, Double.NaN),
                new Waypoint(40, 10, Double.NaN),
                new Waypoint(50, 0, Double.NaN),
                new Waypoint(60, 0, Double.NaN)));

        // Act and assert: one sample inside each cubic.
        assertMatchesFiniteDifference(curve, 0.25);
        assertMatchesFiniteDifference(curve, 0.75);
    }

    @Test
    public void derivative_threeCubicChain_matchesFiniteDifference() {
        // Arrange
        PathCurve curve = new PathCurve(Arrays.asList(
                new Waypoint(0, 0, Double.NaN),
                new Waypoint(5, 5, Double.NaN),
                new Waypoint(10, 5, Double.NaN),
                new Waypoint(15, 0, Double.NaN),
                new Waypoint(20, -5, Double.NaN),
                new Waypoint(25, -5, Double.NaN),
                new Waypoint(30, 0, Double.NaN),
                new Waypoint(35, 5, Double.NaN),
                new Waypoint(40, 5, Double.NaN),
                new Waypoint(45, 0, Double.NaN)));

        // Act and assert
        assertMatchesFiniteDifference(curve, 0.2);
        assertMatchesFiniteDifference(curve, 0.5);
        assertMatchesFiniteDifference(curve, 0.9);
    }
}
