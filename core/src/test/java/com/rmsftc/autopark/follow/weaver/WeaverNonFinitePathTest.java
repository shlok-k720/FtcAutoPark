/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverNonFinitePathTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertFalse;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests the clearance check on curves with non-finite points.
 */
public class WeaverNonFinitePathTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    private static PathConfig obstacleConfig() {
        return new PathConfig().robotWidth(16).robotHeight(16).clearance(2);
    }

    @Test
    public void isPathClear_nonFiniteCurve_returnsFalse() {
        // Arrange
        PathCurve curve = new PathCurve(
                Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(Double.NaN, Double.NaN, Double.NaN), new Waypoint(20, 0, Double.NaN), new Waypoint(30, 0, Double.NaN)));
        List<Obstacle> obstacles = Collections.<Obstacle>singletonList(Obstacle.circle(10, 0, 3));

        // Act
        boolean actual = WeaverGenerator.isPathClear(curve, obstacles, obstacleConfig());

        // Assert
        assertFalse(actual);
    }

    @Test
    public void isPathClear_nonFiniteHeading_returnsFalse() {
        // Arrange: a curve with finite points but an undefined tangent at every sample.
        PathCurve curve =
                new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN), new Waypoint(20, 0, Double.NaN), new Waypoint(30, 0, Double.NaN))) {
                    @Override
                    public double getHeading(double t) {
                        return Double.NaN;
                    }
                };
        List<Obstacle> obstacles = Collections.<Obstacle>singletonList(Obstacle.circle(10, 0, 3));

        // Act
        boolean actual = WeaverGenerator.isPathClear(curve, obstacles, obstacleConfig());

        // Assert
        assertFalse(actual);
    }
}
