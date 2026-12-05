/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/zones/PointTests.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api) only. These tests exercise
 * the internal Point/Zone types directly (same package); the public API uses the
 * library's Waypoint/Obstacle instead. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

public class PointTests {

    private static final double DELTA = 0.0001;

    /**
     * Arrange: Define two distinct points.
     * Act: Calculate the distance between them.
     * Assert: Verify the result against a known value (calculated manually or by a reference).
     */
    @Test
    public void calculateDistance_betweenTwoPoints_isCorrect() {
        // Arrange
        Point p1 = new Point(1.0, 1.0);
        Point p2 = new Point(4.0, 5.0);
        // Distance is sqrt((4-1)^2 + (5-1)^2) = sqrt(9 + 16) = sqrt(25) = 5.0

        // Act
        double distance = p1.distanceTo(p2);

        // Assert
        assertEquals(5.0, distance, DELTA);
    }

    /**
     * Arrange: Define two identical points.
     * Act: Calculate the distance between them.
     * Assert: Verify the distance is zero.
     */
    @Test
    public void calculateDistance_betweenSamePoints_isZero() {
        // Arrange
        Point p1 = new Point(10.5, -2.2);
        Point p2 = new Point(10.5, -2.2);

        // Act
        double distance = p1.distanceTo(p2);

        // Assert
        assertEquals(0.0, distance, DELTA);
    }
}
