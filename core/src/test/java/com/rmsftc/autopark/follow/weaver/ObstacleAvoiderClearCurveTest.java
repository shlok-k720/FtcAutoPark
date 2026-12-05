/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/ObstacleAvoiderClearCurveTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests that a curve already clear of obstacles is kept as it is.
 */
public class ObstacleAvoiderClearCurveTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    private static PathConfig obstacleConfig() {
        return new PathConfig().robotWidth(16).robotHeight(16).clearance(2);
    }

    @Test
    public void generate_farObstacleWithoutSmoothing_keepsTheUnobstructedCurve() {
        // Arrange
        Weaver.setConfig(obstacleConfig().smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .targets(new Waypoint(30, 0, Math.PI / 2), new Waypoint(30, 40, Double.NaN))
                .ordered();
        List<Waypoint> expected = builder.generate().getPath().getSegments().get(0).getControlPoints();

        // Act
        builder.addObstacle(Obstacle.circle(-60, -60, 3));
        List<Waypoint> actual = builder.generate().getPath().getSegments().get(0).getControlPoints();

        // Assert
        assertEquals(expected.size(), actual.size());
        for (int i = 0; i < expected.size(); i++) {
            assertEquals(expected.get(i).x, actual.get(i).x, 1e-9);
            assertEquals(expected.get(i).y, actual.get(i).y, 1e-9);
        }
    }
}
