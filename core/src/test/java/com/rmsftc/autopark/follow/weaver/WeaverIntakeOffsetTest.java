/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverIntakeOffsetTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests that sideways intake offsets keep the robot clear of obstacles.
 */
public class WeaverIntakeOffsetTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    private static PathConfig obstacleConfig() {
        return new PathConfig().robotWidth(16).robotHeight(16).clearance(2);
    }

    @Test
    public void generate_intakeOffsetTowardObstacle_keepsRobotClear() {
        // Arrange: lining the intake up with the first target would shift the robot
        // centre about 4 in toward the circle, to about (40.5, 1.0), where the footprint
        // overlaps the circle.
        List<Obstacle> obstacles = Collections.<Obstacle>singletonList(Obstacle.circle(40, -15, 9));
        Weaver.setConfig(obstacleConfig().intakeWidth(8));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .targets(new Waypoint(40, 5, Double.NaN), new Waypoint(80, 0, Double.NaN))
                .obstacles(obstacles)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, obstacleConfig()));
    }

    @Test
    public void generate_mergedSweepOffsetTowardObstacle_keepsRobotClear() {
        // Arrange: sweeping both targets in one pass would put the robot centre at
        // (40, 4), into the circle's clearance.
        List<Obstacle> obstacles = Collections.<Obstacle>singletonList(Obstacle.circle(40, 15, 2));
        Weaver.setConfig(obstacleConfig().intakeWidth(8));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .targets(new Waypoint(40, 0, Double.NaN), new Waypoint(80, 8, Double.NaN))
                .obstacles(obstacles)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, obstacleConfig()));
    }
}
