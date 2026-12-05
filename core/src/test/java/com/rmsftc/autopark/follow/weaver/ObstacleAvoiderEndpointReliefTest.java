/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/ObstacleAvoiderEndpointReliefTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests the clearance relief given to route endpoints near obstacles.
 */
public class ObstacleAvoiderEndpointReliefTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    private static PathConfig obstacleConfig() {
        return new PathConfig().robotWidth(16).robotHeight(16).clearance(2);
    }

    @Test
    public void generate_obstacleBesideStart_keepsFullClearanceFromOtherObstacles() {
        // Arrange
        Obstacle besideStart = Obstacle.circle(0, -9, 0.5);
        Obstacle midRoute = Obstacle.circle(30, 9.5, 1);
        Weaver.setConfig(obstacleConfig());
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(0, 0, 0)).end(new Waypoint(60, 0, Double.NaN)).obstacles(besideStart, midRoute);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, Collections.singletonList(midRoute), obstacleConfig()));
    }

    @Test
    public void generate_destinationInsideObstacle_stillAvoidsObstaclesOnTheWay() {
        // Arrange
        Obstacle onTheWay = Obstacle.circle(0, 0, 8);
        Obstacle aroundDestination = Obstacle.circle(60, 0, 3);
        Weaver.setConfig(obstacleConfig());
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(-60, 0, 0))
                .end(new Waypoint(60, 0, Double.NaN))
                .obstacles(onTheWay, aroundDestination);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, Collections.singletonList(onTheWay), obstacleConfig()));
    }

    @Test
    public void generate_routeBetweenSeveralObstacles_keepsFullClearance() {
        // Arrange: found by fuzzing. The old relief rules let the fitted curve through
        // with less than the required clearance.
        List<Obstacle> obstacles = Arrays.<Obstacle>asList(
                Obstacle.circle(47.9, 8.3, 7.5),
                Obstacle.circle(-39.2, -2.2, 8.9),
                Obstacle.circle(-2.5, -21.3, 7.8),
                Obstacle.circle(23.7, -38.3, 6.9),
                Obstacle.circle(-48.5, 25.0, 6.3));
        Weaver.setConfig(obstacleConfig());
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(20.08, 41.35, 0))
                .end(new Waypoint(-50.9, -24.37, Double.NaN))
                .obstacles(obstacles);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, obstacleConfig()));
    }

    @Test
    public void generate_startInsideOnePartOfACompositeObstacle_stillAvoidsTheOtherPart() {
        // Arrange
        Obstacle aroundStart = Obstacle.circle(0, 0, 3);
        Obstacle onTheWay = Obstacle.circle(30, 0, 5);
        Weaver.setConfig(obstacleConfig());
        // Marrow's test used one CompositeZone here; the port takes the same union
        // as two obstacles, which avoid() flattens the same way.
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .end(new Waypoint(60, 0, Double.NaN))
                .obstacles(aroundStart, onTheWay);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, Collections.singletonList(onTheWay), obstacleConfig()));
    }
}
