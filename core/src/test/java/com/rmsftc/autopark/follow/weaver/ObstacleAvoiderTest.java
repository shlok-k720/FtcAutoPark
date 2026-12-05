/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/ObstacleAvoiderTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Tests {@link ObstacleAvoider} routing and smoothing against circle, polygon, and
 * composite obstacles.
 */
public class ObstacleAvoiderTest {

    private static final double EPS = 1e-6;

    // --- avoid ---

    @Test
    public void avoid_nullObstacles_returnsSamePath() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN));

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, null, new PathConfig());

        // Assert
        assertSame(route, actual);
    }

    @Test
    public void avoid_emptyObstacles_returnsSamePath() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN));

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, Collections.emptyList(), new PathConfig());

        // Assert
        assertSame(route, actual);
    }

    @Test
    public void avoid_circleObstacleOnPath_returnsObstacleClearPath() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(10, 10, Double.NaN), new Waypoint(30, 10, Double.NaN));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(20, 10, 3));
        PathConfig config = new PathConfig().robotWidth(0).robotHeight(0);

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, obstacles, config);

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, config, 200));
    }

    @Test
    public void avoid_polygonObstacleOnPath_returnsObstacleClearPath() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(72, 72, Double.NaN), new Waypoint(120, 72, Double.NaN));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.rect(96 - 12 / 2.0, 72 - 12 / 2.0, 96 + 12 / 2.0, 72 + 12 / 2.0));
        PathConfig config = new PathConfig().robotWidth(0).robotHeight(0);

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, obstacles, config);

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, config, 200));
    }

    @Test
    public void avoid_compositeObstacleOnPath_returnsObstacleClearPath() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(72, 72, Double.NaN), new Waypoint(120, 72, Double.NaN));
        // Marrow's test used one CompositeZone here; the port takes the same union as
        // two obstacles, which avoid() flattens the same way.
        List<Obstacle> obstacles = Arrays.asList(
                Obstacle.circle(92, 72, 4), Obstacle.rect(100 - 8 / 2.0, 72 - 8 / 2.0, 100 + 8 / 2.0, 72 + 8 / 2.0));
        PathConfig config = new PathConfig().robotWidth(0).robotHeight(0);

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, obstacles, config);

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, config, 200));
    }

    @Test
    public void avoid_multipleObstacles_returnsPathClearOfAll() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(72, 72, Double.NaN), new Waypoint(120, 72, Double.NaN));
        List<Obstacle> obstacles =
                Arrays.asList(Obstacle.circle(88, 72, 4), Obstacle.circle(104, 72, 4));
        PathConfig config = new PathConfig().robotWidth(0).robotHeight(0);

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, obstacles, config);

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, config, 300));
    }

    @Test
    public void avoid_obstacleOnPath_preservesRouteEndpoints() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(10, 10, Double.NaN), new Waypoint(30, 10, Double.NaN));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(20, 10, 3));

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, obstacles, new PathConfig());

        // Assert
        assertEquals(10.0, actual.get(0.0).x, EPS);
        assertEquals(10.0, actual.get(0.0).y, EPS);
        assertEquals(30.0, actual.get(1.0).x, EPS);
        assertEquals(10.0, actual.get(1.0).y, EPS);
    }

    @Test
    public void avoid_endpointInsideObstacle_preservesEndpoint() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(10, 10, Double.NaN), new Waypoint(20, 10, Double.NaN));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(20, 10, 5));

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, obstacles, new PathConfig());

        // Assert
        assertEquals(20.0, actual.get(1.0).x, EPS);
        assertEquals(10.0, actual.get(1.0).y, EPS);
    }

    @Test
    public void avoid_twoSegmentsObstacleOnSecondSegment_returnsTwoClearSegments() {
        // Arrange
        PathRoute route = new PathRoute(Arrays.asList(
                new PathCurve(Arrays.asList(new Waypoint(72, 72, Double.NaN), new Waypoint(96, 72, Double.NaN))),
                new PathCurve(Arrays.asList(new Waypoint(96, 72, Double.NaN), new Waypoint(120, 72, Double.NaN)))));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(112, 72, 3));
        PathConfig config = new PathConfig().robotWidth(2).robotHeight(2).clearance(1);

        // Act
        PathRoute actual = ObstacleAvoider.avoid(route, obstacles, config);

        // Assert
        assertEquals(2, actual.getSegments().size());
        assertTrue(WeaverGenerator.isPathClear(actual, obstacles, config, 200));
    }

    // --- smooth ---

    @Test
    public void smooth_straightCurve_preservesEndpointsAndHeading() {
        // Arrange
        PathRoute route = straightRoute(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN));

        // Act
        PathRoute actual = ObstacleAvoider.smooth(route);

        // Assert
        assertEquals(0.0, actual.get(0.0).x, EPS);
        assertEquals(0.0, actual.get(0.0).y, EPS);
        assertEquals(10.0, actual.get(1.0).x, EPS);
        assertEquals(0.0, actual.get(1.0).y, EPS);
        assertEquals(0.0, actual.getHeading(0.0), EPS);
        assertEquals(0.0, actual.getHeading(1.0), EPS);
    }

    @Test
    public void smooth_compositeCurve_passesThroughKeypoints() {
        // Arrange
        PathCurve composite = new PathCurve(Arrays.asList(
                new Waypoint(0, 0, Double.NaN),
                new Waypoint(3, 3, Double.NaN),
                new Waypoint(7, 7, Double.NaN),
                new Waypoint(10, 10, Double.NaN),
                new Waypoint(13, 7, Double.NaN),
                new Waypoint(17, 3, Double.NaN),
                new Waypoint(20, 0, Double.NaN)));
        PathRoute route = new PathRoute(Collections.singletonList(composite));

        // Act
        PathRoute actual = ObstacleAvoider.smooth(route);

        // Assert
        assertEquals(0.0, actual.get(0.0).x, EPS);
        assertEquals(0.0, actual.get(0.0).y, EPS);
        assertEquals(10.0, actual.get(0.5).x, EPS);
        assertEquals(10.0, actual.get(0.5).y, EPS);
        assertEquals(20.0, actual.get(1.0).x, EPS);
        assertEquals(0.0, actual.get(1.0).y, EPS);
    }

    @Test
    public void smooth_multipleSegments_returnsSameSegmentCount() {
        // Arrange
        PathRoute route = new PathRoute(Arrays.asList(
                new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN))),
                new PathCurve(Arrays.asList(new Waypoint(10, 0, Double.NaN), new Waypoint(20, 0, Double.NaN)))));

        // Act
        PathRoute actual = ObstacleAvoider.smooth(route);

        // Assert
        assertEquals(2, actual.getSegments().size());
        assertEquals(20.0, actual.get(2.0).x, EPS);
    }

    private static PathRoute straightRoute(Waypoint from, Waypoint to) {
        return new PathRoute(Collections.singletonList(new PathCurve(Arrays.asList(from, to))));
    }
}
