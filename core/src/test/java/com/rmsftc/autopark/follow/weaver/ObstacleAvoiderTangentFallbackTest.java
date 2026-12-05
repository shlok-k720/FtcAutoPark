/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/ObstacleAvoiderTangentFallbackTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;
import org.locationtech.jts.geom.Coordinate;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests routes whose end tangents cannot be kept clear.
 */
public class ObstacleAvoiderTangentFallbackTest {

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    /** A 1 x 38.8 in bar, 24 in left of the origin, running along Y. */
    private static List<Obstacle> bar() {
        return Collections.<Obstacle>singletonList(Obstacle.polygon(
                new Coordinate(-25, -19.4),
                new Coordinate(-24, -19.4),
                new Coordinate(-24, 19.4),
                new Coordinate(-25, 19.4)));
    }

    @Test
    public void generate_facingBarWithTargetBehindIt_turnsAndRoutesClear() {
        // Arrange: the robot faces the bar 15 in away with the target beyond it.
        // Leaving along its heading, the turn away would swing a corner into the bar,
        // but it has room to turn on the spot first.
        Weaver.setConfig(new PathConfig().robotWidth(18).robotHeight(18).clearance(2));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(-40, 0, 0))
                .addTarget(new Waypoint(0, 0, Double.NaN))
                .obstacles(bar());

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual.getPath(), bar(), Weaver.getConfig()));
    }

    @Test
    public void isTurnClear_cornerSwingsPastAWallBetweenSamples_isNotClear() {
        // Arrange: a 20 x 2 robot turning from 3 to 7 degrees, 10.548 in from a wall.
        // Both ends keep the 0.5 in clearance; part way through, at 5.7 degrees, the
        // corner reaches 10.05 + 0.5 in toward the wall.
        // Note: isTurnClear is package-private and takes the internal Point/Zone
        // types, so this test uses them directly; the rest of the file uses the
        // public Waypoint/Obstacle API.
        List<Zone> wall = Collections.<Zone>singletonList(
                new PolygonZone(new Point(10.548, -50), new Point(20, -50), new Point(20, 50), new Point(10.548, 50)));
        PathConfig config = new PathConfig().robotWidth(20).robotHeight(2).clearance(0.5);

        // Act
        boolean actual =
                ObstacleAvoider.isTurnClear(new Point(0, 0), Math.toRadians(3), Math.toRadians(7), wall, config);

        // Assert
        assertFalse(actual);
    }

    @Test
    public void isTurnClear_wallBeyondTheHalfDiagonal_isClear() {
        // Arrange
        List<Zone> wall = Collections.<Zone>singletonList(
                new PolygonZone(new Point(10.6, -50), new Point(20, -50), new Point(20, 50), new Point(10.6, 50)));
        PathConfig config = new PathConfig().robotWidth(20).robotHeight(2).clearance(0.5);

        // Act
        boolean actual =
                ObstacleAvoider.isTurnClear(new Point(0, 0), Math.toRadians(3), Math.toRadians(7), wall, config);

        // Assert
        assertTrue(actual);
    }

    @Test
    public void generate_noRoomToTurnOnTheSpot_keepsTheStartTangent() {
        // Arrange: a long, thin robot in a dead-end slot just wider than it is, facing
        // the closed end, with its target out of the open end behind it. The closed end
        // is too close to move toward, so no route keeps the start heading, and turning
        // round on the spot would hit the slot walls.
        List<Obstacle> slot = Arrays.<Obstacle>asList(
                Obstacle.polygon(new Coordinate(-60, 2), new Coordinate(-20, 2), new Coordinate(-20, 30), new Coordinate(-60, 30)),
                Obstacle.polygon(new Coordinate(-60, -30), new Coordinate(-20, -30), new Coordinate(-20, -2), new Coordinate(-60, -2)),
                Obstacle.polygon(new Coordinate(-29, -2), new Coordinate(-25, -2), new Coordinate(-25, 2), new Coordinate(-29, 2)));
        Weaver.setConfig(new PathConfig().robotWidth(20).robotHeight(2).clearance(0.5));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(-40, 0, 0))
                .addTarget(new Waypoint(-80, 0, Double.NaN))
                .obstacles(slot);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(0.0, actual.getPath().getHeading(0.0), 1e-6);
    }
}
