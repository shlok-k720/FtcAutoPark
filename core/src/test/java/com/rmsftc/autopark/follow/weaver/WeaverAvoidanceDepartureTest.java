/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverAvoidanceDepartureTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;
import org.locationtech.jts.geom.Coordinate;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests the direction an avoidance route sets off in.
 */
public class WeaverAvoidanceDepartureTest {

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
    public void generate_destinationBehindBar_leavesAwayFromTheBar() {
        // Arrange: the straight line from start to end crosses the bar, so the route
        // has to go round one end of it. It must not set off along that line.
        Weaver.setConfig(new PathConfig().robotWidth(18).robotHeight(18).clearance(2));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(-40, 0, 0))
                .end(new Waypoint(0, 0, Double.NaN))
                .obstacles(bar());

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(actual.getPath(), bar(), Weaver.getConfig()));
        assertTrue(Math.abs(actual.getPath().getHeading(0.0)) > Math.PI / 4);
    }
}
