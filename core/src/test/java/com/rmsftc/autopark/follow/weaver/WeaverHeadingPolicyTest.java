/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverHeadingPolicyTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests the explicit free and locked target heading policies.
 */
public class WeaverHeadingPolicyTest {

    private static final double EPS = 1e-6;

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    @Test
    public void generate_unmarkedTargetHeading_isFree() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).smoothing(false));
        Waypoint target = new Waypoint(30, 0, Math.PI / 2);
        List<Waypoint> expected = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(target.x, target.y, Double.NaN))
                .generate()
                .getPath()
                .getSegments()
                .get(0)
                .getControlPoints();

        // Act
        WeaverResult actual =
                Weaver.builder().start(new Waypoint(0, 0, 0)).addTarget(target).generate();

        // Assert
        List<Waypoint> actualPoints = actual.getPath().getSegments().get(0).getControlPoints();
        assertEquals(expected.size(), actualPoints.size());

        for (int i = 0; i < expected.size(); i++) {
            assertEquals(expected.get(i).x, actualPoints.get(i).x, EPS);
            assertEquals(expected.get(i).y, actualPoints.get(i).y, EPS);
        }

        assertEquals(0.0, actual.getSegmentEndHeadingsRad().get(0), EPS);
    }

    @Test
    public void generate_lockedTarget_pinsItsHeading() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).smoothing(false));
        Waypoint target = new Waypoint(30, 0, Math.PI / 2);

        // Act
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(target, HeadingPolicy.LOCKED)
                .generate();

        // Assert
        assertEquals(Math.PI / 2, actual.getSegmentEndHeadingsRad().get(0), EPS);
        assertEquals(Math.PI / 2, actual.getPath().getHeading(actual.getPath().getSegmentCount()), EPS);
    }

    @Test
    public void generate_lockedInteriorTarget_survivesSmoothing() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Waypoint first = new Waypoint(10, 10, Math.PI / 2);

        // Act
        PathRoute actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(first, HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(30, 10, Double.NaN), HeadingPolicy.FREE)
                .ordered()
                .generate()
                .getPath();

        // Assert
        assertEquals(2, actual.getSegmentCount());
        assertEquals(Math.PI / 2, actual.getHeading(1.0), EPS);
    }

    @Test
    public void generate_defaultLockedPolicy_appliesToTargets() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).smoothing(false));

        // Act
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .defaultHeadingPolicy(HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(30, 0, Math.PI / 2))
                .generate();

        // Assert
        assertEquals(Math.PI / 2, actual.getSegmentEndHeadingsRad().get(0), EPS);
    }

    @Test
    public void generate_lockedDestination_pinsEndHeading() {
        // Arrange
        Weaver.setConfig(new PathConfig());

        // Act
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .end(new Waypoint(30, 10, Math.PI / 2), HeadingPolicy.LOCKED)
                .generate();

        // Assert
        assertEquals(Math.PI / 2, actual.getSegmentEndHeadingsRad().get(0), EPS);
        assertEquals(Math.PI / 2, actual.getPath().getHeading(1.0), EPS);
    }

    @Test
    public void generate_lockedTargetWithoutHeading_throws() {
        // Act and assert
        assertThrows(
                IllegalArgumentException.class,
                () -> Weaver.builder().start(new Waypoint(0, 0, 0)).addTarget(new Waypoint(30, 0, Double.NaN), HeadingPolicy.LOCKED));
    }
}
