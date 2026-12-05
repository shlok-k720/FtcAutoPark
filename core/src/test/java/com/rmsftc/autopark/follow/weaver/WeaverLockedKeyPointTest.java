/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverLockedKeyPointTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests a locked target that sits exactly on a free target.
 */
public class WeaverLockedKeyPointTest {

    /** Waypoint has no distanceTo; the ported tests measure distance this way. */
    private static double distance(Waypoint a, Waypoint b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    @Test
    public void generate_lockedTargetOnAFreeTarget_stillPinsItsHeading() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).smoothing(false));
        Waypoint shared = new Waypoint(30, 10, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(shared, HeadingPolicy.FREE)
                .addTarget(new Waypoint(30, 10, Math.PI / 2), HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(60, 10, Double.NaN), HeadingPolicy.FREE)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert: the route splits at the shared point and arrives with the locked heading.
        boolean found = false;

        for (PathCurve segment : actual.getSegments()) {
            if (distance(segment.get(1.0), shared) < 1e-6) {
                found = true;
                assertEquals(Math.PI / 2, segment.getHeading(1.0), 1e-6);
            }
        }

        assertTrue(found, "no segment ends on the shared target");
    }

    @Test
    public void generate_coincidentLockedTargetsWithDifferentHeadings_useTheLastHeading() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(30, 10, 0), HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(30, 10, Math.PI / 2), HeadingPolicy.LOCKED)
                .ordered();

        // Act
        WeaverResult actual = builder.generate();

        // Assert: the route and the reported end heading agree on the last request.
        assertEquals(2, actual.getVisitedTargets().size());
        assertEquals(Math.PI / 2, actual.getPath().getHeading(actual.getPath().getSegmentCount()), 1e-6);
        assertEquals(Math.PI / 2, actual.getSegmentEndHeadingsRad().get(0), 1e-9);
    }

    @Test
    public void generate_coincidentLockedTargetsWithSameHeading_areAccepted() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(30, 10, Math.PI / 2), HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(30, 10, Math.PI / 2), HeadingPolicy.LOCKED)
                .ordered();

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
        assertEquals(Math.PI / 2, actual.getPath().getHeading(actual.getPath().getSegmentCount()), 1e-6);
    }

    @Test
    public void generate_lockedTargetAtStartWithDifferentHeading_isRejected() {
        // Arrange
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(10, 10, 0))
                .addTarget(new Waypoint(10, 10, Math.PI / 2), HeadingPolicy.LOCKED);

        // Act and assert
        assertThrows(IllegalArgumentException.class, builder::generate);
    }
}
