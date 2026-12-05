/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverInputValidationTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import java.util.concurrent.TimeUnit;

/** Tests the input validation in Weaver, WeaverBuilder and PathConfig. */
public class WeaverInputValidationTest {

    /** Waypoint has no distanceTo; the ported tests measure distance this way. */
    private static double distance(Waypoint a, Waypoint b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    @Test
    public void setConfig_null_isRejected() {
        // Act and assert
        assertThrows(IllegalArgumentException.class, () -> Weaver.setConfig(null));
    }

    @Test
    public void addObstacle_null_isRejected() {
        // Arrange
        WeaverBuilder builder = Weaver.builder();

        // Act and assert
        assertThrows(IllegalArgumentException.class, () -> builder.addObstacle(null));
    }

    @Test
    public void obstacles_listContainingNull_isRejected() {
        // Arrange
        WeaverBuilder builder = Weaver.builder();
        List<Obstacle> obstacles = Arrays.asList(Obstacle.circle(5, 5, 2), null);

        // Act and assert
        assertThrows(IllegalArgumentException.class, () -> builder.obstacles(obstacles));
    }

    @Test
    public void obstacles_nullArray_clearsObstacles() {
        // Arrange
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .end(new Waypoint(30, 0, Double.NaN))
                .addObstacle(Obstacle.circle(15, 0, 3));

        // Act
        WeaverResult actual = builder.obstacles((Obstacle[]) null).generate();

        // Assert: nothing to avoid, so the route stays a straight line.
        assertTrue(
                WeaverGenerator.isPathClear(actual.getPath(), new ArrayList<Obstacle>(), new PathConfig().robotWidth(0)));
        assertEquals(0.0, actual.getPath().get(0.5).y, 1e-9);
    }

    @Test
    public void generate_nonFiniteTarget_isRejected() {
        // Arrange
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(0, 0, 0));

        // Act and assert
        assertThrows(IllegalArgumentException.class, () -> builder.addTarget(new Waypoint(Double.NaN, 5, Double.NaN)));
        assertThrows(IllegalArgumentException.class, () -> builder.addTarget(new Waypoint(5, Double.POSITIVE_INFINITY, Double.NaN)));
    }

    @Test
    public void start_nonFinite_isRejected() {
        // Arrange
        WeaverBuilder builder = Weaver.builder();

        // Act and assert
        assertThrows(IllegalArgumentException.class, () -> builder.start(new Waypoint(Double.NaN, 0, 0)));
        assertThrows(IllegalArgumentException.class, () -> builder.start(new Waypoint(0, 0, Double.POSITIVE_INFINITY)));
    }

    @Test
    public void end_nonFinite_isRejected() {
        // Arrange
        WeaverBuilder builder = Weaver.builder();

        // Act and assert
        assertThrows(IllegalArgumentException.class, () -> builder.end(new Waypoint(Double.NaN, 0, Double.NaN)));
    }

    @Test
    public void start_withoutHeading_isAccepted() {
        // Act
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, Double.NaN))
                .addTarget(new Waypoint(10, 0, Double.NaN))
                .generate();

        // Assert
        assertEquals(1, actual.getVisitedTargets().size());
    }

    @Test
    public void generate_targetsAndDestination_visitsTargetsThenEndsAtDestination() {
        // Arrange
        Waypoint destination = new Waypoint(60, 5, Double.NaN);

        // Act
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(10, 0, Double.NaN))
                .addTarget(new Waypoint(30, 10, Double.NaN))
                .end(destination)
                .generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
        assertTrue(actual.getUnvisitedTargets().isEmpty());
        assertTrue(distance(actual.getPath().getNormalized(1.0), destination) < 1e-6);
    }

    @Test
    public void generate_targetsAndDestination_keepsLockedDestinationHeading() {
        // Act
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(20, 0, Double.NaN))
                .end(new Waypoint(40, 10, Math.PI / 2), HeadingPolicy.LOCKED)
                .generate();

        // Assert
        assertEquals(Math.PI / 2, actual.getPath().getHeading(actual.getPath().getSegmentCount()), 1e-6);
    }

    @Test
    public void generate_nullConfig_isRejected() {
        // Act and assert
        assertThrows(
                IllegalArgumentException.class,
                () -> WeaverGenerator.generate(
                        new Waypoint(0, 0, 0), null, new ArrayList<Waypoint>(), new ArrayList<Obstacle>(), true, 0, null));
    }

    @Test
    public void config_nonFiniteValues_areRejected() {
        // Act and assert
        assertThrows(IllegalArgumentException.class, () -> new PathConfig().robotWidth(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new PathConfig().robotHeight(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class, () -> new PathConfig().intakeWidth(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new PathConfig().clearance(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new PathConfig().turnCostWeight(Double.NaN));
    }

    @Test
    public void config_defaultBruteForceOrderLimit_isWithinTheCap() {
        // Act and assert
        assertEquals(PathConfig.MAX_BRUTE_FORCE_ORDER_LIMIT, new PathConfig().getBruteForceOrderLimit());
    }

    @Test
    public void config_bruteForceOrderLimit_isClamped() {
        // Act
        PathConfig tooBig = new PathConfig().bruteForceOrderLimit(50);
        PathConfig negative = new PathConfig().bruteForceOrderLimit(-4);
        PathConfig fine = new PathConfig().bruteForceOrderLimit(5);

        // Assert
        assertEquals(PathConfig.MAX_BRUTE_FORCE_ORDER_LIMIT, tooBig.getBruteForceOrderLimit());
        assertEquals(0, negative.getBruteForceOrderLimit());
        assertEquals(5, fine.getBruteForceOrderLimit());
    }

    @Test
    @Timeout(value = 5000, unit = TimeUnit.MILLISECONDS)
    public void generate_hugeBruteForceLimit_doesNotHangOnLongTargetLists() {
        // Arrange: the limit is clamped to 7, so 12 targets use the greedy strategy.
        Weaver.setConfig(new PathConfig().bruteForceOrderLimit(12));
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(0, 0, 0));

        for (int i = 0; i < 12; i++) {
            builder.addTarget(new Waypoint(10 + (i * 37) % 100, 10 + (i * 53) % 100, Double.NaN));
        }

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(12, actual.getVisitedTargets().size());
    }
}
