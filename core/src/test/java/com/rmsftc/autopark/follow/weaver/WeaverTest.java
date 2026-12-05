/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import com.rmsftc.autopark.util.Obstacle;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests the public weaver surface: global configuration, builder validation,
 * destination (avoidance) mode, intake mode, blocked-target handling, and the
 * {@link WeaverGenerator} clearance/capture helpers.
 */
public class WeaverTest {

    private static final double EPS = 1e-6;
    private static final double START_X = 72;
    private static final double START_Y = 72;

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    // --- Global configuration ---

    @Test
    public void getConfig_defaults_returnsDefaultConfig() {
        // Arrange & Act
        PathConfig actual = Weaver.getConfig();

        // Assert
        assertNotNull(actual);
        assertEquals(0.0, actual.getIntakeWidth(), EPS);
    }

    @Test
    public void setConfig_customConfig_replacesGlobalConfig() {
        // Arrange
        PathConfig custom = new PathConfig().intakeWidth(99);

        // Act
        Weaver.setConfig(custom);

        // Assert
        assertSame(custom, Weaver.getConfig());
        assertEquals(99.0, Weaver.getConfig().getIntakeWidth(), EPS);
    }

    @Test
    public void resetToDefaults_afterCustomConfig_restoresDefaultConfig() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(99));

        // Act
        Weaver.resetToDefaults();

        // Assert
        assertEquals(0.0, Weaver.getConfig().getIntakeWidth(), EPS);
    }

    // --- Builder argument validation ---

    @Test
    public void generate_startMissing_throwsIllegalStateException() {
        // Arrange
        WeaverBuilder builder = Weaver.builder().addTarget(new Waypoint(START_X + 20, START_Y, Double.NaN));

        // Act
        IllegalStateException actual = assertThrows(IllegalStateException.class, builder::generate);

        // Assert
        assertEquals("Start Point is required", actual.getMessage());
    }

    @Test
    public void generate_noTargetsOrDestination_throwsIllegalStateException() {
        // Arrange
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(START_X, START_Y, 0));

        // Act
        IllegalStateException actual = assertThrows(IllegalStateException.class, builder::generate);

        // Assert
        assertEquals("Either targets or a destination must be set", actual.getMessage());
    }

    // --- Pure avoidance (destination) mode ---

    @Test
    public void generate_destinationOnly_returnsPathEndingAtDestination() {
        // Arrange
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(10, 10, 0)).end(new Waypoint(30, 10, Double.NaN));

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(1, actual.getSegments().size());
        assertEquals(30.0, actual.getPath().get(1.0).x, EPS);
        assertEquals(10.0, actual.getPath().get(1.0).y, EPS);
    }

    @Test
    public void generate_destinationOnly_returnsEndHeadingAlongTravel() {
        // Arrange
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(10, 10, 0)).end(new Waypoint(30, 10, Double.NaN));

        // Act
        List<Double> actualHeadings = builder.generate().getSegmentEndHeadingsRad();

        // Assert
        assertEquals(Collections.singletonList(0.0), actualHeadings);
    }

    @Test
    public void generate_destinationWithObstacle_returnsObstacleClearPath() {
        // Arrange
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(20, 10, 3));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(10, 10, Double.NaN)).end(new Waypoint(30, 10, Double.NaN)).addObstacle(obstacles.get(0));

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertTrue(WeaverGenerator.isPathClear(
                actual, obstacles, Weaver.getConfig().getClearance(), 200));
    }

    // --- Intake mode ---

    @Test
    public void generate_singleTarget_endsAtTarget() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Waypoint target = new Waypoint(START_X + 20, START_Y, Double.NaN);
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(START_X, START_Y, 0)).addTarget(target);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(target.x, actual.get(1.0).x, EPS);
        assertEquals(target.y, actual.get(1.0).y, EPS);
    }

    @Test
    public void generate_multipleTargets_reordersToEndAtFurthestTarget() {
        // Arrange
        Waypoint far = new Waypoint(START_X + 50, START_Y, Double.NaN);
        Waypoint near = new Waypoint(START_X + 10, START_Y, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(far)
                .addTarget(near);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(far.x, actual.get(1.0).x, EPS);
    }

    @Test
    public void generate_orderedTargets_endsAtLastAddedTarget() {
        // Arrange
        Waypoint far = new Waypoint(START_X + 50, START_Y, Double.NaN);
        Waypoint near = new Waypoint(START_X + 10, START_Y, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(far)
                .addTarget(near)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(near.x, actual.get(1.0).x, EPS);
    }

    @Test
    public void generate_zeroWidth_passesThroughEveryTarget() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Waypoint first = new Waypoint(START_X + 20, START_Y + 5, Double.NaN);
        Waypoint second = new Waypoint(START_X + 50, START_Y - 5, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(first)
                .addTarget(second)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(first.x, actual.get(0.5).x, EPS);
        assertEquals(first.y, actual.get(0.5).y, EPS);
        assertEquals(second.x, actual.get(1.0).x, EPS);
        assertEquals(second.y, actual.get(1.0).y, EPS);
    }

    @Test
    public void generate_wideIntake_clustersPerpendicularTargets_keepsPathStraight() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(18));
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(START_X + 20, START_Y, Double.NaN),
                new Waypoint(START_X + 40, START_Y - 5, Double.NaN),
                new Waypoint(START_X + 40, START_Y + 5, Double.NaN));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(START_Y, actual.get(0.25).y, 1e-3);
        assertEquals(START_Y, actual.get(0.5).y, 1e-3);
        assertEquals(START_Y, actual.get(0.75).y, 1e-3);
        assertEquals(START_Y, actual.get(1.0).y, 1e-3);
    }

    @Test
    public void generate_wideIntake_lateralPairAhead_keepsPathStraight() {
        // Arrange: two targets side by side within the intake, off the start line. They
        // should be swept in one straight pass rather than split into a hook.
        Weaver.setConfig(new PathConfig().intakeWidth(18));
        List<Waypoint> targets = Arrays.asList(new Waypoint(START_X + 40, START_Y - 8, Double.NaN), new Waypoint(START_X + 40, START_Y + 8, Double.NaN));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(START_X + 40, actual.get(1.0).x, 1e-3);
        assertEquals(START_Y, actual.get(0.25).y, 1e-3);
        assertEquals(START_Y, actual.get(0.5).y, 1e-3);
        assertEquals(START_Y, actual.get(1.0).y, 1e-3);
    }

    @Test
    public void generate_wideIntake_sameSideCluster_keepsPathStraight() {
        // Arrange: two targets on the same side of the start line, within the intake.
        // They should sweep together without the path overshooting past them.
        Weaver.setConfig(new PathConfig().intakeWidth(18));
        List<Waypoint> targets =
                Arrays.asList(new Waypoint(START_X + 40, START_Y - 15, Double.NaN), new Waypoint(START_X + 40, START_Y - 5, Double.NaN));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert: the pass ends between the two targets, and never runs past them.
        assertEquals(START_X + 40, actual.get(1.0).x, 1e-3);
        assertEquals(START_Y - 10, actual.get(1.0).y, 1e-3);

        for (Waypoint sample : actual.sample(200)) {
            assertTrue(sample.x <= START_X + 40 + 1e-3, sample.toString());
        }
    }

    @Test
    public void generate_wideIntake_manyClusteredTargets_keepsPathStraight() {
        // Arrange: a loose cluster of targets, all within the intake, in jumbled order.
        // They should still be swept in one pass rather than split into hooks.
        Weaver.setConfig(new PathConfig().intakeWidth(18));
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(START_X + 40, START_Y - 4, Double.NaN),
                new Waypoint(START_X + 42, START_Y + 2, Double.NaN),
                new Waypoint(START_X + 38, START_Y - 2, Double.NaN),
                new Waypoint(START_X + 41, START_Y + 4, Double.NaN),
                new Waypoint(START_X + 39, START_Y + 1, Double.NaN),
                new Waypoint(START_X + 43, START_Y - 1, Double.NaN),
                new Waypoint(START_X + 37, START_Y + 3, Double.NaN),
                new Waypoint(START_X + 40, START_Y - 3, Double.NaN),
                new Waypoint(START_X + 42, START_Y - 4, Double.NaN),
                new Waypoint(START_X + 44, START_Y, Double.NaN));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert: one pass that reaches the far side and never runs back toward the start.
        assertEquals(START_X + 44, actual.get(1.0).x, 0.5);

        double previousX = -Double.MAX_VALUE;

        for (Waypoint sample : actual.sample(300)) {
            assertTrue(sample.x <= START_X + 44.5, sample.toString());
            assertTrue(sample.x >= previousX - 1e-3, sample.toString());
            previousX = sample.x;
        }
    }

    @Test
    public void generate_wideIntake_columnLongerThanIntake_sweepsInOneStraightPass() {
        // Arrange: a column longer than the intake, reached from the side. The robot
        // should run up the column in one pass, not sweep across it in slices.
        Weaver.setConfig(new PathConfig().intakeWidth(18));
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(START_X + 40, START_Y - 12, Double.NaN),
                new Waypoint(START_X + 40, START_Y - 9, Double.NaN),
                new Waypoint(START_X + 40, START_Y - 6, Double.NaN),
                new Waypoint(START_X + 40, START_Y - 3, Double.NaN),
                new Waypoint(START_X + 40, START_Y, Double.NaN),
                new Waypoint(START_X + 40, START_Y + 3, Double.NaN),
                new Waypoint(START_X + 40, START_Y + 6, Double.NaN),
                new Waypoint(START_X + 40, START_Y + 9, Double.NaN),
                new Waypoint(START_X + 40, START_Y + 12, Double.NaN));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert: the pass ends up the column, at the far target.
        assertEquals(START_X + 40, actual.get(1.0).x, 1e-3);
        assertEquals(START_Y + 12, actual.get(1.0).y, 1e-3);
    }

    @Test
    public void generate_wideIntake_manyJitteredTargetsWithReordering_keepsPathStraight() {
        // Arrange: more than the brute-force order limit, along a line with jitter,
        // within the intake, with reordering on (the default). Turn-cost ordering would
        // otherwise visit them out and back; the whole row should sweep in one pass.
        Weaver.setConfig(new PathConfig().intakeWidth(18));
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(START_X + 40, START_Y, Double.NaN),
                new Waypoint(START_X + 45, START_Y + 1, Double.NaN),
                new Waypoint(START_X + 50, START_Y - 1, Double.NaN),
                new Waypoint(START_X + 55, START_Y + 2, Double.NaN),
                new Waypoint(START_X + 60, START_Y - 2, Double.NaN),
                new Waypoint(START_X + 65, START_Y + 1, Double.NaN),
                new Waypoint(START_X + 70, START_Y - 1, Double.NaN),
                new Waypoint(START_X + 75, START_Y, Double.NaN),
                new Waypoint(START_X + 80, START_Y + 2, Double.NaN),
                new Waypoint(START_X + 85, START_Y - 1, Double.NaN));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(START_X, START_Y, 0)).targets(targets);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert: the pass runs out to the far target and never doubles back.
        assertTrue(actual.get(1.0).x > START_X + 83);

        double previousX = -Double.MAX_VALUE;

        for (Waypoint sample : actual.sample(300)) {
            assertTrue(sample.x >= previousX - 1e-3, sample.toString());
            previousX = sample.x;
        }
    }

    @Test
    public void generate_wideIntake_clumpPlusFarTargets_sweepsTheClumpTogether() {
        // Arrange: a dense clump with two distant targets. Waypoint-to-point ordering would
        // thread a far target through the clump; the clump should stay one sweep.
        Weaver.setConfig(new PathConfig().intakeWidth(22));
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(72, 96, Double.NaN),
                new Waypoint(120, 48, Double.NaN),
                new Waypoint(46.49, 56.29, Double.NaN),
                new Waypoint(50.56, 61.65, Double.NaN),
                new Waypoint(49.63, 66.82, Double.NaN),
                new Waypoint(53.7, 76.25, Double.NaN),
                new Waypoint(49.45, 71.63, Double.NaN),
                new Waypoint(39.28, 66.27, Double.NaN),
                new Waypoint(54.99, 69.23, Double.NaN),
                new Waypoint(45.2, 63.68, Double.NaN),
                new Waypoint(45.94, 73.11, Double.NaN),
                new Waypoint(54.99, 74.77, Double.NaN),
                new Waypoint(48.15, 69.23, Double.NaN),
                new Waypoint(51.3, 68.67, Double.NaN),
                new Waypoint(51.48, 69.41, Double.NaN),
                new Waypoint(51.3, 72.92, Double.NaN),
                new Waypoint(47.41, 69.78, Double.NaN),
                new Waypoint(43.72, 62.94, Double.NaN),
                new Waypoint(46.12, 62.2, Double.NaN),
                new Waypoint(53.33, 64.42, Double.NaN),
                new Waypoint(54.44, 71.08, Double.NaN),
                new Waypoint(56.1, 76.07, Double.NaN),
                new Waypoint(54.25, 78.47, Double.NaN));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(START_X - 48, START_Y - 48, 0)).targets(targets);

        // Act
        List<Waypoint> visited = builder.generate().getVisitedTargets();

        // Assert: no clump target is visited after a distant one.
        int lastClump = -1;
        int firstFar = visited.size();

        for (int i = 0; i < visited.size(); i++) {
            if (visited.get(i).x > 70) {
                firstFar = Math.min(firstFar, i);
            } else {
                lastClump = Math.max(lastClump, i);
            }
        }

        assertTrue(lastClump < firstFar, "clump split around a far target");
    }

    @Test
    public void generate_wideIntake_separateTargets_solvesCapturePoints() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(18));
        Waypoint first = new Waypoint(START_X + 40, START_Y - 30, Double.NaN);
        Waypoint second = new Waypoint(START_X + 80, START_Y + 30, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(first)
                .addTarget(second)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(second.x, actual.get(1.0).x, EPS);
        assertEquals(second.y, actual.get(1.0).y, EPS);
    }

    // --- Blocked targets ---

    @Test
    public void generate_allTargetsBlocked_returnsIdlePathAtStart() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Obstacle obstacle = Obstacle.circle(START_X + 30, START_Y, 8);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(new Waypoint(START_X + 30, START_Y, Double.NaN))
                .ordered()
                .addObstacle(obstacle);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(START_X, actual.getPath().get(1.0).x, EPS);
        assertEquals(START_Y, actual.getPath().get(1.0).y, EPS);
        assertEquals(Collections.singletonList(0.0), actual.getSegmentEndHeadingsRad());
    }

    @Test
    public void generate_allTargetsBlocked_reportsSkippedTargets() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Obstacle obstacle = Obstacle.circle(START_X + 30, START_Y, 8);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(new Waypoint(START_X + 30, START_Y, Double.NaN))
                .ordered()
                .addObstacle(obstacle);

        // Act
        int actual = builder.generate().getUnvisitedTargets().size();

        // Assert
        assertEquals(1, actual);
    }

    @Test
    public void generate_someTargetsBlocked_reportsSkippedTargets() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Obstacle obstacle = Obstacle.circle(START_X + 30, START_Y, 8);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(new Waypoint(START_X + 30, START_Y, Double.NaN))
                .addTarget(new Waypoint(START_X + 60, START_Y, Double.NaN))
                .addObstacle(obstacle);

        // Act
        int actual = builder.generate().getUnvisitedTargets().size();

        // Assert
        assertEquals(1, actual);
    }

    @Test
    public void generate_blockedTargetExclusionDisabled_reportsNoSkippedTargets() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).excludeBlockedTargets(false));
        Obstacle obstacle = Obstacle.circle(START_X + 30, START_Y, 8);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(new Waypoint(START_X + 30, START_Y, Double.NaN))
                .ordered()
                .addObstacle(obstacle);

        // Act
        int actual = builder.generate().getUnvisitedTargets().size();

        // Assert
        assertEquals(0, actual);
    }

    @Test
    public void generate_destinationMode_reportsNoSkippedTargets() {
        // Arrange
        WeaverBuilder builder = Weaver.builder().start(new Waypoint(10, 10, 0)).end(new Waypoint(30, 10, Double.NaN));

        // Act
        int actual = builder.generate().getUnvisitedTargets().size();

        // Assert
        assertEquals(0, actual);
    }

    @Test
    public void generate_blockedTargetExclusionDisabled_reachesBlockedTarget() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).excludeBlockedTargets(false));
        Obstacle obstacle = Obstacle.circle(START_X + 30, START_Y, 8);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(new Waypoint(START_X + 30, START_Y, Double.NaN))
                .ordered()
                .addObstacle(obstacle);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(START_X + 30, actual.get(1.0).x, EPS);
        assertEquals(START_Y, actual.get(1.0).y, EPS);
    }

    @Test
    public void generate_someTargetsBlocked_reachesFreeTarget() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Obstacle obstacle = Obstacle.circle(START_X + 30, START_Y, 8);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(new Waypoint(START_X + 30, START_Y, Double.NaN))
                .addTarget(new Waypoint(START_X + 60, START_Y, Double.NaN))
                .addObstacle(obstacle);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(START_X + 60, actual.get(1.0).x, EPS);
        assertEquals(START_Y, actual.get(1.0).y, EPS);
    }

    // --- Builder collection replacement ---

    @Test
    public void builderTargets_replacesPreviouslyAddedTargets() {
        // Arrange
        Waypoint discarded = new Waypoint(START_X + 50, START_Y, Double.NaN);
        Waypoint kept = new Waypoint(START_X + 20, START_Y, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .addTarget(discarded)
                .targets(Collections.singletonList(kept))
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(kept.x, actual.get(1.0).x, EPS);
    }

    @Test
    public void builderObstacles_replacesPreviouslyAddedObstacles() {
        // Arrange
        Obstacle discarded = Obstacle.circle(20, 10, 3);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(10, 10, Double.NaN))
                .end(new Waypoint(30, 10, Double.NaN))
                .addObstacle(discarded)
                .obstacles(Collections.<Obstacle>emptyList());

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(20.0, actual.get(0.5).x, EPS);
        assertEquals(10.0, actual.get(0.5).y, EPS);
    }

    // --- isCapturedByIntake ---

    @Test
    public void isCapturedByIntake_withinIntakeWidth_returnsTrue() {
        // Arrange
        Waypoint robotCenter = new Waypoint(0, 0, Double.NaN);
        Waypoint target = new Waypoint(0, 1, Double.NaN);

        // Act
        boolean actual = WeaverGenerator.isCapturedByIntake(robotCenter, 0, 4, target);

        // Assert
        assertTrue(actual);
    }

    @Test
    public void isCapturedByIntake_atExactHalfWidth_returnsTrue() {
        // Arrange
        Waypoint robotCenter = new Waypoint(0, 0, Double.NaN);
        Waypoint target = new Waypoint(0, 2, Double.NaN);

        // Act
        boolean actual = WeaverGenerator.isCapturedByIntake(robotCenter, 0, 4, target);

        // Assert
        assertTrue(actual);
    }

    @Test
    public void isCapturedByIntake_beyondIntakeWidth_returnsFalse() {
        // Arrange
        Waypoint robotCenter = new Waypoint(0, 0, Double.NaN);
        Waypoint target = new Waypoint(0, 3, Double.NaN);

        // Act
        boolean actual = WeaverGenerator.isCapturedByIntake(robotCenter, 0, 4, target);

        // Assert
        assertFalse(actual);
    }

    @Test
    public void isCapturedByIntake_alongHeadingAxis_returnsFalse() {
        // Arrange
        Waypoint robotCenter = new Waypoint(0, 0, Double.NaN);
        Waypoint target = new Waypoint(1, 0, Double.NaN);

        // Act
        boolean actual = WeaverGenerator.isCapturedByIntake(robotCenter, 0, 4, target);

        // Assert
        assertFalse(actual);
    }

    // --- isPathClear ---

    @Test
    public void isPathClear_routeClearOfObstacle_returnsTrue() {
        // Arrange
        PathRoute route = new PathRoute(
                Collections.singletonList(new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)))));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(5, 10, 1));

        // Act
        boolean actual = WeaverGenerator.isPathClear(route, obstacles, 0.5, 50);

        // Assert
        assertTrue(actual);
    }

    @Test
    public void isPathClear_routeThroughObstacle_returnsFalse() {
        // Arrange
        PathRoute route = new PathRoute(
                Collections.singletonList(new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)))));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(5, 0, 1));

        // Act
        boolean actual = WeaverGenerator.isPathClear(route, obstacles, 0.5, 50);

        // Assert
        assertFalse(actual);
    }

    @Test
    public void isPathClear_curveWithRobotFootprintViolatingClearance_returnsFalse() {
        // Arrange
        PathCurve curve = new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(5, 0.9, 0.1));

        // Act
        boolean actual = WeaverGenerator.isPathClear(curve, obstacles, 0.5, 3.0, 1.0, 50);

        // Assert
        assertFalse(actual);
    }

    @Test
    public void isPathClear_noObstacles_returnsTrue() {
        // Arrange
        PathCurve curve = new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)));

        // Act
        boolean actual = WeaverGenerator.isPathClear(curve, Collections.<Obstacle>emptyList(), 1.0, 10);

        // Assert
        assertTrue(actual);
    }

    @Test
    public void isPathClear_withPathConfig_returnsCorrectResult() {
        // Arrange
        PathRoute route = new PathRoute(
                Collections.singletonList(new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)))));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(5, 0, 1));
        PathConfig config = new PathConfig().clearance(0.5).robotWidth(0).robotHeight(0);

        // Act & Assert
        assertFalse(WeaverGenerator.isPathClear(route, obstacles, config, 50));
        assertFalse(WeaverGenerator.isPathClear(route, obstacles, config));
    }

    @Test
    public void isPathClear_curveWithPathConfig_returnsCorrectResult() {
        // Arrange
        PathCurve curve = new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(5, 10, 1));
        PathConfig config = new PathConfig().clearance(0.5).robotWidth(0).robotHeight(0);

        // Act & Assert
        assertTrue(WeaverGenerator.isPathClear(curve, obstacles, config, 50));
        assertTrue(WeaverGenerator.isPathClear(curve, obstacles, config));
    }

    @Test
    public void isCapturedByIntake_withPathConfig_returnsCorrectResult() {
        // Arrange
        Waypoint center = new Waypoint(0, 0, Double.NaN);
        Waypoint target = new Waypoint(0, 5, Double.NaN);
        PathConfig config = new PathConfig().intakeWidth(12.0);

        // Act & Assert
        assertTrue(WeaverGenerator.isCapturedByIntake(center, 0, config, target));

        Weaver.setConfig(config);
        assertTrue(WeaverGenerator.isCapturedByIntake(center, 0, Weaver.getConfig(), target));
        Weaver.resetToDefaults();
    }

    @Test
    public void isPathClear_usingPathConfig_returnsCorrectResult() {
        // Arrange
        PathRoute route = new PathRoute(
                Collections.singletonList(new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)))));
        PathCurve curve = new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(10, 0, Double.NaN)));
        List<Obstacle> obstacles = Collections.singletonList(Obstacle.circle(5, 10, 1));
        PathConfig config = new PathConfig().clearance(0.5).robotWidth(0).robotHeight(0);

        // Act & Assert
        assertTrue(WeaverGenerator.isPathClear(route, obstacles, config));
        assertTrue(WeaverGenerator.isPathClear(curve, obstacles, config));
        assertTrue(WeaverGenerator.isPathClear(route, obstacles, config, 50));
        assertTrue(WeaverGenerator.isPathClear(curve, obstacles, config, 50));
    }

    // --- Smoothing toggle ---

    @Test
    public void generate_smoothingDisabled_endsAtTarget() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0).smoothing(false));
        Waypoint target = new Waypoint(START_X + 20, START_Y, Double.NaN);
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(START_X, START_Y, 0)).addTarget(target);

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        assertEquals(target.x, actual.get(1.0).x, EPS);
        assertEquals(target.y, actual.get(1.0).y, EPS);
    }

    // --- Max target limit ---

    @Test
    public void generate_maxTargets_visitsOnlyTheLimit() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(START_X + 20, START_Y, Double.NaN),
                new Waypoint(START_X + 40, START_Y, Double.NaN),
                new Waypoint(START_X + 60, START_Y, Double.NaN),
                new Waypoint(START_X + 80, START_Y, Double.NaN));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .maxTargets(2);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
        assertEquals(2, actual.getUnvisitedTargets().size());
    }

    @Test
    public void generate_maxTargets_picksClosestTargetsForShortestPath() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Waypoint nearFirst = new Waypoint(START_X + 10, START_Y, Double.NaN);
        Waypoint nearSecond = new Waypoint(START_X + 20, START_Y, Double.NaN);
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(START_X + 200, START_Y, Double.NaN), nearFirst, new Waypoint(START_X + 210, START_Y, Double.NaN), nearSecond);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .maxTargets(2);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
        assertSame(nearFirst, actual.getVisitedTargets().get(0));
        assertSame(nearSecond, actual.getVisitedTargets().get(1));
    }

    @Test
    public void generate_maxTargets_skipsBlockedAndKeepsReachable() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Obstacle obstacle = Obstacle.circle(START_X + 30, START_Y, 8);
        Waypoint blocked = new Waypoint(START_X + 30, START_Y, Double.NaN);
        Waypoint reachableFirst = new Waypoint(START_X + 80, START_Y + 30, Double.NaN);
        Waypoint reachableSecond = new Waypoint(START_X + 80, START_Y - 30, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(Arrays.asList(blocked, reachableFirst, reachableSecond))
                .maxTargets(2)
                .addObstacle(obstacle);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
        assertFalse(actual.getVisitedTargets().contains(blocked));
        assertEquals(1, actual.getUnvisitedTargets().size());
    }

    @Test
    public void generate_orderedWithMaxTargets_takesFirstReachableTargets() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        Waypoint first = new Waypoint(START_X + 20, START_Y, Double.NaN);
        Waypoint second = new Waypoint(START_X + 40, START_Y, Double.NaN);
        Waypoint third = new Waypoint(START_X + 60, START_Y, Double.NaN);
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(Arrays.asList(first, second, third))
                .maxTargets(2)
                .ordered();

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
        assertSame(first, actual.getVisitedTargets().get(0));
        assertSame(second, actual.getVisitedTargets().get(1));
    }

    @Test
    public void generate_withoutMaxTargets_visitsEveryTarget() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(START_X + 20, START_Y, Double.NaN), new Waypoint(START_X + 40, START_Y, Double.NaN), new Waypoint(START_X + 60, START_Y, Double.NaN));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(START_X, START_Y, 0)).targets(targets);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(3, actual.getVisitedTargets().size());
        assertEquals(0, actual.getUnvisitedTargets().size());
    }

    @Test
    public void generate_maxTargetsAboveTargetCount_visitsEveryTarget() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(0));
        List<Waypoint> targets = Arrays.asList(new Waypoint(START_X + 20, START_Y, Double.NaN), new Waypoint(START_X + 40, START_Y, Double.NaN));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(START_X, START_Y, 0))
                .targets(targets)
                .maxTargets(5);

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertEquals(2, actual.getVisitedTargets().size());
        assertEquals(0, actual.getUnvisitedTargets().size());
    }
}
