/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverSweepPlacementTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests where consecutive intake sweeps are placed.
 */
public class WeaverSweepPlacementTest {

    private static final double EPS = 1e-6;

    /** Waypoint has no distanceTo; the ported tests measure distance this way. */
    private static double distance(Waypoint a, Waypoint b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    /**
     * Whether the robot, facing along the route, passes {@code target} through its
     * intake mouth: the target crosses the robot's lateral axis within half the
     * intake width of its centre.
     */
    private static boolean passesThroughIntake(PathRoute route, Waypoint target, double intakeWidth) {
        List<Waypoint> samples = route.sample(2000);
        double previousAlong = Double.NaN;

        for (int i = 0; i < samples.size() - 1; i++) {
            Waypoint here = samples.get(i);
            Waypoint next = samples.get(i + 1);

            if (distance(here, next) < EPS) {
                continue;
            }

            double heading = Math.atan2(next.y - here.y, next.x - here.x);
            double relativeX = target.x - here.x;
            double relativeY = target.y - here.y;
            double along = relativeX * Math.cos(heading) + relativeY * Math.sin(heading);
            double lateral = -relativeX * Math.sin(heading) + relativeY * Math.cos(heading);
            boolean crossed = Math.abs(along) < 1e-3 || (previousAlong > 0 && along <= 0);

            if (crossed && Math.abs(lateral) <= intakeWidth / 2.0 + 1e-3) {
                return true;
            }

            previousAlong = along;
        }

        Waypoint end = samples.get(samples.size() - 1);
        return distance(end, target) < 1e-3;
    }

    @Test
    public void generate_sweepAfterSweep_passesEveryTargetThroughTheIntake() {
        // Arrange
        double intakeWidth = 10;
        List<Waypoint> targets =
                Arrays.asList(new Waypoint(50, 0, Double.NaN), new Waypoint(100, 0, Double.NaN), new Waypoint(100, 50, Double.NaN), new Waypoint(111, 55.5, Double.NaN));
        Weaver.setConfig(new PathConfig().intakeWidth(intakeWidth).smoothing(false));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(0, 0, 0)).targets(targets).ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        for (Waypoint target : targets) {
            assertTrue(passesThroughIntake(actual, target, intakeWidth), target.toString());
        }
    }

    @Test
    public void generate_sweepStartingOnAHeadedTarget_runsTowardTheNextTarget() {
        // Arrange: the sweep of (10, 0) and (30, 0) starts on the first target, which
        // the robot reaches facing pi/2.
        double intakeWidth = 10;
        List<Waypoint> targets = Arrays.asList(new Waypoint(10, 0, Math.PI / 2), new Waypoint(10, 0, Double.NaN), new Waypoint(30, 0, Double.NaN));
        Weaver.setConfig(new PathConfig().intakeWidth(intakeWidth).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(targets.get(0), HeadingPolicy.LOCKED)
                .addTarget(targets.get(1), HeadingPolicy.FREE)
                .addTarget(targets.get(2), HeadingPolicy.FREE)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        for (Waypoint target : targets) {
            assertTrue(passesThroughIntake(actual, target, intakeWidth), target.toString());
        }
    }

    @Test
    public void generate_sweepStartingOnTheStart_runsTowardTheNextTarget() {
        // Arrange: the robot faces pi/2, but the sweep runs along X.
        double intakeWidth = 13;
        List<Waypoint> targets = Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(20, 0, Double.NaN));
        Weaver.setConfig(new PathConfig().intakeWidth(intakeWidth).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, Math.PI / 2))
                .targets(targets)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        for (Waypoint target : targets) {
            assertTrue(passesThroughIntake(actual, target, intakeWidth), target.toString());
        }
    }
}
