/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverCoincidentKeyPointTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests routes whose key points fall on top of each other.
 */
public class WeaverCoincidentKeyPointTest {

    private static final double EPS = 1e-6;

    /** Waypoint has no distanceTo; the ported tests measure distance this way. */
    private static double distance(Waypoint a, Waypoint b) {
        return Math.hypot(a.x - b.x, a.y - b.y);
    }

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    private static List<PathCurve> cubics(PathRoute route) {
        List<PathCurve> cubics = new ArrayList<>();

        for (PathCurve segment : route.getSegments()) {
            cubics.addAll(segment.toCubicSegments());
        }

        return cubics;
    }

    /**
     * Whether the robot, facing along the route, passes {@code target} through its
     * intake mouth: the target reaches the robot's lateral axis within half the
     * intake width of its centre.
     */
    private static boolean passesThroughIntake(PathRoute route, Waypoint target, double intakeWidth) {
        List<Waypoint> samples = route.sample(2000);
        double previousAlong = Double.NaN;

        // A target under the robot where it starts is already in the intake.
        if (distance(samples.get(0), target) < 1e-3) {
            return true;
        }

        for (int i = 1; i < samples.size(); i++) {
            Waypoint before = samples.get(i - 1);
            Waypoint here = samples.get(i);

            if (distance(before, here) < EPS) {
                continue;
            }

            double heading = Math.atan2(here.y - before.y, here.x - before.x);
            double relativeX = target.x - here.x;
            double relativeY = target.y - here.y;
            double along = relativeX * Math.cos(heading) + relativeY * Math.sin(heading);
            double lateral = -relativeX * Math.sin(heading) + relativeY * Math.cos(heading);
            boolean reached = Math.abs(along) < 1e-3 || (previousAlong > 0 && along <= 0);

            if (reached && Math.abs(lateral) <= intakeWidth / 2.0 + 1e-3) {
                return true;
            }

            previousAlong = along;
        }

        return false;
    }

    @Test
    public void generate_targetsSideBySide_hasNoZeroLengthSegment() {
        // Arrange
        Weaver.setConfig(new PathConfig().intakeWidth(13));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(0, 0, Math.PI / 2)).targets(new Waypoint(0, 30, Double.NaN), new Waypoint(4, 30, Double.NaN));

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        for (PathCurve cubic : cubics(actual)) {
            assertTrue(cubic.approxLength(20) > EPS, cubic.toString());
        }
        assertEquals(Math.PI / 2, actual.getHeading(actual.getSegmentCount()), 1e-3);
    }

    @Test
    public void generate_targetOnTheStart_hasNoZeroLengthSegment() {
        // Arrange
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .targets(new Waypoint(0, 0, Double.NaN), new Waypoint(30, 0, Double.NaN))
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert
        for (PathCurve cubic : cubics(actual)) {
            assertTrue(cubic.approxLength(20) > EPS, cubic.toString());
        }
    }

    @Test
    public void generate_secondTargetOnTheFirstCaptureCentre_stillCapturesTheFirst() {
        // Arrange: the intake offset puts the robot centre for the first target exactly
        // on the second target, which asks for a different heading.
        double intakeWidth = 10;
        Waypoint first = new Waypoint(10, 5, 0);
        Waypoint second = new Waypoint(10, 0, Math.PI / 2);
        Weaver.setConfig(new PathConfig().intakeWidth(intakeWidth).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(first, HeadingPolicy.LOCKED)
                .addTarget(second, HeadingPolicy.LOCKED)
                .ordered();

        // Act
        WeaverResult actual = builder.generate();

        // Assert
        assertTrue(passesThroughIntake(actual.getPath(), first, intakeWidth));
        assertEquals(Math.PI / 2, actual.getSegmentEndHeadingsRad().get(0), 1e-9);
    }
}
