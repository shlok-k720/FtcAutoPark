/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverSweepGroupingTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests which targets are merged into one intake sweep.
 */
public class WeaverSweepGroupingTest {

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

    /** Index of the first route sample close enough to {@code target}. */
    private static int firstReach(PathRoute route, Waypoint target) {
        List<Waypoint> samples = route.sample(2000);

        for (int i = 0; i < samples.size(); i++) {
            if (distance(samples.get(i), target) <= 0.5) {
                return i;
            }
        }

        return -1;
    }

    @Test
    public void generate_targetsOnOppositeSides_reachesFirstTargetBeforeSecond() {
        // Arrange
        Waypoint ahead = new Waypoint(50, 0, Double.NaN);
        Waypoint behind = new Waypoint(-50, 0, Double.NaN);
        Weaver.setConfig(new PathConfig().intakeWidth(10).smoothing(false));
        WeaverBuilder builder = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .targets(ahead, behind)
                .ordered();

        // Act
        PathRoute actual = builder.generate().getPath();

        // Assert: the sweep runs ahead first, then behind. The route turns around before
        // the first stop because the merged sweep heads back west.
        int aheadIndex = firstReach(actual, ahead);
        int behindIndex = firstReach(actual, behind);
        assertTrue(aheadIndex >= 0, "ahead=" + aheadIndex + " behind=" + behindIndex);
        assertTrue(behindIndex > aheadIndex, "ahead=" + aheadIndex + " behind=" + behindIndex);
    }

    @Test
    public void generate_orderedTargetBackAlongTheLine_isNotMergedIntoTheSweep() {
        // Arrange
        Waypoint far = new Waypoint(40, 0, Double.NaN);
        Waypoint near = new Waypoint(20, 0, Double.NaN);
        Weaver.setConfig(new PathConfig().intakeWidth(10).smoothing(false));
        WeaverBuilder builder =
                Weaver.builder().start(new Waypoint(0, 0, 0)).targets(far, near).ordered();

        // Act
        WeaverResult actual = builder.generate();

        // Assert: the key points follow the visited order, far first.
        assertEquals(Arrays.asList(far, near), actual.getVisitedTargets());
        assertEquals(40.0, cubics(actual.getPath()).get(0).get(1.0).x, EPS);
    }
}
