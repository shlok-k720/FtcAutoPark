/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/test/java/com/skeletonarmy/marrow/weaver/WeaverTurnaroundTest.java
 * Adapted for this port: JUnit 5 (org.junit.jupiter.api), Marrow Point -> library
 * Waypoint, Marrow Zone -> library Obstacle. See the main sources for the mapping.
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Tests routes whose key points ask for a turn the fitted curve has to turn tighter than a
 * robot can follow, and the packed targets that used to hand the fitter sub-inch spans.
 */
public class WeaverTurnaroundTest {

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
     * Returns the tightest turn the route makes, in inches: the smallest radius reached
     * anywhere along it, measured from how fast the direction of travel changes per inch.
     */
    private static double worstTurnRadius(PathRoute route) {
        int samples = 6000;
        double span = route.getSegmentCount();
        Waypoint previous = null;
        double previousHeading = Double.NaN;
        double worst = Double.MAX_VALUE;

        for (int i = 0; i <= samples; i++) {
            Waypoint point = route.get((double) i / samples * span);

            if (previous != null) {
                double travelled = distance(point, previous);

                if (travelled > 1e-9) {
                    double heading = Math.atan2(point.y - previous.y, point.x - previous.x);

                    if (!Double.isNaN(previousHeading)) {
                        double curvature = Math.abs(normalize(heading - previousHeading)) / travelled;

                        if (curvature > 1e-9) {
                            worst = Math.min(worst, 1.0 / curvature);
                        }
                    }

                    previousHeading = heading;
                }
            }

            previous = point;
        }

        return worst;
    }

    private static double normalize(double angle) {
        double normalized = angle % (2 * Math.PI);

        if (normalized > Math.PI) {
            normalized -= 2 * Math.PI;
        } else if (normalized <= -Math.PI) {
            normalized += 2 * Math.PI;
        }

        return normalized;
    }

    /** A compact clump of targets south of a robot facing north. */
    private static List<Waypoint> cluster() {
        return Arrays.asList(new Waypoint(24, 62, Double.NaN), new Waypoint(24.4, 61.7, Double.NaN), new Waypoint(23.7, 61.9, Double.NaN), new Waypoint(24.1, 62.3, Double.NaN));
    }

    private static WeaverResult generateFacingAway() {
        Weaver.setConfig(new PathConfig().intakeWidth(13.0).robotWidth(17.0).robotHeight(16.0));

        return Weaver.builder()
                .start(new Waypoint(24, 70, Math.toRadians(90.0)))
                .targets(cluster())
                .maxTargets(3)
                .build();
    }

    @Test
    public void generate_startFacingAway_turnsAroundOnARealArc() {
        // Arrange: the robot faces north with its targets behind it, which used to fit a
        // hook whose tangent flipped within a fraction of an inch.
        WeaverResult actual = generateFacingAway();

        // Act
        PathRoute route = actual.getPath();

        // Assert: the pose's own heading still shapes the path, and the turn it forces is
        // wide enough for the robot to follow.
        assertEquals(Math.PI / 2, route.getHeading(0.0), 1e-9);
        assertTrue(worstTurnRadius(route) >= 1.0, "worst turn " + worstTurnRadius(route));
    }

    @Test
    public void generate_startFacingTheTargets_leavesTheRouteAlone() {
        // Arrange: nothing to turn around, so no arc should be added to the route.
        Weaver.setConfig(new PathConfig().intakeWidth(13.0).robotWidth(17.0).robotHeight(16.0));
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(24, 70, Math.toRadians(-90.0)))
                .targets(cluster())
                .maxTargets(3)
                .build();

        // Act
        PathRoute route = actual.getPath();
        double direct = distance(route.get(0), route.get(route.getSegmentCount()));

        // Assert
        assertEquals(-Math.PI / 2, route.getHeading(0.0), 1e-9);
        assertTrue(route.approxLength(2000) < direct * 1.15, "length " + route.approxLength(2000) + " direct " + direct);
        assertTrue(worstTurnRadius(route) >= 1.0, "worst turn " + worstTurnRadius(route));
    }

    @Test
    public void generate_targetBehindTheRobotWithoutIntake_stillTurnsAround() {
        // Arrange: no intake to merge with, and a target directly behind the pose.
        Weaver.setConfig(new PathConfig().intakeWidth(0).robotWidth(17).robotHeight(16));
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(-30, 0, Double.NaN))
                .build();

        // Act
        PathRoute route = actual.getPath();

        // Assert: the route leaves along the requested heading, but never turns tighter
        // than the arc it was given room for.
        assertEquals(0.0, route.getHeading(0.0), 1e-9);
        assertTrue(worstTurnRadius(route) >= 1.0, "worst turn " + worstTurnRadius(route));
    }

    @Test
    public void generate_lockedFinalTargetReversed_turnsAroundOnARealArc() {
        // Arrange: the final target is only reachable from the far side of the robot.
        Weaver.setConfig(new PathConfig().intakeWidth(0).robotWidth(17).robotHeight(16));
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(30, 0, Math.toRadians(135)), HeadingPolicy.LOCKED)
                .ordered()
                .build();

        // Act
        PathRoute route = actual.getPath();

        // Assert: the arrival heading is honoured without collapsing the leg.
        assertEquals(Math.toRadians(135), route.getHeading(route.getSegmentCount()), 1e-6);
        assertTrue(worstTurnRadius(route) >= 1.0, "worst turn " + worstTurnRadius(route));
    }

    @Test
    public void generate_lockedInteriorTargetReversed_turnsAroundOnARealArc() {
        // Arrange: the first target is locked to an arrival the incoming leg opposes.
        Weaver.setConfig(new PathConfig().intakeWidth(0).robotWidth(17).robotHeight(16));
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(30, 0, Math.toRadians(135)), HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(30, 28, Double.NaN))
                .ordered()
                .build();

        // Act
        PathRoute route = actual.getPath();

        // Assert: the locked target keeps its heading and the leg into it is drivable.
        assertEquals(Math.toRadians(135), route.getHeading(1.0), 1e-6);
        assertTrue(worstTurnRadius(route) >= 1.0, "worst turn " + worstTurnRadius(route));
    }

    @Test
    public void generate_shortLegLockedTarget_keepsTheLockedHeading() {
        // Arrange: the leg after the locked target is too short for a turnaround, so the
        // old fallback overwrote the locked heading with the travel bearing.
        Weaver.setConfig(new PathConfig().intakeWidth(0).robotWidth(17).robotHeight(16));
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(-8, 0, Math.toRadians(90)), HeadingPolicy.LOCKED)
                .addTarget(new Waypoint(-10, 0, Double.NaN))
                .ordered()
                .build();

        // Act
        PathRoute route = actual.getPath();

        // Assert: the locked heading survives even though no arc fits after it.
        assertEquals(Math.toRadians(90), route.getHeading(1.0), 1e-6);
    }

    @Test
    public void generate_lockedAvoidanceDestinationReversed_turnsAroundOnARealArc() {
        // Arrange: a locked destination asks to arrive facing back the way the route came.
        Weaver.setConfig(new PathConfig().robotWidth(17).robotHeight(16));
        WeaverResult actual = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .end(new Waypoint(-30, 0, Math.PI), HeadingPolicy.LOCKED)
                .build();

        // Act
        PathRoute route = actual.getPath();

        // Assert: the route leaves and arrives on the requested headings without a hook.
        assertEquals(0.0, route.getHeading(0.0), 1e-9);
        assertEquals(Math.PI, route.getHeading(route.getSegmentCount()), 1e-6);
        assertTrue(worstTurnRadius(route) >= 1.0, "worst turn " + worstTurnRadius(route));
    }

    @Test
    public void getHeading_derivativeCollapsing_reportsTheDirectionOfTravel() {
        // Arrange: a curve whose derivative vanishes exactly at t = 0.5, where atan2(0, 0)
        // would hand a follower a heading of zero to swing to.
        PathCurve curve =
                new PathCurve(Arrays.asList(new Waypoint(0, 0, Double.NaN), new Waypoint(1, 1, Double.NaN), new Waypoint(2, -1, Double.NaN), new Waypoint(0, 0, Double.NaN)));

        // Act
        double actual = curve.getHeading(0.5);
        Waypoint before = curve.get(0.5 - 1e-3);
        Waypoint after = curve.get(0.5 + 1e-3);
        double direction = Math.atan2(after.y - before.y, after.x - before.x);

        // Assert
        assertTrue(!Double.isNaN(actual), "heading " + actual);
        assertEquals(direction, actual, 0.1);
    }

    @Test
    public void getHeading_stationaryCurve_reportsZero() {
        // Arrange: the idle route, a curve that does not move at all.
        PathCurve curve = new PathCurve(Arrays.asList(new Waypoint(5, 5, Double.NaN), new Waypoint(5, 5, Double.NaN)));

        // Act
        double actual = curve.getHeading(0.5);

        // Assert
        assertEquals(0.0, actual, EPS);
    }
}
