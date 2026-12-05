package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.follow.BallDetection;
import com.rmsftc.autopark.follow.IntakeBallPath;
import com.rmsftc.autopark.follow.IntakeBallPath.CameraMount;
import com.rmsftc.autopark.follow.IntakeBallPath.Tunables;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.SimplePathResult;
import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link IntakeBallPedroPath}: the through/adaptive Bézier
 * builders ported from the redesign's {@code IntakeBallPathTest}
 * (path-strategy test) plus the end-to-end core-result -> Pedro path checks.
 */
class IntakeBallPedroPathTest {
    private static final double EPS = 1e-6;

    private static Tunables tunables() {
        Tunables t = new Tunables();
        t.areaDistanceScale = 3.1;
        t.minConfidence = 0.35;
        t.minTargetArea = 0.005;
        t.minForwardDistanceInches = 1.0;
        t.maxForwardDistanceInches = 48.0;
        t.maxLateralOffsetInches = 10.0;
        t.mergeDistanceInches = 2.5;
        t.adaptiveHandleFraction = 1.0 / 3.0;
        t.curveThroughMaxTurnRadians = Math.toRadians(70);
        t.curveThroughMaxSpacingRatio = 1.8;
        t.scoreConfidenceWeight = 0.45;
        t.scoreAreaWeight = 0.35;
        t.scoreLateralWeight = 0.20;
        t.scoreTurnWeight = 0.90;
        t.scoreGapWeight = 0.01;
        t.ballRadiusInches = 1.4;
        t.intakeOffsetInches = 0.0;
        t.fieldMarginInches = 9.0;
        t.acceptLabels = null;
        return t;
    }

    /** Placeholder low intake-base mount (6 in up, pitched down 35 deg) — NOT measured. */
    private static CameraMount intakeMount() {
        return new CameraMount(6.0, 35.0, 0.0, 0.0);
    }

    private static BallDetection detection(double confidence, double targetArea,
                                           double targetXDegrees, double targetYDegrees) {
        return new BallDetection(confidence, targetArea, targetXDegrees, targetYDegrees);
    }

    private static List<Waypoint> waypoints(double... coords) {
        List<Waypoint> result = new java.util.ArrayList<>();
        for (int i = 0; i < coords.length; i += 2) {
            result.add(new Waypoint(coords[i], coords[i + 1], 0.0));
        }
        return result;
    }

    private static List<Pose> poses(double... coords) {
        List<Pose> result = new java.util.ArrayList<>();
        for (int i = 0; i < coords.length; i += 2) {
            result.add(new Pose(coords[i], coords[i + 1]));
        }
        return result;
    }

    @Test
    void pathStrategyChecksAndBuildersProduceExpectedPaths() {
        Tunables t = tunables();
        List<Waypoint> gentleWaypoints = waypoints(0.0, 0.0, 10.0, 0.0, 20.0, 2.0);
        List<Waypoint> sharpWaypoints = waypoints(0.0, 0.0, 10.0, 0.0, 10.0, 10.0);
        // Uneven BALL spacing (2 in, then 18 in): the long robot -> first
        // ball leg is 10 in and must not veto the curve on its own.
        List<Waypoint> unevenWaypoints = waypoints(0.0, 0.0, 10.0, 0.0, 12.0, 0.0, 30.0, 0.0);

        assertTrue(IntakeBallPedroPath.shouldUseThroughPath(gentleWaypoints, t));
        assertFalse(IntakeBallPedroPath.shouldUseThroughPath(sharpWaypoints, t));
        assertFalse(IntakeBallPedroPath.shouldUseThroughPath(unevenWaypoints, t));

        Path adaptive = IntakeBallPedroPath.buildAdaptiveHandlePath(
                poses(0.0, 0.0, 10.0, 0.0), t);
        assertNotNull(adaptive);
        assertEquals(1, adaptive.getSegments().size());
        assertEquals(10.0, adaptive.endPose().x(), EPS);
        assertEquals(0.0, adaptive.endPose().y(), EPS);
        assertEquals(10.0, adaptive.get(1.0).x(), EPS);

        assertNull(IntakeBallPedroPath.buildAdaptiveHandlePath(
                poses(0.0, 0.0, 0.0, 0.0), t));

        Path through = IntakeBallPedroPath.buildThroughPath(poses(0.0, 0.0, 10.0, 0.0, 20.0, 2.0));
        assertNotNull(through);
        assertEquals(1, through.getSegments().size());
        assertEquals(20.0, through.endPose().x(), EPS);
        assertEquals(2.0, through.endPose().y(), EPS);
        // The interpolating curve passes through the middle waypoint.
        double minDistanceToMiddle = Double.POSITIVE_INFINITY;
        for (int i = 0; i <= 100; i++) {
            Pose sample = through.get(i / 100.0);
            minDistanceToMiddle = Math.min(minDistanceToMiddle,
                    Math.hypot(sample.x() - 10.0, sample.y() - 0.0));
        }
        assertTrue(minDistanceToMiddle < 0.05);
    }

    @Test
    void builtPathStartsAndEndsAtTheResultWaypointsAndIsASingleSegment() {
        // Gentle geometry: the through branch runs.
        PathResult gentle = SimplePathResult.of(waypoints(0.0, 0.0, 10.0, 0.0, 20.0, 2.0));
        Path gentlePath = IntakeBallPedroPath.toPedroPath(gentle, tunables());
        assertNotNull(gentlePath);
        assertEquals(1, gentlePath.getSegments().size());
        assertEquals(0.0, gentlePath.get(0.0).x(), EPS);
        assertEquals(0.0, gentlePath.get(0.0).y(), EPS);
        assertEquals(20.0, gentlePath.endPose().x(), EPS);
        assertEquals(2.0, gentlePath.endPose().y(), EPS);

        // Sharp geometry: the adaptive branch runs, still one segment.
        PathResult sharp = SimplePathResult.of(waypoints(0.0, 0.0, 10.0, 0.0, 10.0, 10.0));
        Path sharpPath = IntakeBallPedroPath.toPedroPath(sharp, tunables());
        assertNotNull(sharpPath);
        assertEquals(1, sharpPath.getSegments().size());
        assertEquals(0.0, sharpPath.get(0.0).x(), EPS);
        assertEquals(0.0, sharpPath.get(0.0).y(), EPS);
        assertEquals(10.0, sharpPath.endPose().x(), EPS);
        assertEquals(10.0, sharpPath.endPose().y(), EPS);
    }

    @Test
    void generatedPathEndsAtTheLastBallAndBrakesOnce() {
        Waypoint robot = new Waypoint(40, 10, 0);
        // Two balls at different forward distances (ty differs), so neither
        // dedupes the other: 6.57 in ahead dead-on, 3.22 in ahead 5 deg left.
        List<BallDetection> detections = Arrays.asList(
                detection(90, 40, 0, 0),
                detection(90, 36, -5, -20));
        PathResult result = IntakeBallPath.generateIntakePath(robot, detections, intakeMount(), 2, tunables());
        assertFalse(result.getPath().isEmpty());
        Path path = IntakeBallPedroPath.toPedroPath(result, tunables());
        assertNotNull(path);
        // One segment: Foresight brakes once, at the final endpoint.
        assertEquals(1, path.getSegments().size());
        // Start at the robot, end near the last ball's field pose.
        assertEquals(40.0, path.get(0.0).x(), EPS);
        assertEquals(10.0, path.get(0.0).y(), EPS);
        Pose end = path.endPose();
        List<Waypoint> coreWaypoints = result.getPath();
        Waypoint lastWaypoint = coreWaypoints.get(coreWaypoints.size() - 1);
        assertEquals(lastWaypoint.x, end.x(), EPS);
        assertEquals(lastWaypoint.y, end.y(), EPS);
    }

    @Test
    void emptyOrSingleWaypointResultThrows() {
        assertThrows(IllegalArgumentException.class, () ->
                IntakeBallPedroPath.toPedroPath(SimplePathResult.empty(), tunables()));
        assertThrows(IllegalArgumentException.class, () ->
                IntakeBallPedroPath.toPedroPath(
                        SimplePathResult.of(Collections.singletonList(new Waypoint(24.0, 24.0, 0.0))),
                        tunables()));
        assertThrows(IllegalArgumentException.class, () ->
                IntakeBallPedroPath.toPedroPath(null, tunables()));
    }
}
