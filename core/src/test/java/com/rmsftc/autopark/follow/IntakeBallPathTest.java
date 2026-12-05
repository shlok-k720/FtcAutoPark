package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.follow.IntakeBallPath.CameraMount;
import com.rmsftc.autopark.follow.IntakeBallPath.Tunables;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Unit tests for the core intake planner, adapted from the redesign's
 * {@code IntakeBallPathTest}. All tunables live here, in the test — the test
 * builds its own {@link Tunables} and sets the values it depends on, so the
 * numbers under test are visible in this file.
 *
 * <p>Adaptations vs the redesign tests: the planner returns a
 * {@link PathResult} (empty, never null) instead of a Pedro {@code Path} or
 * null, so null assertions become empty-result assertions and end-pose
 * assertions read the last waypoint; {@code Pose} is replaced by
 * {@link Waypoint} throughout. Two redesign tests are NOT here: the
 * through/adaptive builder test (those builders live in the FTC module,
 * {@code IntakeBallPedroPathTest}) and the Limelight
 * {@code DetectorResult} adapter test (the adapter needs the FTC SDK's
 * Limelight types, which the Pedro-free core does not depend on).
 */
class IntakeBallPathTest {
    private static final double EPS = 1e-6;

    /**
     * The test's copy of the tuning. Defaults are the v1 numbers except
     * where the correctness analysis proved them wrong: the area scale
     * (18.0 -> 3.1) and the gap weight (0.04 -> 0.01).
     */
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
        t.ballRadiusInches = 1.4; // Pollen ball diameter 2.8 in.
        t.intakeOffsetInches = 0.0;
        t.fieldMarginInches = 9.0;
        t.acceptLabels = null;
        return t;
    }

    /** Lens on the floor, level: the trig branch is dead, so the area fallback runs. */
    private static CameraMount floorMount() {
        return new CameraMount(0.0, 0.0, 0.0, 0.0);
    }

    /** Lens exactly at ball-centre height: heightDelta is 0, so the trig branch is dead. */
    private static CameraMount heightMatchedMount() {
        return new CameraMount(1.4, 35.0, 0.0, 0.0);
    }

    /**
     * Placeholder low intake-base mount (6 in up, pitched down 35 deg) for
     * the physical-sign tests. These are NOT measured values — measure the
     * real mount and update this fixture before trusting any distance it
     * produces on the robot.
     */
    private static CameraMount intakeMount() {
        return new CameraMount(6.0, 35.0, 0.0, 0.0);
    }

    private static BallDetection detection(double confidence, double targetArea,
                                           double targetXDegrees, double targetYDegrees) {
        return new BallDetection(confidence, targetArea, targetXDegrees, targetYDegrees);
    }

    private static Waypoint waypoint(double x, double y) {
        return new Waypoint(x, y, 0.0);
    }

    private static Waypoint waypoint(double x, double y, double heading) {
        return new Waypoint(x, y, heading);
    }

    @Test
    void publicGeneratorReturnsEmptyResultForEmptyInputs() {
        Waypoint robot = new Waypoint(0.0, 0.0, 0.0);
        Tunables t = tunables();
        CameraMount mount = intakeMount();
        assertTrue(IntakeBallPath.generateIntakePath(null, null, null, 0, null).getPath().isEmpty());
        assertTrue(IntakeBallPath.generateIntakePath(robot, null, mount, 2, t).getPath().isEmpty());
        assertTrue(IntakeBallPath.generateIntakePath(robot, Collections.emptyList(), mount, 2, t).getPath().isEmpty());
        assertTrue(IntakeBallPath.generateIntakePath(robot,
                Collections.singletonList(detection(90, 40, 0, 0)), mount, 0, t).getPath().isEmpty());
        assertTrue(IntakeBallPath.generateIntakePath(robot,
                Collections.singletonList(detection(90, 40, 0, 0)), null, 2, t).getPath().isEmpty());
        assertTrue(IntakeBallPath.generateIntakePath(robot,
                Collections.singletonList(detection(90, 40, 0, 0)), mount, 2, null).getPath().isEmpty());
    }

    @Test
    void publicGeneratorReturnsEmptyResultWhenAllDetectionsFilterOut() {
        Waypoint robot = new Waypoint(40, 10, 0);
        // Confidence below the floor: nothing survives.
        assertTrue(IntakeBallPath.generateIntakePath(robot,
                Collections.singletonList(detection(20, 50, 0, 0)),
                intakeMount(), 2, tunables()).getPath().isEmpty());
    }

    @Test
    void publicGeneratorDoesNotMutateTheCallersDetectionList() {
        Waypoint robot = new Waypoint(40, 10, 0);
        List<BallDetection> input = new ArrayList<>(Arrays.asList(
                detection(80, 25, 7, 0),
                detection(99, 40, 0, 0),
                detection(90, 36, 0, 0)));
        List<BallDetection> before = new ArrayList<>(input);
        assertFalse(IntakeBallPath.generateIntakePath(robot, input, intakeMount(), 2, tunables())
                .getPath().isEmpty());
        assertEquals(before, input);
    }

    @Test
    void estimateForwardDistanceUsesTyFirstAndFallsBackToArea() {
        Tunables t = tunables();
        // Pitched-down intake mount, ball dead ahead: trig path, not fallback.
        // heightDelta = 6.0 - 1.4 = 4.6; depression = 35 deg;
        // 4.6 / tan(35 deg) = 6.57 in.
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0)),
                IntakeBallPath.estimateForwardDistanceInches(0.0, 0.25, intakeMount(), t), EPS);
        // Ball 15 in ahead: ty = 35 - atan(4.6 / 15) = 17.94 deg.
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0 - 17.94)),
                IntakeBallPath.estimateForwardDistanceInches(17.94, 0.25, intakeMount(), t), EPS);
        // Lens at ball height: trig is degenerate, so the calibrated area
        // scale answers instead: 3.1 / sqrt(0.25) = 6.2 in.
        assertEquals(3.1 / Math.sqrt(0.25),
                IntakeBallPath.estimateForwardDistanceInches(0.0, 0.25, heightMatchedMount(), t), EPS);
        // Lens on the floor: heightDelta is negative, so the area fallback
        // answers: 3.1 / sqrt(0.09) = 10.33 in.
        assertEquals(3.1 / Math.sqrt(0.09),
                IntakeBallPath.estimateForwardDistanceInches(-10.0, 0.09, floorMount(), t), EPS);
    }

    @Test
    void buildCandidatesFiltersDuplicatesAndSortsByForwardDistance() {
        // Intake mount: forwards come from the pitch trig, not the area
        // fallback (v1's test ran entirely through the fallback with the
        // wrong 18.0 scale and asserted fallback values).
        List<BallDetection> detections = Arrays.asList(
                detection(90.0, 36.0, 0.0, 17.94),   // 15.0 in ahead, dead-on
                detection(99.0, 40.0, 0.0, 25.67),   // 28.0 in ahead, dead-on
                detection(80.0, 25.0, 7.0, 10.0),    // 9.87 in ahead, 7 deg right
                detection(20.0, 50.0, 0.0, 0.0),     // confidence: filtered
                detection(90.0, 25.0, 30.0, 17.94),  // 15.0 in ahead, 30 deg right
                detection(88.0, 34.0, 0.0, 17.5)     // 14.6 in ahead: duplicate of the first
        );

        List<IntakeBallPath.DetectionCandidate> candidates =
                IntakeBallPath.buildCandidates(waypoint(0.0, 0.0), detections, intakeMount(), tunables());

        assertEquals(4, candidates.size());
        assertEquals(4.6 / Math.tan(Math.toRadians(25.0)), candidates.get(0).forwardDistance, EPS);
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0 - 17.94)), candidates.get(1).forwardDistance, EPS);
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0 - 17.94)), candidates.get(2).forwardDistance, EPS);
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0 - 25.67)), candidates.get(3).forwardDistance, EPS);
        // tx > 0 is the ball's RIGHT side: in the robot frame positive
        // lateral is left, so these are negative (v1 pinned the positive
        // value in its own InvertedFTC frame).
        assertEquals(-(4.6 / Math.tan(Math.toRadians(25.0))) * Math.tan(Math.toRadians(7.0)),
                candidates.get(0).lateralOffset, EPS);
        assertEquals(0.0, candidates.get(1).lateralOffset, EPS);
        assertEquals(-(4.6 / Math.tan(Math.toRadians(35.0 - 17.94))) * Math.tan(Math.toRadians(30.0)),
                candidates.get(2).lateralOffset, EPS);
        // The farthest ball out-scores the nearest one (higher confidence).
        assertTrue(candidates.get(3).qualityScore > candidates.get(0).qualityScore);
    }

    @Test
    void buildCandidatesEnforcesDetectionAndDistanceBounds() {
        List<IntakeBallPath.DetectionCandidate> candidates = IntakeBallPath.buildCandidates(
                waypoint(0.0, 0.0),
                Arrays.asList(
                        detection(35.0, 15.0, 0.0, 0.0),   // kept: exactly on both floors
                        detection(34.99, 40.0, 0.0, 0.0),  // confidence below floor
                        detection(90.0, 14.99, 0.0, 0.0),  // area below floor
                        detection(90.0, 40.0, 0.0, 80.0),  // ty above the boresight: no floor hit
                        detection(90.0, 40.0, 0.0, 34.0),  // 1 deg depression -> ~263 in: too far
                        detection(90.0, 40.0, 90.0, 0.0),  // 90 deg sideways: too far lateral
                        detection(90.0, 40.0, 0.0, -50.0)  // 85 deg depression -> 0.40 in: too close
                ),
                intakeMount(),
                tunables()
        );

        assertEquals(1, candidates.size());
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0)), candidates.get(0).forwardDistance, EPS);
        assertTrue(Double.isFinite(candidates.get(0).fieldPose.x));
        assertTrue(Double.isFinite(candidates.get(0).fieldPose.y));
    }

    @Test
    void lateralSignPutsRightSideBallsOnTheRobotsRight() {
        // Robot at (40, 10) facing east (+x). A ball with tx = +7 deg is on
        // the robot's right, i.e. south: its field y must be BELOW 10.
        // tx = -7 deg is the mirror: field y must be ABOVE 10.
        Tunables t = tunables();
        List<IntakeBallPath.DetectionCandidate> right = IntakeBallPath.buildCandidates(
                new Waypoint(40, 10, 0), Collections.singletonList(detection(90, 40, 7, 0)),
                intakeMount(), t);
        List<IntakeBallPath.DetectionCandidate> left = IntakeBallPath.buildCandidates(
                new Waypoint(40, 10, 0), Collections.singletonList(detection(90, 40, -7, 0)),
                intakeMount(), t);
        assertEquals(1, right.size());
        assertEquals(1, left.size());
        assertTrue(right.get(0).fieldPose.y < 10.0);
        assertTrue(left.get(0).fieldPose.y > 10.0);
        assertEquals(right.get(0).fieldPose.x, left.get(0).fieldPose.x, EPS);
        // And the forward distance is the same either way.
        assertEquals(right.get(0).forwardDistance, left.get(0).forwardDistance, EPS);
    }

    @Test
    void lensOffsetShiftsTheBallIntoRobotCentreTerms() {
        Tunables t = tunables();
        CameraMount centreLens = new CameraMount(6.0, 35.0, 0.0, 0.0);
        CameraMount frontLens = new CameraMount(6.0, 35.0, 8.0, 0.0);
        Waypoint robot = new Waypoint(40, 40, 0);
        BallDetection ball = detection(90, 40, 0, 0);
        List<IntakeBallPath.DetectionCandidate> centre = IntakeBallPath.buildCandidates(
                robot, Collections.singletonList(ball), centreLens, t);
        List<IntakeBallPath.DetectionCandidate> front = IntakeBallPath.buildCandidates(
                robot, Collections.singletonList(ball), frontLens, t);
        assertEquals(1, centre.size());
        assertEquals(1, front.size());
        double lensForward = 4.6 / Math.tan(Math.toRadians(35.0));
        assertEquals(40.0 + lensForward, centre.get(0).fieldPose.x, EPS);
        // The lens sits 8 in ahead of the centre, so the same ball is 8 in
        // further from the centre.
        assertEquals(40.0 + 8.0 + lensForward, front.get(0).fieldPose.x, EPS);
        assertEquals(centre.get(0).forwardDistance + 8.0, front.get(0).forwardDistance, EPS);
    }

    @Test
    void nonFiniteDetectorFieldsAreRejected() {
        Tunables t = tunables();
        Waypoint robot = new Waypoint(40, 10, 0);
        List<BallDetection> detections = Arrays.asList(
                new BallDetection(Double.NaN, 40, 0, 0),
                new BallDetection(90, Double.NaN, 0, 0),
                new BallDetection(90, 40, Double.NaN, 0),
                new BallDetection(90, 40, 0, Double.NaN),
                detection(90, 40, 0, 0));
        List<IntakeBallPath.DetectionCandidate> candidates =
                IntakeBallPath.buildCandidates(robot, detections, intakeMount(), t);
        assertEquals(1, candidates.size());
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0)), candidates.get(0).forwardDistance, EPS);
    }

    @Test
    void labelFilterRejectsNonPollenDetectionsWhenConfigured() {
        Tunables t = tunables();
        t.acceptLabels = new HashSet<>(Arrays.asList("pollen"));
        Waypoint robot = new Waypoint(40, 10, 0);
        List<BallDetection> detections = Arrays.asList(
                new BallDetection(90, 40, 0, 0, "pollen"),
                new BallDetection(99, 40, 0, 10, "nectar"),
                new BallDetection(90, 40, 0, 20));
        List<IntakeBallPath.DetectionCandidate> candidates =
                IntakeBallPath.buildCandidates(robot, detections, intakeMount(), t);
        assertEquals(1, candidates.size());
        // The nectar ball (bigger, higher confidence) would have out-scored
        // pollen and been projected with the wrong radius.
        assertEquals(4.6 / Math.tan(Math.toRadians(35.0)), candidates.get(0).forwardDistance, EPS);
        // With no label filter, all three are accepted.
        assertEquals(3, IntakeBallPath.buildCandidates(robot, detections, intakeMount(), tunables()).size());
    }

    @Test
    void sequenceSelectionBalancesQualityWithTurnAndGapPenalties() {
        Tunables t = tunables();
        IntakeBallPath.DetectionCandidate candidateA =
                new IntakeBallPath.DetectionCandidate(waypoint(12.0, 0.0), 12.0, 0.0, 0.60);
        IntakeBallPath.DetectionCandidate candidateB =
                new IntakeBallPath.DetectionCandidate(waypoint(24.0, 1.0), 24.0, 1.0, 0.55);
        IntakeBallPath.DetectionCandidate candidateC =
                new IntakeBallPath.DetectionCandidate(waypoint(25.0, 8.0), 25.0, 8.0, 0.95);

        List<IntakeBallPath.DetectionCandidate> chosen = IntakeBallPath.selectBestSequence(
                Arrays.asList(candidateA, candidateB, candidateC), 2, t);
        assertEquals(2, chosen.size());
        assertEquals(12.0, chosen.get(0).forwardDistance, EPS);
        assertEquals(24.0, chosen.get(1).forwardDistance, EPS);

        assertTrue(IntakeBallPath.selectBestSequence(Collections.emptyList(), 1, t).isEmpty());
        assertTrue(IntakeBallPath.selectBestSequence(
                Arrays.asList(candidateA, candidateB), 0, t).isEmpty());
    }

    @Test
    void sequenceSelectionFallsBackToTheLongestAchievableSequence() {
        // v1 fell back to a single ball here; the port returns both visible
        // balls instead of discarding one.
        Tunables t = tunables();
        IntakeBallPath.DetectionCandidate candidateA =
                new IntakeBallPath.DetectionCandidate(waypoint(12.0, 0.0), 12.0, 0.0, 0.60);
        IntakeBallPath.DetectionCandidate candidateB =
                new IntakeBallPath.DetectionCandidate(waypoint(24.0, 1.0), 24.0, 1.0, 0.55);

        List<IntakeBallPath.DetectionCandidate> fallback = IntakeBallPath.selectBestSequence(
                Arrays.asList(candidateA, candidateB), 3, t);
        assertEquals(2, fallback.size());
        assertEquals(12.0, fallback.get(0).forwardDistance, EPS);
        assertEquals(24.0, fallback.get(1).forwardDistance, EPS);
    }

    @Test
    void sequenceSelectionAllowsEqualForwardDistances() {
        // Two balls side by side at the same forward distance — the
        // garden-cluster case v1 could never collect both of. Index order
        // breaks the tie.
        Tunables t = tunables();
        IntakeBallPath.DetectionCandidate candidateA =
                new IntakeBallPath.DetectionCandidate(waypoint(12.0, 0.0), 12.0, 0.0, 0.60);
        IntakeBallPath.DetectionCandidate candidateB =
                new IntakeBallPath.DetectionCandidate(waypoint(12.0, 5.0), 12.0, 5.0, 0.55);

        List<IntakeBallPath.DetectionCandidate> chosen = IntakeBallPath.selectBestSequence(
                Arrays.asList(candidateA, candidateB), 2, t);
        assertEquals(2, chosen.size());
        assertEquals(12.0, chosen.get(0).forwardDistance, EPS);
        assertEquals(5.0, chosen.get(1).lateralOffset, EPS);
    }

    @Test
    void fieldClampKeepsWaypointsInsideTheField() {
        // Robot near the east wall; the detected ball projects outside it.
        Waypoint robot = new Waypoint(140, 72, 0);
        PathResult result = IntakeBallPath.generateIntakePath(robot,
                Collections.singletonList(detection(90, 40, 0, 0)),
                intakeMount(), 1, tunables());
        assertFalse(result.getPath().isEmpty());
        // Ball projects to x = 146.6, outside the 141.5 in field; the waypoint
        // is clamped to 141.5 - 9 = 132.5 in.
        List<Waypoint> waypoints = result.getPath();
        assertEquals(132.5, waypoints.get(waypoints.size() - 1).x, EPS);
        assertEquals(72.0, waypoints.get(waypoints.size() - 1).y, EPS);
    }

    @Test
    void ballInsideHiveIsDroppedByObstacleFilter() {
        // Robot at (24, 72) facing east; ty 24.15 deg puts the ball at
        // ~(48, 72) — inside the west hive base (45-51, 50-94).
        Waypoint robot = new Waypoint(24, 72, 0);
        List<BallDetection> detections =
                Collections.singletonList(detection(90, 40, 0, 24.15));

        // With the hive as an obstacle the ball never makes the route.
        PathResult blocked = IntakeBallPath.generateIntakePath(robot, detections,
                intakeMount(), 1, tunables(), BiobuzzField.obstacles());
        assertTrue(blocked.getPath().isEmpty());

        // Without obstacles the same detection routes to the ball.
        PathResult open = IntakeBallPath.generateIntakePath(robot, detections,
                intakeMount(), 1, tunables());
        assertFalse(open.getPath().isEmpty());
        List<Waypoint> waypoints = open.getPath();
        assertEquals(48.0, waypoints.get(waypoints.size() - 1).x, 0.5);
        assertEquals(72.0, waypoints.get(waypoints.size() - 1).y, 0.5);
    }

    @Test
    void ballAcrossMidlineIsDroppedInAuto() {
        // Robot at (60, 72) facing east; ty 22.05 deg puts the ball at
        // ~(80, 72) — across the midline (x = 70.75) from the robot.
        Waypoint robot = new Waypoint(60, 72, 0);
        List<BallDetection> detections =
                Collections.singletonList(detection(90, 40, 0, 22.05));

        // In autonomous the midline is an obstacle: the straight line to
        // the ball crosses it, so the ball is dropped.
        PathResult auto = IntakeBallPath.generateIntakePath(robot, detections,
                intakeMount(), 1, tunables(), BiobuzzField.allObstacles(true));
        assertTrue(auto.getPath().isEmpty());

        // Without obstacles the same detection routes to the ball.
        PathResult open = IntakeBallPath.generateIntakePath(robot, detections,
                intakeMount(), 1, tunables());
        assertFalse(open.getPath().isEmpty());
        List<Waypoint> waypoints = open.getPath();
        assertEquals(80.0, waypoints.get(waypoints.size() - 1).x, 0.5);
        assertEquals(72.0, waypoints.get(waypoints.size() - 1).y, 0.5);
    }

    @Test
    void ballRestingAgainstWallIsKept() {
        // Robot at (20, 72) facing west; ty 20.35 deg puts the ball at
        // ~(2.4, 72) — resting against the west wall (centre 1.4 in from
        // the wall face, the ball radius). The wall is not an obstacle
        // at all — the perimeter is a bounds — so nothing drops it.
        Waypoint robot = new Waypoint(20, 72, Math.PI);
        List<BallDetection> detections =
                Collections.singletonList(detection(90, 40, 0, 20.35));

        PathResult result = IntakeBallPath.generateIntakePath(robot, detections,
                intakeMount(), 1, tunables(), BiobuzzField.allObstacles(false));
        assertFalse(result.getPath().isEmpty());
        // The route is kept; the 9 in field clamp (not a filter) stops
        // the robot centre at x = 9.
        List<Waypoint> waypoints = result.getPath();
        assertEquals(9.0, waypoints.get(waypoints.size() - 1).x, EPS);
        assertEquals(72.0, waypoints.get(waypoints.size() - 1).y, EPS);
    }

    @Test
    void intakeOffsetStopsTheCentreShortSoTheMouthReachesTheBall() {
        Tunables noOffset = tunables();
        Tunables offset = tunables();
        offset.intakeOffsetInches = 5.0;

        List<IntakeBallPath.DetectionCandidate> selected = Arrays.asList(
                new IntakeBallPath.DetectionCandidate(waypoint(20.0, 20.0), 20.0, 0.0, 0.6),
                new IntakeBallPath.DetectionCandidate(waypoint(30.0, 20.0), 30.0, 0.0, 0.6));
        List<Waypoint> plain = IntakeBallPath.buildWaypoints(waypoint(0.0, 20.0), selected, noOffset);
        List<Waypoint> shifted = IntakeBallPath.buildWaypoints(waypoint(0.0, 20.0), selected, offset);
        assertEquals(3, plain.size());
        assertEquals(3, shifted.size());
        assertEquals(30.0, plain.get(2).x, EPS);
        assertEquals(20.0, plain.get(2).y, EPS);
        // The centre stops 5 in short of the last ball along the approach.
        assertEquals(25.0, shifted.get(2).x, EPS);
        assertEquals(20.0, shifted.get(2).y, EPS);
    }

    @Test
    void generatedWaypointsStartAtTheRobotAndEndAtTheLastBall() {
        Waypoint robot = new Waypoint(40, 10, 0);
        // Two balls at different forward distances (ty differs), so neither
        // dedupes the other: 6.57 in ahead dead-on, 3.22 in ahead 5 deg left.
        List<BallDetection> detections = Arrays.asList(
                detection(90, 40, 0, 0),
                detection(90, 36, -5, -20));
        PathResult result = IntakeBallPath.generateIntakePath(robot, detections, intakeMount(), 2, tunables());
        List<Waypoint> waypoints = result.getPath();
        assertFalse(waypoints.isEmpty());
        // First waypoint is the robot pose.
        assertEquals(40.0, waypoints.get(0).x, EPS);
        assertEquals(10.0, waypoints.get(0).y, EPS);
        assertEquals(0.0, waypoints.get(0).heading, EPS);
        // End near the second ball's field pose (within the intake's reach).
        Waypoint end = waypoints.get(waypoints.size() - 1);
        List<IntakeBallPath.DetectionCandidate> candidates =
                IntakeBallPath.buildCandidates(robot, detections, intakeMount(), tunables());
        assertFalse(candidates.isEmpty());
        Waypoint lastBall = candidates.get(candidates.size() - 1).fieldPose;
        assertTrue(Math.hypot(end.x - lastBall.x, end.y - lastBall.y) < 2.0);
        // Ball waypoints carry the approach direction as their heading:
        // the first leg runs from the robot to the first ball.
        Waypoint first = waypoints.get(1);
        assertEquals(Math.atan2(first.y - 10.0, first.x - 40.0), first.heading, EPS);
    }
}
