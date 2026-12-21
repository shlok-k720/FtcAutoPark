package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.SimplePathResult;
import com.rmsftc.autopark.util.Waypoint;

import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.geom.LineString;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Set;

/**
 * Vision-guided pollen intake (core half): turn ball detections from a ball
 * camera into an ordered list of waypoints that visits several balls in a
 * single run so the intake can collect them without stopping per ball.
 *
 * <p>This is a port of the REDESIGNED 20373 {@code IntakeBallPath}
 * (Dec 4, 2026 worktree, verified locally, never pushed), not of the v1
 * {@code library.IntakeBallPath} it replaced. The v1 estimator, frame
 * transform and sequencer were all wrong in compounding ways and the code
 * had never run anywhere; the redesign keeps only the pipeline shape
 * (detect → estimate → score → sequence) and rewrites the parts that were
 * wrong. This library port keeps the redesign's estimation and sequencing
 * exactly, and moves its smooth Pedro path building into the FTC module
 * ({@code com.rmsftc.autopark.ftc.IntakeBallPedroPath}) — this core class
 * is Pedro-free and FTC-SDK-free, pure Java: detections in, ordered
 * {@link Waypoint}s out as a {@link PathResult}.
 *
 * <p>Camera-agnostic by design. The planner takes plain {@link BallDetection}
 * values plus a {@link CameraMount} (lens height, pitch, and where the lens
 * sits on the robot), and never asks which camera produced them. All numbers
 * that tune the behaviour live in {@link Tunables}, supplied by the caller.
 *
 * <p>Corrections vs v1, each verified in the redesign, not assumed:
 * <ul>
 *   <li><b>Frame.</b> v1 projected detections through
 *   {@code InvertedFTCCoordinates} (Pedro 2.1.2). Run against those exact
 *   classes, that conversion does not round-trip: a ball 20 in ahead of a
 *   robot at (40, 10) lands at (100, 114) — the field-mirrored point, ~85 in
 *   away. The port works directly in the field frame via the pose
 *   composition in {@link #offsetPoseInRobotFrame}: the ball's robot-frame
 *   (forward, lateral) offset is rotated by the robot heading and added to
 *   the robot pose. The lateral sign is set from first principles and pinned
 *   by a test: Limelight tx is positive to the camera's right, and in the
 *   robot frame positive lateral is left, so
 *   {@code lateral = -forward * tan(tx)}.</li>
 *   <li><b>Area scale.</b> v1's {@code 18.0 / sqrt(area)} is ~6x too large
 *   for a 2.8 in pollen ball: from the ball diameter and a ~60x45 deg field
 *   of view, area ≈ (2.8/d)^2 / (1.047 * 0.785), so d ≈ 3.1 / sqrt(area).
 *   With 18.0 a ball 12 in away reads as 70 in (rejected by the 48 in cap)
 *   and a ball 6 in away reads as 36 in (the robot drives ~30 in past it).
 *   The default is now 3.1, derived in the comment — and it MUST be
 *   calibrated on the robot from measured (area, distance) pairs before
 *   anyone trusts it.</li>
 *   <li><b>Pitch sign.</b> v1's trig only worked if the mount angle was
 *   signed negative-down, which nothing documented — entering "20 deg down"
 *   as +20 silently dropped every ball. The mount now takes an explicit
 *   {@code pitchDownDegrees} (positive = tilted down) and the distance is
 *   {@code (lensHeight - ballRadius) / tan(pitchDown - ty)}; a target at or
 *   above the boresight's horizontal (no floor intersection) is rejected
 *   outright instead of falling through to the area scale.</li>
 *   <li><b>Lens offset.</b> v1 treated camera-to-ball distance as
 *   robot-centre-to-ball distance. The mount now carries the lens offset
 *   from the robot centre, applied in the robot frame before the field
 *   transform — a systematic error of the full offset for a front mount.</li>
 *   <li><b>Sequencer.</b> v1 fell back to a single ball when the wanted
 *   length was unreachable (now: longest achievable length), and forbade
 *   two balls at equal forward distance (now: allowed, index order breaks
 *   the tie — the garden-cluster case). The gap penalty is scaled down
 *   0.04 → 0.01/in: at 0.04 a 20 in gap cost the whole quality range.</li>
 *   <li><b>Curve gate.</b> The smooth-curve gate measures ball-to-ball
 *   spacing only (v1's gate included the long robot→first-ball leg, so the
 *   smooth branch almost never ran). The gate itself lives in the FTC
 *   module, where the curve is built; the waypoint list it gates is built
 *   here.</li>
 *   <li><b>Field clamp.</b> Waypoints are clamped inside the field with a
 *   robot-footprint margin, so a noisy detection cannot send the robot
 *   into a wall. The {@code Obstacle[]} overload additionally drops
 *   balls estimated inside an obstacle (grown by 1.0 in) or across one
 *   from the robot — hive bases and the midline in auto. (The perimeter
 *   is guarded by the 9 in field clamp, not by an obstacle.)</li>
 *   <li><b>Hygiene.</b> NaN detector fields are rejected up front; null
 *   inputs and empty results return an empty {@link PathResult} instead of
 *   throwing or returning null (the redesign returned null — the library
 *   contract is an empty result, never null); the caller's detection list
 *   is never mutated.</li>
 * </ul>
 *
 * <p>Calibration TODOs, carried over from the redesign notes — do all of
 * these before trusting this on the robot:
 * <ol>
 *   <li>Measure the real intake-base mount: lens height, pitch-down, and
 *   lens forward/lateral offset from the robot centre. Update the mounts in
 *   the tests (all carry the same placeholder: 6 in up, pitched down
 *   35 deg, centred).</li>
 *   <li>Calibrate the area scale from measured (area, distance) pairs for
 *   the real camera + detector; the 3.1 default is derived from an assumed
 *   ~60x45 deg FOV.</li>
 *   <li>Measure centre-to-ramp-leading-edge and set
 *   {@code intakeOffsetInches} (currently 0.0 = centre over ball).</li>
 *   <li>Run the sim test and then a real-robot run with the intake running,
 *   checking each ball is actually collected (not just driven over).</li>
 * </ol>
 *
 * <p>Known limits (not fixed): the trig estimator is ill-conditioned at a
 * low mount (a ±1 deg ty error swings a 24 in estimate by ±30% when the
 * lens is only ~1.6 in above the ball centre) — calibrate the area
 * estimator for close-in work and fuse rather than hard-switch; detections
 * are single-frame with no persistence, freshness check or replanning (a
 * phantom detection plans a full route); the route aims the intake mouth via
 * {@code intakeOffsetInches} but nothing here deploys the ramp, runs the
 * roller, or confirms a collection — arrival is not intake; sharp reversals
 * (~180 deg) still degenerate in the adaptive builder (zero handle); the
 * sequencer is a forward-ordered DP, not a turn-weighted TSP ordering —
 * fine for a low camera's narrow corridor ahead, revisit if the corridor
 * widens.
 */
public final class IntakeBallPath {
    private IntakeBallPath() {
    }

    /** Small-value threshold shared by the estimator and the waypoint builder. */
    static final double EPSILON = 1e-6;

    /** Field size in inches (141.5 x 141.5), used by the field clamp. */
    static final double FIELD_SIZE_INCHES = 141.5;

    /** Estimation slack for the obstacle filter, inches: obstacles are
     * grown by this much before a ball is tested against them. 1.0 in —
     * any larger margin would drop legitimate balls resting against a
     * wall (their centre sits only 2.4 in from the wall face: 1 in of
     * wall plus the 1.4 in ball radius), while 1.0 in still catches a
     * ball inside a hive base or across the midline. */
    static final double OBSTACLE_MARGIN_INCHES = 1.0;

    /** Camera geometry: where the ball camera's lens sits and where it points. */
    public static final class CameraMount {
        /** Lens height above the floor, inches. */
        public final double lensHeightInches;
        /**
         * Boresight pitch in degrees, positive = tilted DOWN toward the
         * floor. A camera pitched down 35 degrees uses 35. (v1 signed this
         * the other way and documented nothing, which silently dropped every
         * ball for the natural "+20 down" entry.)
         */
        public final double pitchDownDegrees;
        /**
         * Lens position relative to the robot centre, in the robot frame:
         * forward (ahead of the centre) and lateral (positive = left).
         * 0/0 is a centre-mounted camera (v1 behaviour). A front intake
         * mount has a positive forward offset — the ball's distance is
         * measured from the lens, then shifted into robot-centre terms.
         */
        public final double lensForwardInches;
        public final double lensLateralInches;

        public CameraMount(double lensHeightInches, double pitchDownDegrees,
                           double lensForwardInches, double lensLateralInches) {
            this.lensHeightInches = lensHeightInches;
            this.pitchDownDegrees = pitchDownDegrees;
            this.lensForwardInches = lensForwardInches;
            this.lensLateralInches = lensLateralInches;
        }
    }

    /**
     * Every number that tunes this feature. Defaults are the v1 values except
     * where the correctness analysis proved them wrong (area scale, gap
     * weight). These live here (supplied by the caller, in practice the
     * test) and NOT in a production constants tree: this feature is
     * experimental and unproven, and its numbers must not leak into
     * competition tuning until the robot proves them.
     */
    public static final class Tunables {
        /**
         * Area-fallback scale: distance ≈ scale / sqrt(area fraction).
         * Derived, not measured: for a 2.8 in ball and a ~60x45 deg field of
         * view, area ≈ (2.8/d)^2 / (1.047 * 0.785), so d ≈ 3.1 / sqrt(area).
         * MUST be calibrated on the robot from measured (area, distance)
         * pairs — it depends on the real camera FOV and the detector's area
         * definition, and the v1 value (18.0) was ~6x too large.
         */
        public double areaDistanceScale = 3.1;
        public double minConfidence = 0.35;
        /**
         * Minimum detector area (fraction of the frame) a detection must
         * have to be considered. Was 0.15 in v1, which rejected every real
         * ball: a 2.8 in ball at 12-48 in fills only ~0.4-7% of the frame,
         * so the gate silently dropped all real detections. 0.005 sits just
         * below the ~0.4% a ball fills at 48 in — confirm against real ta
         * readings on the robot before trusting it.
         */
        public double minTargetArea = 0.005;
        public double minForwardDistanceInches = 1.0;
        public double maxForwardDistanceInches = 48.0;
        public double maxLateralOffsetInches = 10.0;
        public double mergeDistanceInches = 2.5;
        public double adaptiveHandleFraction = 1.0 / 3.0;
        public double curveThroughMaxTurnRadians = Math.toRadians(70);
        public double curveThroughMaxSpacingRatio = 1.8;
        public double scoreConfidenceWeight = 0.45;
        public double scoreAreaWeight = 0.35;
        public double scoreLateralWeight = 0.20;
        public double scoreTurnWeight = 0.90;
        public double scoreGapWeight = 0.01;
        /** Pollen ball radius, inches (2.8 in diameter). */
        public double ballRadiusInches = 1.4;
        /**
         * Capture-point offset: the distance from the robot centre to the
         * intake mouth along the direction of travel. With it set, the
         * robot centre stops that far short of each ball so the mouth, not
         * the centre, passes over the ball. 0 = v1 behaviour (centre over
         * ball). Set to the measured centre-to-ramp-leading-edge distance
         * once known.
         */
        public double intakeOffsetInches = 0.0;
        /**
         * Keep waypoints this far inside the field (robot footprint margin:
         * half the 17 in footprint is 8.5 in). 0 disables the clamp.
         */
        public double fieldMarginInches = 9.0;
        /**
         * Detector labels to accept (e.g. pollen only). Null accepts
         * everything — the default, since a colour pipeline reports no
         * labels. Set it when the detector reports classes, so a bigger
         * nectar ball (3.6 in) cannot out-score pollen and be projected
         * with the wrong radius.
         */
        public Set<String> acceptLabels = null;
    }

    /**
     * Plan the intake route, or an empty result when there is nothing
     * drivable: no detections, all of them filtered out, or no usable
     * sequence. Never returns null. The caller's detection list is never
     * mutated. The robot pose is a field-frame {@link Waypoint} (x, y in
     * inches, heading in radians).
     *
     * <p>The returned waypoints start at the robot pose, then one waypoint
     * per ball in sequence order (capture-point shifted per
     * {@code intakeOffsetInches}, headings = approach direction of the leg
     * arriving at that waypoint).
     */
    public static PathResult generateIntakePath(
            Waypoint robotPose,
            List<BallDetection> detections,
            CameraMount mount,
            int numBalls,
            Tunables tunables
    ) {
        return generateIntakePath(robotPose, detections, mount, numBalls, tunables,
                new Obstacle[0]);
    }

    /**
     * Same as {@link #generateIntakePath(Waypoint, List, CameraMount, int,
     * Tunables)}, but an estimated ball whose position falls inside an
     * obstacle (grown by 1.0 in of estimation slack), or whose straight
     * line from the robot crosses a grown obstacle, is dropped — so a ball
     * inside a hive base, or across the midline in autonomous, never
     * makes the route. Pass the field's obstacles, e.g. {@code
     * BiobuzzField.allObstacles(auto)}. The 9 in field clamp still
     * guards the perimeter. The straight-line check is an approximation:
     * a ball hidden behind an obstacle from the current pose is skipped
     * for this frame and reappears on the next frame as the robot moves.
     */
    public static PathResult generateIntakePath(
            Waypoint robotPose,
            List<BallDetection> detections,
            CameraMount mount,
            int numBalls,
            Tunables tunables,
            Obstacle[] obstacles
    ) {
        if (robotPose == null || detections == null || mount == null || tunables == null) {
            // Silently empty by contract, but a null argument is a caller
            // bug, not a frame with no balls — say so.
            Logger.warn(AutoParkLogType.AUTOPARK, "IntakeBallPath", "generateIntakePath called with a null argument"
                    + " (robotPose=" + (robotPose != null)
                    + ", detections=" + (detections != null)
                    + ", mount=" + (mount != null)
                    + ", tunables=" + (tunables != null) + "); returning empty");
            return SimplePathResult.empty();
        }
        if (numBalls <= 0 || detections.isEmpty()) return SimplePathResult.empty();

        List<DetectionCandidate> candidates = buildCandidates(robotPose, detections, mount,
                tunables, obstacles);
        if (candidates.isEmpty()) {
            Logger.debug(AutoParkLogType.AUTOPARK, "IntakeBallPath", detections.size()
                    + " detection(s), none usable after filtering");
            return SimplePathResult.empty();
        }

        List<DetectionCandidate> selected = selectBestSequence(
                candidates, Math.min(numBalls, candidates.size()), tunables);
        if (selected.isEmpty()) {
            Logger.debug(AutoParkLogType.AUTOPARK, "IntakeBallPath", candidates.size()
                    + " candidate(s), no usable sequence");
            return SimplePathResult.empty();
        }

        List<Waypoint> waypoints = buildWaypoints(robotPose, selected, tunables);
        if (waypoints.size() < 2) return SimplePathResult.empty();
        Logger.debug(AutoParkLogType.AUTOPARK, "IntakeBallPath", "intake route: " + detections.size() + " detection(s), "
                + candidates.size() + " candidate(s), " + selected.size() + " ball(s) selected");
        return SimplePathResult.of(waypoints);
    }

    static List<DetectionCandidate> buildCandidates(
            Waypoint robotPose,
            List<BallDetection> detections,
            CameraMount mount,
            Tunables t
    ) {
        return buildCandidates(robotPose, detections, mount, t, new Obstacle[0]);
    }

    static List<DetectionCandidate> buildCandidates(
            Waypoint robotPose,
            List<BallDetection> detections,
            CameraMount mount,
            Tunables t,
            Obstacle[] obstacles
    ) {
        List<DetectionCandidate> candidates = new ArrayList<>();
        for (BallDetection detection : detections) {
            DetectionCandidate candidate = toCandidate(robotPose, detection, mount, t);
            if (candidate != null && !isBlockedByObstacle(robotPose, candidate, obstacles)) {
                candidates.add(candidate);
            }
        }

        candidates.sort(Comparator.comparingDouble(
                (DetectionCandidate candidate) -> candidate.qualityScore).reversed());

        List<DetectionCandidate> deduped = new ArrayList<>();
        for (DetectionCandidate candidate : candidates) {
            boolean duplicate = false;
            for (DetectionCandidate existing : deduped) {
                if (distance(candidate.forwardDistance, candidate.lateralOffset,
                        existing.forwardDistance, existing.lateralOffset) < t.mergeDistanceInches) {
                    duplicate = true;
                    break;
                }
            }
            if (!duplicate) {
                deduped.add(candidate);
            }
        }

        deduped.sort(Comparator.comparingDouble(
                (DetectionCandidate candidate) -> candidate.forwardDistance));
        return deduped;
    }

    /** Is this candidate unusable because of an obstacle? The ball is
     * dropped when its estimated position falls inside an obstacle grown
     * by the estimation slack, or when the straight line from the robot
     * to it crosses a grown obstacle. The robot is assumed to start
     * outside the grown obstacles. */
    private static boolean isBlockedByObstacle(Waypoint robotPose,
                                               DetectionCandidate candidate,
                                               Obstacle[] obstacles) {
        if (obstacles == null || obstacles.length == 0) {
            return false;
        }
        GeometryFactory factory = new GeometryFactory();
        Coordinate ball = new Coordinate(candidate.fieldPose.x, candidate.fieldPose.y);
        Coordinate robot = new Coordinate(robotPose.x, robotPose.y);
        LineString leg = factory.createLineString(new Coordinate[] {robot, ball});
        for (Obstacle obstacle : obstacles) {
            if (obstacle == null || obstacle.geometry() == null) {
                continue;
            }
            Geometry grown = obstacle.geometry().buffer(OBSTACLE_MARGIN_INCHES);
            if (grown.contains(factory.createPoint(ball)) || grown.intersects(leg)) {
                return true;
            }
        }
        return false;
    }

    private static DetectionCandidate toCandidate(
            Waypoint robotPose,
            BallDetection detection,
            CameraMount mount,
            Tunables t
    ) {
        // Reject non-finite detector fields up front: a NaN confidence
        // passes every < comparison and poisons the quality score instead.
        if (!Double.isFinite(detection.confidencePercent)
                || !Double.isFinite(detection.targetAreaPercent)
                || !Double.isFinite(detection.targetXDegrees)
                || !Double.isFinite(detection.targetYDegrees)) {
            return null;
        }
        if (t.acceptLabels != null
                && (detection.label == null || !t.acceptLabels.contains(detection.label))) {
            return null;
        }
        double confidence = detection.confidencePercent / 100.0;
        double area = detection.targetAreaPercent / 100.0;
        if (confidence < t.minConfidence || area < t.minTargetArea) return null;

        // A floor ball must sit below the boresight's horizontal: if the
        // depression angle is <= 0 the ray never hits the floor, so this is
        // not a floor ball at all — reject instead of letting the area
        // fallback invent a distance for it.
        if (mount.pitchDownDegrees - detection.targetYDegrees <= 0) return null;

        double forwardFromLens = estimateForwardDistanceInches(
                detection.targetYDegrees, area, mount, t);
        if (!Double.isFinite(forwardFromLens)) return null;

        // Shift into robot-centre terms: the lens sits ahead of / beside the
        // centre, so the ball is that much further from the centre.
        double forwardDistance = mount.lensForwardInches + forwardFromLens;
        if (forwardDistance < t.minForwardDistanceInches
                || forwardDistance > t.maxForwardDistanceInches) {
            return null;
        }

        // Limelight tx > 0 means the ball is to the camera's RIGHT. In the
        // robot frame positive lateral is LEFT, so the sign flips.
        // (v1 got this sign from its InvertedFTC conversion; the direct-frame
        // port must negate here. Dead-ahead balls, tx = 0, are unaffected.)
        double lateralOffset = mount.lensLateralInches
                - forwardFromLens * Math.tan(Math.toRadians(detection.targetXDegrees));
        if (!Double.isFinite(lateralOffset) || Math.abs(lateralOffset) > t.maxLateralOffsetInches) return null;

        Waypoint fieldPose = offsetPoseInRobotFrame(robotPose, forwardDistance, lateralOffset);
        return new DetectionCandidate(fieldPose, forwardDistance, lateralOffset,
                scoreCandidate(confidence, area, lateralOffset, t));
    }

    /**
     * Forward distance from the lens to the ball, inches. Primary branch is
     * the pitch trig: the ball centre sits {@code ballRadiusInches} above
     * the floor and the lens {@code lensHeightInches} above it, so the
     * depression angle to the ball is {@code pitchDown - ty} and the
     * distance is the height difference over its tangent. When the trig is
     * degenerate (lens at ball height, or the ray near-horizontal) it falls
     * back to the calibrated area scale. Callers must check the depression
     * angle is positive first (see {@code toCandidate}); this function on
     * its own cannot tell an impossible ray from a degenerate one.
     */
    static double estimateForwardDistanceInches(
            double targetYDegrees,
            double normalizedArea,
            CameraMount mount,
            Tunables t
    ) {
        double heightDelta = mount.lensHeightInches - t.ballRadiusInches;
        double depressionRadians = Math.toRadians(mount.pitchDownDegrees - targetYDegrees);
        double tangent = Math.tan(depressionRadians);

        if (heightDelta > EPSILON && tangent > EPSILON) {
            double tyDistance = heightDelta / tangent;
            if (Double.isFinite(tyDistance) && tyDistance > 0) {
                return tyDistance;
            }
        }

        return t.areaDistanceScale / Math.sqrt(Math.max(normalizedArea, EPSILON));
    }

    private static double scoreCandidate(
            double confidence, double area, double lateralOffset, Tunables t) {
        double lateralPenalty = Math.min(
                Math.abs(lateralOffset) / t.maxLateralOffsetInches, 1.0);
        return t.scoreConfidenceWeight * confidence
                + t.scoreAreaWeight * Math.min(area, 1.0)
                - t.scoreLateralWeight * lateralPenalty;
    }

    /**
     * Best visit sequence of up to {@code desiredCount} balls, by dynamic
     * programming over the forward-ordered candidates: maximise summed
     * quality minus a turn penalty (heading changes cost time) and a gap
     * penalty (long jumps between balls cost time). Forward ordering is the
     * constraint: a sequence only ever moves to balls further ahead (or
     * level with the last one — side-by-side balls share a forward distance
     * and index order breaks the tie), which fits a low intake camera's
     * narrow corridor ahead of the robot.
     *
     * <p>Deviation from v1: if no sequence of length {@code desiredCount}
     * exists, the best sequence of the longest achievable length is
     * returned (desiredCount, then desiredCount-1, …), instead of v1's
     * fall back to a single ball.
     */
    static List<DetectionCandidate> selectBestSequence(
            List<DetectionCandidate> candidates,
            int desiredCount,
            Tunables t
    ) {
        if (desiredCount <= 0 || candidates.isEmpty()) {
            return new ArrayList<>();
        }

        int candidateCount = candidates.size();
        double[][] bestScores = new double[desiredCount + 1][candidateCount];
        double[][] arrivalHeadings = new double[desiredCount + 1][candidateCount];
        int[][] previousIndices = new int[desiredCount + 1][candidateCount];

        for (int sequenceLength = 0; sequenceLength <= desiredCount; sequenceLength++) {
            for (int i = 0; i < candidateCount; i++) {
                bestScores[sequenceLength][i] = Double.NEGATIVE_INFINITY;
                previousIndices[sequenceLength][i] = -1;
            }
        }

        for (int i = 0; i < candidateCount; i++) {
            DetectionCandidate candidate = candidates.get(i);
            double headingFromRobot = headingBetween(
                    0.0, 0.0, candidate.forwardDistance, candidate.lateralOffset);
            bestScores[1][i] = candidate.qualityScore
                    - t.scoreTurnWeight * Math.abs(headingFromRobot);
            arrivalHeadings[1][i] = headingFromRobot;
        }

        for (int sequenceLength = 2; sequenceLength <= desiredCount; sequenceLength++) {
            for (int current = 0; current < candidateCount; current++) {
                DetectionCandidate currentCandidate = candidates.get(current);
                for (int previous = 0; previous < current; previous++) {
                    if (!Double.isFinite(bestScores[sequenceLength - 1][previous])) continue;

                    DetectionCandidate previousCandidate = candidates.get(previous);
                    if (currentCandidate.forwardDistance < previousCandidate.forwardDistance) continue;

                    double segmentHeading = headingBetween(
                            previousCandidate.forwardDistance,
                            previousCandidate.lateralOffset,
                            currentCandidate.forwardDistance,
                            currentCandidate.lateralOffset
                    );
                    double turnPenalty = t.scoreTurnWeight * Math.abs(
                            headingDelta(
                                    arrivalHeadings[sequenceLength - 1][previous], segmentHeading)
                    );
                    double gapPenalty = t.scoreGapWeight * distance(
                            currentCandidate.forwardDistance,
                            currentCandidate.lateralOffset,
                            previousCandidate.forwardDistance,
                            previousCandidate.lateralOffset
                    );
                    double score = bestScores[sequenceLength - 1][previous]
                            + currentCandidate.qualityScore
                            - turnPenalty
                            - gapPenalty;

                    if (score > bestScores[sequenceLength][current]) {
                        bestScores[sequenceLength][current] = score;
                        arrivalHeadings[sequenceLength][current] = segmentHeading;
                        previousIndices[sequenceLength][current] = previous;
                    }
                }
            }
        }

        // Longest achievable sequence first, then shorter ones.
        for (int sequenceLength = desiredCount; sequenceLength >= 1; sequenceLength--) {
            int bestEndIndex = -1;
            double bestEndScore = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < candidateCount; i++) {
                if (bestScores[sequenceLength][i] > bestEndScore) {
                    bestEndScore = bestScores[sequenceLength][i];
                    bestEndIndex = i;
                }
            }
            if (bestEndIndex < 0) continue;

            List<DetectionCandidate> bestSequence = new ArrayList<>();
            int index = bestEndIndex;
            for (int length = sequenceLength; length >= 1 && index >= 0; length--) {
                bestSequence.add(0, candidates.get(index));
                index = previousIndices[length][index];
            }
            return bestSequence;
        }
        return new ArrayList<>();
    }

    /**
     * Ordered waypoints for the selected balls: the robot pose first, then
     * one waypoint per ball in sequence order. Each ball waypoint is the
     * field-clamped ball position, capture-point shifted per
     * {@code intakeOffsetInches}, with its heading set to the approach
     * direction of the leg arriving at it (the FTC module's tangent heading
     * follows the same direction, so the two agree).
     */
    static List<Waypoint> buildWaypoints(
            Waypoint robotPose,
            List<DetectionCandidate> selected,
            Tunables t
    ) {
        List<Waypoint> waypoints = new ArrayList<>();
        waypoints.add(new Waypoint(robotPose.x, robotPose.y, robotPose.heading));
        // Capture-point offset: aim the intake mouth, not the robot centre,
        // at each ball. The centre stops intakeOffsetInches short of the
        // ball along the approach direction, so the mouth ends up over it.
        // With the default 0.0 this is exactly the v1 behaviour.
        Waypoint previous = waypoints.get(0);
        for (DetectionCandidate candidate : selected) {
            Waypoint target = clampToField(candidate.fieldPose, t);
            if (t.intakeOffsetInches > EPSILON) {
                double dx = target.x - previous.x;
                double dy = target.y - previous.y;
                double leg = Math.hypot(dx, dy);
                if (leg > EPSILON) {
                    target = new Waypoint(
                            target.x - dx / leg * t.intakeOffsetInches,
                            target.y - dy / leg * t.intakeOffsetInches,
                            target.heading);
                    // The offset moves the target toward the robot; re-clamp
                    // in case that direction leads back out of the field.
                    target = clampToField(target, t);
                }
            }
            double approachHeading = previous.heading;
            double dx = target.x - previous.x;
            double dy = target.y - previous.y;
            if (Math.hypot(dx, dy) > EPSILON) {
                approachHeading = Math.atan2(dy, dx);
            }
            waypoints.add(new Waypoint(target.x, target.y, approachHeading));
            previous = waypoints.get(waypoints.size() - 1);
        }
        return waypoints;
    }

    /** Keep a ball waypoint inside the field; a noisy detection must not send the robot into a wall. */
    static Waypoint clampToField(Waypoint waypoint, Tunables t) {
        if (t.fieldMarginInches <= 0) return waypoint;
        double margin = t.fieldMarginInches;
        double x = Math.max(margin, Math.min(FIELD_SIZE_INCHES - margin, waypoint.x));
        double y = Math.max(margin, Math.min(FIELD_SIZE_INCHES - margin, waypoint.y));
        return new Waypoint(x, y, waypoint.heading);
    }

    // -- Pure-java replacements for the teamcode MathUtils helpers the
    // redesign used (pose composition/rotation is a few lines; no Pedro or
    // teamcode types are involved). --

    static double distance(double x1, double y1, double x2, double y2) {
        return Math.hypot(x2 - x1, y2 - y1);
    }

    /** Heading of the vector from (x1, y1) to (x2, y2), radians. */
    static double headingBetween(double x1, double y1, double x2, double y2) {
        return Math.atan2(y2 - y1, x2 - x1);
    }

    /** Smallest signed angle from {@code fromHeading} to {@code toHeading}, radians, in (-pi, pi]. */
    static double headingDelta(double fromHeading, double toHeading) {
        return wrapAngle(toHeading - fromHeading);
    }

    static double wrapAngle(double angle) {
        double wrapped = angle % (2.0 * Math.PI);
        if (wrapped <= -Math.PI) return wrapped + 2.0 * Math.PI;
        if (wrapped > Math.PI) return wrapped - 2.0 * Math.PI;
        return wrapped;
    }

    /**
     * Shift a field pose by a (forward, lateral) offset in the robot frame:
     * forward along the heading, lateral to the robot's left. The heading
     * is unchanged. This is the direct-frame replacement for the v1
     * InvertedFTCCoordinates round-trip that did not round-trip.
     */
    static Waypoint offsetPoseInRobotFrame(Waypoint robotPose, double forwardDistance, double lateralOffset) {
        double heading = robotPose.heading;
        double fieldX = robotPose.x + forwardDistance * Math.cos(heading) - lateralOffset * Math.sin(heading);
        double fieldY = robotPose.y + forwardDistance * Math.sin(heading) + lateralOffset * Math.cos(heading);
        return new Waypoint(fieldX, fieldY, heading);
    }

    static final class DetectionCandidate {
        final Waypoint fieldPose;
        final double forwardDistance;
        final double lateralOffset;
        final double qualityScore;

        DetectionCandidate(Waypoint fieldPose, double forwardDistance, double lateralOffset, double qualityScore) {
            this.fieldPose = fieldPose;
            this.forwardDistance = forwardDistance;
            this.lateralOffset = lateralOffset;
            this.qualityScore = qualityScore;
        }
    }
}
