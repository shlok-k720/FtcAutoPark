package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.algorithms.DijkstraParkAlgorithm;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.ParkZone;
import com.rmsftc.autopark.util.RobotConfig;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Collections;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for the path-only {@link AutoPark} facade. Poses at the
 * boundary throughout — the core's Waypoints never appear here.
 */
class AutoParkTest {

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    private static AutoPark biobuzzAt(Pose pose) {
        return AutoPark.biobuzz(() -> pose, robot17());
    }

    @Test
    void parkPathGardenToLoading() {
        Pose start = new Pose(24.0, 72.0, 0.0);
        Pose end = new Pose(120.0, 72.0, 0.0);

        Path path = biobuzzAt(start).parkPath(end);

        assertEquals(1, path.getSegments().size());
        Pose actualStart = path.get(0.0);
        assertEquals(24.0, actualStart.x(), 1e-9);
        assertEquals(72.0, actualStart.y(), 1e-9);
        Pose actualEnd = path.endPose();
        assertEquals(120.0, actualEnd.x(), 1e-9);
        assertEquals(72.0, actualEnd.y(), 1e-9);
    }

    @Test
    void parkPathWithDijkstraMatchesBiobuzzPark() {
        RobotConfig config = robot17();
        Pose start = new Pose(24.0, 72.0, 0.0);
        Pose end = new Pose(120.0, 72.0, 0.0);

        Path actual = AutoPark.biobuzz(() -> start, config)
                .parkPath(end, new DijkstraParkAlgorithm());
        // BiobuzzPark still takes core Waypoints (the follow-up
        // conversion); the end poses must agree across the boundary.
        Path expected = BiobuzzPark.parkPath(config,
                PoseConversions.toWaypoint(start), PoseConversions.toWaypoint(end),
                new DijkstraParkAlgorithm());

        assertEquals(expected.endPose().x(), actual.endPose().x(), 1e-9);
        assertEquals(expected.endPose().y(), actual.endPose().y(), 1e-9);
        assertEquals(expected.getSegments().size(), actual.getSegments().size());
    }

    @Test
    void parkPathTrappedThrows() {
        // Start pose inside the west hive base.
        Pose start = new Pose(48.0, 72.0, 0.0);
        Pose end = new Pose(120.0, 72.0, 0.0);

        assertThrows(NoRouteException.class, () -> biobuzzAt(start).parkPath(end));
    }

    @Test
    void parkPosesExposeCoreResult() {
        Pose start = new Pose(24.0, 72.0, 0.0);
        Pose end = new Pose(120.0, 72.0, 0.0);

        assertEquals(24.0, biobuzzAt(start).parkPoses(end).get(0).x(), 1e-9);
        assertEquals(120.0, biobuzzAt(start).parkPoses(end)
                .get(biobuzzAt(start).parkPoses(end).size() - 1).x(), 1e-9);
    }

    @Test
    void parkPathToZoneRedFromGardenStartEndsAtComputedTarget() {
        // The 20373 FieldTransitTest red case, moved 8 in south: its
        // garden start (64, 128) sits inside this library's inflated
        // north flower (the 17 in body there nearly touches the flower),
        // so the planner correctly refuses it — (64, 120) is the same
        // garden approach with clearance. Closest (12, 120), inward
        // toward the centroid (6, 108), dist capped at the centroid ->
        // (6, 108), wall-clamped to (8.5, 108), heading 0.
        Pose start = new Pose(64.0, 120.0, -Math.PI / 2.0);
        AutoPark park = biobuzzAt(start);
        ParkZone red = BiobuzzField.redLoadingZone();

        Pose target = park.parkTarget(red, 3.0);

        assertEquals(8.5, target.x(), 1e-9);
        assertEquals(108.0, target.y(), 1e-9);
        assertEquals(0.0, target.heading(), 1e-9);

        Path path = park.parkPathToZone(red, 3.0);

        assertEquals(1, path.getSegments().size());
        assertEquals(64.0, path.get(0.0).x(), 1e-9);
        assertEquals(120.0, path.get(0.0).y(), 1e-9);
        assertEquals(8.5, path.endPose().x(), 1e-9);
        assertEquals(108.0, path.endPose().y(), 1e-9);
    }

    @Test
    void parkPathToZoneAlreadyInZoneThrows() {
        // Centre inside the red zone: the body already overlaps it.
        Pose start = new Pose(6.0, 108.0, 0.0);
        AutoPark park = biobuzzAt(start);
        ParkZone red = BiobuzzField.redLoadingZone();

        NoRouteException fromTarget = assertThrows(NoRouteException.class,
                () -> park.parkTarget(red, 3.0));
        assertEquals("Robot already overlaps the loading zone; no park path is required",
                fromTarget.getMessage());
        assertThrows(NoRouteException.class, () -> park.parkPathToZone(red, 3.0));
    }

    @Test
    void parkPathToZoneWithDijkstraAgreesOnEnd() {
        Pose start = new Pose(64.0, 120.0, -Math.PI / 2.0);
        AutoPark park = biobuzzAt(start);
        ParkZone red = BiobuzzField.redLoadingZone();

        Path path = park.parkPathToZone(red, 3.0, new DijkstraParkAlgorithm());

        assertEquals(8.5, path.endPose().x(), 1e-9);
        assertEquals(108.0, path.endPose().y(), 1e-9);
    }

    @Test
    void leavePathFromWall() {
        Pose start = new Pose(5.0, 72.0, 0.3);

        Path path = biobuzzAt(start).leavePath();

        assertEquals(1, path.getSegments().size());
        assertEquals(5.0, path.get(0.0).x(), 1e-9);
        // Clear region starts at half width (8.5) + buffer (3.0) = 11.5 in.
        assertEquals(11.5, path.endPose().x(), 1e-9);
        assertEquals(72.0, path.endPose().y(), 1e-9);
    }

    @Test
    void leavePathAlreadyClearThrows() {
        Pose start = new Pose(72.0, 72.0, 0.0);

        assertThrows(NoRouteException.class, () -> biobuzzAt(start).leavePath());
    }

    @Test
    void routePathWithTwoTargets() {
        Pose start = new Pose(24.0, 72.0, 0.0);

        Path path = biobuzzAt(start).routePath(Arrays.asList(
                new Pose(72.0, 72.0, 0.0), new Pose(120.0, 72.0, 0.0)));

        assertEquals(1, path.getSegments().size());
        assertEquals(24.0, path.get(0.0).x(), 1e-9);
        assertEquals(120.0, path.endPose().x(), 1e-9);
        assertEquals(72.0, path.endPose().y(), 1e-9);
    }

    @Test
    void routePathEmptyThrowsAndUnvisitedIsEmpty() {
        AutoPark park = biobuzzAt(new Pose(24.0, 72.0, 0.0));

        assertThrows(NoRouteException.class, () -> park.routePath(Collections.emptyList()));
        assertTrue(park.getLastUnvisitedTargets().isEmpty());
    }

    @Test
    void unvisitedTargetIsReportedNotDropped() {
        Pose start = new Pose(24.0, 72.0, 0.0);
        // Target inside the west hive base: no leg can reach it.
        Pose trapped = new Pose(48.0, 72.0, 0.0);
        AutoPark park = biobuzzAt(start);

        assertEquals(1, park.routeResult(Collections.singletonList(trapped))
                .getUnvisitedTargets().size());
        // The facade re-exposes the core result's targets as Poses.
        assertEquals(trapped.x(), park.getLastUnvisitedTargets().get(0).x(), 1e-9);
        assertEquals(trapped.y(), park.getLastUnvisitedTargets().get(0).y(), 1e-9);
        assertTrue(park.getLastVisitedTargets().isEmpty());
        assertThrows(NoRouteException.class,
                () -> park.routePath(Collections.singletonList(trapped)));
        // The failed conversion still leaves the unvisited list readable.
        assertEquals(1, park.getLastUnvisitedTargets().size());
    }

    @Test
    void intakePathConvertsPoseList() {
        AutoPark park = biobuzzAt(new Pose(24.0, 72.0, 0.0));

        Path path = park.intakePath(Arrays.asList(
                new Pose(24.0, 72.0, 0.0),
                new Pose(48.0, 72.0, 0.0),
                new Pose(72.0, 72.0, 0.0)));

        assertEquals(24.0, path.get(0.0).x(), 1e-9);
        assertEquals(72.0, path.endPose().x(), 1e-9);
        assertThrows(NoRouteException.class,
                () -> park.intakePath(Collections.emptyList()));
        assertThrows(NoRouteException.class,
                () -> park.intakePath(Collections.singletonList(new Pose(24.0, 72.0, 0.0))));
    }
}
