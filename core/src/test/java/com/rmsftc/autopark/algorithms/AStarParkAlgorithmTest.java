package com.rmsftc.autopark.algorithms;

import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.Test;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

/** Tests for {@link AStarParkAlgorithm} on the BIOBUZZ preset field. */
class AStarParkAlgorithmTest {

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    private static void assertSegmentClear(List<Waypoint> path, Geometry forbidden) {
        for (int i = 0; i < path.size() - 1; i++) {
            Waypoint a = path.get(i);
            Waypoint b = path.get(i + 1);
            assertTrue(PathfinderSupport.hasLineOfSight(
                    new Coordinate(a.x, a.y), new Coordinate(b.x, b.y), forbidden),
                    "leg " + a + " -> " + b + " clips the forbidden space");
        }
    }

    @Test
    void directRouteOnEmptyField() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 24.0, 0.0);
        Waypoint end = new Waypoint(120.0, 120.0, Math.PI / 2.0);

        List<Waypoint> path = new AStarParkAlgorithm()
                .calculatePathToPark(config, start, end, new Obstacle[0]).getPath();

        // Smoothing collapses the grid staircase into the direct shot.
        assertEquals(2, path.size());
        assertEquals(start.x, path.get(0).x, 1e-9);
        assertEquals(start.y, path.get(0).y, 1e-9);
        assertEquals(start.heading, path.get(0).heading, 1e-9);
        assertEquals(end.x, path.get(1).x, 1e-9);
        assertEquals(end.y, path.get(1).y, 1e-9);
        assertEquals(end.heading, path.get(1).heading, 1e-9);
    }

    @Test
    void routesAroundHive() {
        RobotConfig config = robot17();
        Obstacle[] obstacles = BiobuzzField.obstacles();
        // Garden side to loading side, straight through both hive bases.
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        List<Waypoint> path = new AStarParkAlgorithm()
                .calculatePathToPark(config, start, end, obstacles).getPath();

        assertTrue(path.size() > 2, "expected a detour, not the direct shot: " + path);
        assertEquals(start.x, path.get(0).x, 1e-9);
        assertEquals(start.y, path.get(0).y, 1e-9);
        assertEquals(end.x, path.get(path.size() - 1).x, 1e-9);
        assertEquals(end.y, path.get(path.size() - 1).y, 1e-9);
        Geometry forbidden = PathfinderSupport.forbiddenSpace(
                obstacles, config, PathfinderSupport.DEFAULT_CLEARANCE_IN);
        assertSegmentClear(path, forbidden);
    }

    @Test
    void intermediateWaypointsAreCellCentersOfRealField() {
        RobotConfig config = robot17();
        Obstacle[] obstacles = BiobuzzField.obstacles();
        // Garden side to loading side, straight through both hive bases.
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        List<Waypoint> path = new AStarParkAlgorithm()
                .calculatePathToPark(config, start, end, obstacles).getPath();

        assertTrue(path.size() > 2, "expected a detour with intermediate cell centers: " + path);
        // The grid tiles the real 141.5 in field in 24 cells per side, so
        // every intermediate waypoint (a cell center) sits at
        // 141.5 / 24 * (k + 0.5) on each axis. On the old 144 in grid the
        // centers were 3 + 6k, which matches none of these.
        double cell = 141.5 / 24.0;
        for (int i = 1; i < path.size() - 1; i++) {
            Waypoint waypoint = path.get(i);
            assertIsGridCoordinate(waypoint.x, cell);
            assertIsGridCoordinate(waypoint.y, cell);
        }
    }

    private static void assertIsGridCoordinate(double coordinate, double cell) {
        for (int k = 0; k < 24; k++) {
            if (Math.abs(coordinate - cell * (k + 0.5)) < 1e-6) {
                return;
            }
        }
        fail("not a 141.5-grid cell center: " + coordinate);
    }

    @Test
    void trappedStartReturnsEmpty() {
        RobotConfig config = robot17();
        // Start pose inside the west hive base.
        Waypoint start = new Waypoint(48.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        List<Waypoint> path = new AStarParkAlgorithm()
                .calculatePathToPark(config, start, end, BiobuzzField.obstacles()).getPath();

        assertTrue(path.isEmpty());
    }

    @Test
    void samePoseReturnsSingleWaypoint() {
        RobotConfig config = robot17();
        Waypoint pose = new Waypoint(36.0, 36.0, 0.0);

        List<Waypoint> path = new AStarParkAlgorithm()
                .calculatePathToPark(config, pose, pose, BiobuzzField.obstacles()).getPath();

        assertEquals(1, path.size());
        assertEquals(pose.x, path.get(0).x, 1e-9);
        assertEquals(pose.y, path.get(0).y, 1e-9);
    }

    @Test
    void headingsPreservedAtEnds() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 24.0, 0.5);
        Waypoint end = new Waypoint(120.0, 120.0, 1.2);

        List<Waypoint> path = new AStarParkAlgorithm()
                .calculatePathToPark(config, start, end, new Obstacle[0]).getPath();

        assertEquals(0.5, path.get(0).heading, 1e-9);
        assertEquals(1.2, path.get(path.size() - 1).heading, 1e-9);
    }
}
