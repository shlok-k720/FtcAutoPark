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

/** Tests for {@link DijkstraParkAlgorithm} on the BIOBUZZ preset field. */
class DijkstraParkAlgorithmTest {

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

        List<Waypoint> path = new DijkstraParkAlgorithm()
                .calculatePathToPark(config, start, end, new Obstacle[0]).getPath();

        // No obstacles: the visibility graph joins start to end directly.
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

        List<Waypoint> path = new DijkstraParkAlgorithm()
                .calculatePathToPark(config, start, end, obstacles).getPath();

        assertTrue(path.size() > 2, "expected a detour via the lattice, not the direct shot: " + path);
        assertEquals(start.x, path.get(0).x, 1e-9);
        assertEquals(start.y, path.get(0).y, 1e-9);
        assertEquals(end.x, path.get(path.size() - 1).x, 1e-9);
        assertEquals(end.y, path.get(path.size() - 1).y, 1e-9);
        Geometry forbidden = PathfinderSupport.forbiddenSpace(
                obstacles, config, PathfinderSupport.DEFAULT_CLEARANCE_IN);
        assertSegmentClear(path, forbidden);
    }

    @Test
    void intermediateWaypointsAreLatticePoints() {
        RobotConfig config = robot17();
        Obstacle[] obstacles = BiobuzzField.obstacles();
        // Garden side to loading side, straight through both hive bases.
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        List<Waypoint> path = new DijkstraParkAlgorithm()
                .calculatePathToPark(config, start, end, obstacles).getPath();

        assertTrue(path.size() > 2, "expected a detour via the lattice, not the direct shot: " + path);
        // The lattice is 18 / 70.75 / 123.5 on each axis in the 141.5 in
        // field; every intermediate waypoint is a lattice point. On the
        // old 144 in lattice the centre was 72, which matches none of these.
        double[] lattice = {18.0, 70.75, 123.5};
        for (int i = 1; i < path.size() - 1; i++) {
            Waypoint waypoint = path.get(i);
            assertIsLatticeCoordinate(waypoint.x, lattice);
            assertIsLatticeCoordinate(waypoint.y, lattice);
        }
    }

    private static void assertIsLatticeCoordinate(double coordinate, double[] lattice) {
        for (double value : lattice) {
            if (Math.abs(coordinate - value) < 1e-9) {
                return;
            }
        }
        fail("not a lattice coordinate (18 / 70.75 / 123.5): " + coordinate);
    }

    @Test
    void trappedStartReturnsEmpty() {
        RobotConfig config = robot17();
        // Start pose inside the west hive base.
        Waypoint start = new Waypoint(48.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        List<Waypoint> path = new DijkstraParkAlgorithm()
                .calculatePathToPark(config, start, end, BiobuzzField.obstacles()).getPath();

        assertTrue(path.isEmpty());
    }

    @Test
    void samePoseReturnsSingleWaypoint() {
        RobotConfig config = robot17();
        Waypoint pose = new Waypoint(36.0, 36.0, 0.0);

        List<Waypoint> path = new DijkstraParkAlgorithm()
                .calculatePathToPark(config, pose, pose, BiobuzzField.obstacles()).getPath();

        assertEquals(1, path.size());
        assertEquals(pose.x, path.get(0).x, 1e-9);
        assertEquals(pose.y, path.get(0).y, 1e-9);
    }
}
