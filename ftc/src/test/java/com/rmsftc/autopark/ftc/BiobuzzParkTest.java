package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.algorithms.DijkstraParkAlgorithm;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

/** Tests for {@link BiobuzzPark} on the BIOBUZZ preset field. */
class BiobuzzParkTest {

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    @Test
    void parkPathGardenToLoading() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        Path path = BiobuzzPark.parkPath(config, start, end);

        assertEquals(1, path.getSegments().size());
        Pose actualStart = path.get(0.0);
        assertEquals(24.0, actualStart.x(), 1e-9);
        assertEquals(72.0, actualStart.y(), 1e-9);
        Pose actualEnd = path.endPose();
        assertEquals(120.0, actualEnd.x(), 1e-9);
        assertEquals(72.0, actualEnd.y(), 1e-9);
    }

    @Test
    void parkPathWithDijkstra() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        Path path = BiobuzzPark.parkPath(config, start, end, new DijkstraParkAlgorithm());

        Pose actualEnd = path.endPose();
        assertEquals(120.0, actualEnd.x(), 1e-9);
        assertEquals(72.0, actualEnd.y(), 1e-9);
    }

    @Test
    void parkPathTrappedThrows() {
        RobotConfig config = robot17();
        // Start pose inside the west hive base.
        Waypoint start = new Waypoint(48.0, 72.0, 0.0);
        Waypoint end = new Waypoint(120.0, 72.0, 0.0);

        assertThrows(NoRouteException.class, () -> BiobuzzPark.parkPath(config, start, end));
    }

    @Test
    void leavePathFromWall() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(5.0, 72.0, 0.3);

        Path path = BiobuzzPark.leavePath(config, start);

        assertEquals(1, path.getSegments().size());
        Pose actualStart = path.get(0.0);
        assertEquals(5.0, actualStart.x(), 1e-9);
        // Clear region starts at half width (8.5) + buffer (3.0) = 11.5 in.
        Pose actualEnd = path.endPose();
        assertEquals(11.5, actualEnd.x(), 1e-9);
        assertEquals(72.0, actualEnd.y(), 1e-9);
    }

    @Test
    void leavePathAlreadyClearThrows() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(72.0, 72.0, 0.0);

        assertThrows(NoRouteException.class, () -> BiobuzzPark.leavePath(config, start));
    }
}
