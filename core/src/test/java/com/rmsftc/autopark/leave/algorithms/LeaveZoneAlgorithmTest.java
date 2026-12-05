package com.rmsftc.autopark.leave.algorithms;

import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Tests for {@link LeaveZoneAlgorithm} on the BIOBUZZ preset field. */
class LeaveZoneAlgorithmTest {

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    @Test
    void againstWestWallSlidesOut() {
        RobotConfig config = robot17();
        LeaveZoneAlgorithm leave = new LeaveZoneAlgorithm();
        Waypoint start = new Waypoint(5.0, 72.0, 0.3);

        List<Waypoint> path = leave.calculatePathToLeave(config, start, BiobuzzField.perimeter()).getPath();

        assertEquals(2, path.size());
        // Clear region starts at half width (8.5) + buffer (3.0) = 11.5 in from the wall.
        assertEquals(11.5, path.get(1).x, 1e-9);
        assertEquals(72.0, path.get(1).y, 1e-9);
        assertEquals(0.3, path.get(1).heading, 1e-9);
    }

    @Test
    void alreadyClearReturnsStartOnly() {
        RobotConfig config = robot17();
        LeaveZoneAlgorithm leave = new LeaveZoneAlgorithm();
        Waypoint start = new Waypoint(72.0, 72.0, 0.0);

        List<Waypoint> path = leave.calculatePathToLeave(config, start, BiobuzzField.perimeter()).getPath();

        assertEquals(1, path.size());
        assertEquals(start.x, path.get(0).x, 1e-9);
        assertEquals(start.y, path.get(0).y, 1e-9);
    }

    @Test
    void cornerMovesDiagonally() {
        RobotConfig config = robot17();
        LeaveZoneAlgorithm leave = new LeaveZoneAlgorithm();
        Waypoint start = new Waypoint(5.0, 5.0, 0.0);

        List<Waypoint> path = leave.calculatePathToLeave(config, start, BiobuzzField.perimeter()).getPath();

        assertEquals(2, path.size());
        assertEquals(11.5, path.get(1).x, 1e-9);
        assertEquals(11.5, path.get(1).y, 1e-9);
    }

    @Test
    void customBufferWidensClearRegion() {
        RobotConfig config = robot17();
        LeaveZoneAlgorithm leave = new LeaveZoneAlgorithm();
        FieldPerimeter perimeter = new FieldPerimeter(141.5, 5.0);
        Waypoint start = new Waypoint(10.0, 72.0, 0.0);

        List<Waypoint> path = leave.calculatePathToLeave(config, start, perimeter).getPath();

        assertEquals(2, path.size());
        // Half width (8.5) + custom buffer (5.0) = 13.5 in from the wall.
        assertEquals(13.5, path.get(1).x, 1e-9);
    }

    @Test
    void distanceAndTouching() {
        RobotConfig config = robot17();
        LeaveZoneAlgorithm leave = new LeaveZoneAlgorithm();
        FieldPerimeter perimeter = BiobuzzField.perimeter();

        // Footprint edge 3.5 in past the west wall: touching, distance -3.5.
        assertTrue(leave.isTouchingWall(config, new Waypoint(5.0, 72.0, 0.0), perimeter));
        assertEquals(-3.5, leave.distanceToNearestWall(config, new Waypoint(5.0, 72.0, 0.0), perimeter), 1e-9);
        // Mid-field (the 141.5 in field centre): clear by 62.25 in
        // (70.75 to the nearest wall, minus the 8.5 in half-width).
        assertFalse(leave.isTouchingWall(config, new Waypoint(70.75, 70.75, 0.0), perimeter));
        assertEquals(62.25, leave.distanceToNearestWall(config, new Waypoint(70.75, 70.75, 0.0), perimeter), 1e-9);
    }
}
