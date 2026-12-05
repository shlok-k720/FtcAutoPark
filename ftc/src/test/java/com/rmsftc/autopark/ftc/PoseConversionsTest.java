package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.math.Pose;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;

/** Tests for {@link PoseConversions}. */
class PoseConversionsTest {

    @Test
    void roundTripPreservesXYZAndHeading() {
        Waypoint waypoint = new Waypoint(24.0, 72.0, 0.5);

        Pose pose = PoseConversions.toPedro(waypoint);
        assertEquals(24.0, pose.x(), 1e-9);
        assertEquals(72.0, pose.y(), 1e-9);
        assertEquals(0.5, pose.heading(), 1e-9);

        Waypoint back = PoseConversions.toWaypoint(pose);
        assertEquals(waypoint.x, back.x, 1e-9);
        assertEquals(waypoint.y, back.y, 1e-9);
        assertEquals(waypoint.heading, back.heading, 1e-9);
    }

    @Test
    void listConversionKeepsOrder() {
        List<Waypoint> waypoints = Arrays.asList(
                new Waypoint(24.0, 24.0, 0.0),
                new Waypoint(72.0, 72.0, Math.PI / 4.0),
                new Waypoint(120.0, 120.0, Math.PI / 2.0));

        List<Pose> poses = PoseConversions.toPedro(waypoints);
        assertEquals(3, poses.size());
        assertEquals(72.0, poses.get(1).x(), 1e-9);
        assertEquals(Math.PI / 4.0, poses.get(1).heading(), 1e-9);

        List<Waypoint> back = PoseConversions.toWaypoints(poses);
        assertEquals(3, back.size());
        assertEquals(120.0, back.get(2).x, 1e-9);
        assertEquals(Math.PI / 2.0, back.get(2).heading, 1e-9);
    }
}
