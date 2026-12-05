package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Tests for {@link ParkPaths}. */
class ParkPathsTest {

    @Test
    void threeWaypointsBecomeOnePath() {
        List<Waypoint> waypoints = Arrays.asList(
                new Waypoint(24.0, 24.0, 0.0),
                new Waypoint(72.0, 72.0, 0.0),
                new Waypoint(120.0, 120.0, 0.0));

        Path path = ParkPaths.toPedroPath(waypoints);

        // One segment: the CompoundCurve of lines is a single path, so the
        // follower decelerates once, globally.
        assertEquals(1, path.getSegments().size());
        Pose start = path.get(0.0);
        assertEquals(24.0, start.x(), 1e-9);
        assertEquals(24.0, start.y(), 1e-9);
        Pose end = path.endPose();
        assertEquals(120.0, end.x(), 1e-9);
        assertEquals(120.0, end.y(), 1e-9);
        // Tangent heading at the start is the first leg's direction.
        assertEquals(Math.PI / 4.0, path.heading(0.0), 1e-9);
    }

    @Test
    void twoWaypointsBecomeOneLine() {
        List<Waypoint> waypoints = Arrays.asList(
                new Waypoint(24.0, 72.0, 0.0),
                new Waypoint(120.0, 72.0, 0.0));

        Path path = ParkPaths.toPedroPath(waypoints);

        assertEquals(1, path.getSegments().size());
        assertEquals(0.0, path.heading(0.0), 1e-9);
        assertTrue(path.get(0.5).x() > 24.0 && path.get(0.5).x() < 120.0);
    }

    @Test
    void fewerThanTwoWaypointsThrows() {
        assertThrows(IllegalArgumentException.class, () ->
                ParkPaths.toPedroPath(Collections.singletonList(new Waypoint(24.0, 24.0, 0.0))));
        assertThrows(IllegalArgumentException.class, () ->
                ParkPaths.toPedroPath(Collections.emptyList()));
    }
}
