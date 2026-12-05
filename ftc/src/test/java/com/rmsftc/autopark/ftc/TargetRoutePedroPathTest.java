package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.follow.TargetRoutePlanner;
import com.rmsftc.autopark.follow.TargetRouteResult;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Collections;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

/** Tests for {@link TargetRoutePedroPath}. */
class TargetRoutePedroPathTest {

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    @Test
    void convertedPathIsSingleSegmentFromStartToLastTarget() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start,
                Arrays.asList(new Waypoint(72.0, 72.0, 0.0), new Waypoint(120.0, 72.0, 0.0)),
                BiobuzzField.obstacles());

        Path path = TargetRoutePedroPath.toPedroPath(result);

        assertEquals(1, path.getSegments().size());
        Pose actualStart = path.get(0.0);
        assertEquals(24.0, actualStart.x(), 1e-9);
        assertEquals(72.0, actualStart.y(), 1e-9);
        Pose actualEnd = path.endPose();
        assertEquals(120.0, actualEnd.x(), 1e-9);
        assertEquals(72.0, actualEnd.y(), 1e-9);
    }

    @Test
    void emptyRouteThrowsNoRouteException() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start, Collections.emptyList(), BiobuzzField.obstacles());

        assertThrows(NoRouteException.class, () -> TargetRoutePedroPath.toPedroPath(result));
    }
}
