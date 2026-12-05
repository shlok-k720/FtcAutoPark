package com.rmsftc.autopark.ftc;

import com.pedropathing.paths.Path;
import com.rmsftc.autopark.follow.WeaverRoutePlanner;
import com.rmsftc.autopark.follow.WeaverRouteResult;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Collections;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * WeaverRoutePedroPath: the Pedro path follows the planner's cubic chain.
 */
class WeaverRoutePedroPathTest {

    private static final double DELTA = 1e-6;

    @Test
    void convertedPathStartsEndsAndPassesThroughTargets() {
        RobotConfig config = new RobotConfig();
        Waypoint start = new Waypoint(24, 72, 0.0);
        WeaverRouteResult result = WeaverRoutePlanner.plan(config, start,
                Arrays.asList(
                        new Waypoint(72, 72, Double.NaN),
                        new Waypoint(120, 72, Double.NaN)),
                new Obstacle[0]);

        Path path = WeaverRoutePedroPath.toPedroPath(result);

        assertEquals(24.0, path.get(0.0).x(), DELTA);
        assertEquals(72.0, path.get(0.0).y(), DELTA);
        assertEquals(120.0, path.endPose().x(), DELTA);
        assertEquals(72.0, path.endPose().y(), DELTA);
        // Two cubics joined at the first target: the midpoint of the
        // compound path is that joint.
        assertEquals(72.0, path.get(0.5).x(), DELTA);
        assertEquals(72.0, path.get(0.5).y(), DELTA);
        assertEquals(2, path.getSegments().size());
        assertTrue(Math.abs(path.endPose().heading()) < DELTA);
    }

    @Test
    void emptyResultThrowsNoRouteException() {
        WeaverRouteResult result = WeaverRoutePlanner.plan(new RobotConfig(),
                new Waypoint(24, 72, 0.0), Collections.emptyList(), new Obstacle[0]);

        assertThrows(NoRouteException.class,
                () -> WeaverRoutePedroPath.toPedroPath(result));
    }
}
