package com.rmsftc.autopark.ftc;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.rmsftc.autopark.follow.FollowResult;
import com.rmsftc.autopark.follow.TargetRoutePlanner;
import com.rmsftc.autopark.follow.WeaverRoutePlanner;
import com.rmsftc.autopark.sample.BiobuzzField;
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
 * {@link FollowPedroPath}: one converter for both planners — a leg
 * sequencer result becomes one line-leg path, a smooth-curve result
 * becomes the planner's cubic chain.
 */
class FollowPedroPathTest {

    private static final double DELTA = 1e-6;

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    @Test
    void sequencerResultIsSingleSegmentFromStartToLastTarget() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        FollowResult result = new TargetRoutePlanner().follow(
                config, start,
                Arrays.asList(new Waypoint(72.0, 72.0, 0.0), new Waypoint(120.0, 72.0, 0.0)),
                BiobuzzField.obstacles());

        Path path = FollowPedroPath.toPath(result);

        assertEquals(1, path.getSegments().size());
        Pose actualStart = path.get(0.0);
        assertEquals(24.0, actualStart.x(), 1e-9);
        assertEquals(72.0, actualStart.y(), 1e-9);
        Pose actualEnd = path.endPose();
        assertEquals(120.0, actualEnd.x(), 1e-9);
        assertEquals(72.0, actualEnd.y(), 1e-9);
    }

    @Test
    void smoothResultFollowsTheCubicChain() {
        RobotConfig config = new RobotConfig();
        Waypoint start = new Waypoint(24, 72, 0.0);
        FollowResult result = new WeaverRoutePlanner().follow(config, start,
                Arrays.asList(
                        new Waypoint(72, 72, Double.NaN),
                        new Waypoint(120, 72, Double.NaN)),
                new Obstacle[0]);

        Path path = FollowPedroPath.toPath(result);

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
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        FollowResult result = new TargetRoutePlanner().follow(
                config, start, Collections.emptyList(), BiobuzzField.obstacles());

        assertThrows(NoRouteException.class, () -> FollowPedroPath.toPath(result));
    }

    @Test
    void emptySmoothResultThrowsNoRouteException() {
        FollowResult result = new WeaverRoutePlanner().follow(new RobotConfig(),
                new Waypoint(24, 72, 0.0), Collections.emptyList(), new Obstacle[0]);

        assertThrows(NoRouteException.class, () -> FollowPedroPath.toPath(result));
    }
}
