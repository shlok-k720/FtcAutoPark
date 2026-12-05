/*
 * New test for this port (no Marrow original). Checks that WeaverPedroPath
 * converts Weaver results, routes and curves into the matching Pedro 3.x
 * paths, and that Pose -> Waypoint preserves the heading.
 */
package com.rmsftc.autopark.ftc;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.rmsftc.autopark.follow.weaver.PathCurve;
import com.rmsftc.autopark.follow.weaver.PathRoute;
import com.rmsftc.autopark.follow.weaver.Weaver;
import com.rmsftc.autopark.follow.weaver.WeaverResult;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

public class WeaverPedroPathTest {

    private static final double EPS = 1e-6;

    @BeforeEach
    public void setup() {
        Weaver.resetToDefaults();
    }

    @Test
    public void toPath_singleTarget_returnsAtomicPathWithMatchingEndpoints() {
        // Arrange
        WeaverResult result = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(30, 10, Double.NaN))
                .generate();

        // Act
        Path actual = WeaverPedroPath.toPath(result);

        // Assert
        assertTrue(actual instanceof AtomicPath);
        assertEquals(0.0, actual.get(0).x(), EPS);
        assertEquals(0.0, actual.get(0).y(), EPS);
        assertEquals(30.0, actual.endPose().x(), EPS);
        assertEquals(10.0, actual.endPose().y(), EPS);
    }

    @Test
    public void toPath_twoTargets_returnsCompoundPathWithMatchingEndpoints() {
        // Arrange
        WeaverResult result = Weaver.builder()
                .start(new Waypoint(0, 0, 0))
                .addTarget(new Waypoint(30, 0, Double.NaN))
                .addTarget(new Waypoint(60, 10, Double.NaN))
                .ordered()
                .generate();

        // Act
        Path actual = WeaverPedroPath.toPath(result);

        // Assert
        assertTrue(actual instanceof CompoundPath);
        assertEquals(0.0, actual.get(0).x(), EPS);
        assertEquals(0.0, actual.get(0).y(), EPS);
        assertEquals(60.0, actual.endPose().x(), EPS);
        assertEquals(10.0, actual.endPose().y(), EPS);
    }

    @Test
    public void toPath_lineCurve_returnsAtomicPathWithMatchingEndpoints() {
        // Arrange
        PathCurve curve = new PathCurve(
                Arrays.asList(new Waypoint(5, 5, Double.NaN), new Waypoint(15, 5, Double.NaN)));

        // Act
        Path actual = WeaverPedroPath.toPath(curve);

        // Assert
        assertTrue(actual instanceof AtomicPath);
        assertEquals(5.0, actual.get(0).x(), EPS);
        assertEquals(5.0, actual.get(0).y(), EPS);
        assertEquals(15.0, actual.endPose().x(), EPS);
        assertEquals(5.0, actual.endPose().y(), EPS);
    }

    @Test
    public void toPath_route_returnsSameEndpointsAsTheRoute() {
        // Arrange
        WeaverResult result = Weaver.builder()
                .start(new Waypoint(10, 10, 0))
                .end(new Waypoint(40, 30, Double.NaN))
                .generate();
        PathRoute route = result.getPath();

        // Act
        Path actual = WeaverPedroPath.toPath(route);

        // Assert
        assertEquals(route.get(0).x, actual.get(0).x(), EPS);
        assertEquals(route.get(0).y, actual.get(0).y(), EPS);
        assertEquals(route.get(1.0).x, actual.endPose().x(), EPS);
        assertEquals(route.get(1.0).y, actual.endPose().y(), EPS);
    }

    @Test
    public void toWaypoint_pose_preservesPositionAndHeading() {
        // Act
        Waypoint actual = WeaverPedroPath.toWaypoint(new Pose(3, 4, 0.5));

        // Assert
        assertEquals(3.0, actual.x, EPS);
        assertEquals(4.0, actual.y, EPS);
        assertEquals(0.5, actual.heading, EPS);
    }
}
