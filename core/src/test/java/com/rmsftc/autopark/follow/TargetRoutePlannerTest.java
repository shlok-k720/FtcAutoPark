package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.algorithms.DijkstraParkAlgorithm;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Tests for {@link TargetRoutePlanner}. */
class TargetRoutePlannerTest {

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    private static int indexOf(List<Waypoint> path, double x, double y) {
        for (int i = 0; i < path.size(); i++) {
            if (Math.abs(path.get(i).x - x) < 1e-9 && Math.abs(path.get(i).y - y) < 1e-9) {
                return i;
            }
        }
        return -1;
    }

    private static int countOf(List<Waypoint> path, double x, double y) {
        int count = 0;
        for (Waypoint w : path) {
            if (Math.abs(w.x - x) < 1e-9 && Math.abs(w.y - y) < 1e-9) {
                count++;
            }
        }
        return count;
    }

    @Test
    void orderingPicksNearestFirst() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        // Given far-first; the planner must still visit the near one first.
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(120.0, 72.0, 0.0),
                new Waypoint(72.0, 72.0, 0.0));

        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start, targets, BiobuzzField.obstacles());

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        assertTrue(indexOf(path, 72.0, 72.0) >= 0);
        assertTrue(indexOf(path, 120.0, 72.0) > indexOf(path, 72.0, 72.0));
    }

    @Test
    void twoTargetRouteConcatenatesLegs() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(72.0, 72.0, 0.0),
                new Waypoint(120.0, 72.0, 0.0));

        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start, targets, BiobuzzField.obstacles());

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        assertEquals(24.0, path.get(0).x, 1e-9);
        assertEquals(72.0, path.get(0).y, 1e-9);
        assertEquals(120.0, path.get(path.size() - 1).x, 1e-9);
        assertEquals(72.0, path.get(path.size() - 1).y, 1e-9);
        // The joint waypoint is the end of leg 1, not repeated as leg 2's start.
        assertEquals(1, countOf(path, 72.0, 72.0));
    }

    @Test
    void unreachableTargetReportedUnvisited() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        // (48, 72) is inside the west hive base: no leg can reach it.
        Waypoint blocked = new Waypoint(48.0, 72.0, 0.0);
        Waypoint reachable = new Waypoint(120.0, 72.0, 0.0);

        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start, Arrays.asList(blocked, reachable), BiobuzzField.obstacles());

        assertEquals(1, result.getUnvisitedTargets().size());
        assertEquals(48.0, result.getUnvisitedTargets().get(0).x, 1e-9);
        assertEquals(72.0, result.getUnvisitedTargets().get(0).y, 1e-9);
        // The reachable target is still visited.
        List<Waypoint> path = result.getPath();
        assertTrue(!path.isEmpty());
        assertEquals(120.0, path.get(path.size() - 1).x, 1e-9);
        assertEquals(72.0, path.get(path.size() - 1).y, 1e-9);
    }

    @Test
    void emptyTargetListReturnsEmptyPath() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);

        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start, Collections.emptyList(), BiobuzzField.obstacles());

        assertTrue(result.getPath().isEmpty());
        assertTrue(result.getUnvisitedTargets().isEmpty());
    }

    @Test
    void dijkstraLegPlannerWorks() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(72.0, 72.0, 0.0),
                new Waypoint(120.0, 72.0, 0.0));

        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start, targets, BiobuzzField.obstacles(), new DijkstraParkAlgorithm());

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        assertEquals(24.0, path.get(0).x, 1e-9);
        assertEquals(120.0, path.get(path.size() - 1).x, 1e-9);
        assertEquals(72.0, path.get(path.size() - 1).y, 1e-9);
    }

    @Test
    void targetAtStartCountsAsVisited() {
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        List<Waypoint> targets = Arrays.asList(
                new Waypoint(24.0, 72.0, 0.0),
                new Waypoint(120.0, 72.0, 0.0));

        TargetRouteResult result = TargetRoutePlanner.plan(
                config, start, targets, BiobuzzField.obstacles());

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        assertEquals(24.0, path.get(0).x, 1e-9);
        assertEquals(120.0, path.get(path.size() - 1).x, 1e-9);
    }
}
