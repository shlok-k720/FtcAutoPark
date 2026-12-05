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

        FollowResult result = new TargetRoutePlanner().follow(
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

        FollowResult result = new TargetRoutePlanner().follow(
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

        FollowResult result = new TargetRoutePlanner().follow(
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

        FollowResult result = new TargetRoutePlanner().follow(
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

        FollowResult result = new TargetRoutePlanner(new DijkstraParkAlgorithm()).follow(
                config, start, targets, BiobuzzField.obstacles());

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

        FollowResult result = new TargetRoutePlanner().follow(
                config, start, targets, BiobuzzField.obstacles());

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        assertEquals(24.0, path.get(0).x, 1e-9);
        assertEquals(120.0, path.get(path.size() - 1).x, 1e-9);
    }

    @Test
    void midlineBlocksCrossFieldRouteInAuto() {
        // In autonomous the midline (x = 70.75) is an obstacle, and the
        // walls close off the way around its ends: there is no route
        // from the west side to the east side, so the target is reported
        // unvisited instead of a route crossing the midline.
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint east = new Waypoint(120.0, 72.0, 0.0);

        FollowResult result = new TargetRoutePlanner().follow(
                config, start, Collections.singletonList(east),
                BiobuzzField.allObstacles(true));

        assertTrue(result.getPath().isEmpty());
        assertEquals(1, result.getUnvisitedTargets().size());
        assertEquals(120.0, result.getUnvisitedTargets().get(0).x, 1e-9);
    }

    @Test
    void crossFieldRouteAllowedInTeleop() {
        // Without the midline obstacle the same route is allowed — but
        // the walls still keep it inside the 141.5x141.5 field.
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint east = new Waypoint(120.0, 72.0, 0.0);

        FollowResult result = new TargetRoutePlanner().follow(
                config, start, Collections.singletonList(east),
                BiobuzzField.allObstacles(false));

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        assertEquals(120.0, path.get(path.size() - 1).x, 1e-9);
        assertEquals(72.0, path.get(path.size() - 1).y, 1e-9);
        boolean crossedMidline = false;
        for (Waypoint waypoint : path) {
            assertTrue(waypoint.x >= 0.0 && waypoint.x <= 141.5,
                    "waypoint leaves the field: " + waypoint.x + "," + waypoint.y);
            assertTrue(waypoint.y >= 0.0 && waypoint.y <= 141.5,
                    "waypoint leaves the field: " + waypoint.x + "," + waypoint.y);
            crossedMidline |= waypoint.x > BiobuzzField.MIDLINE_X_INCHES;
        }
        assertTrue(crossedMidline, "route never crossed the midline");
    }

    @Test
    void nearWallTargetReportedUnvisitedWithWalls() {
        // (8, 72) is 8 in from the west wall — inside the ~14 in band
        // the inflated wall obstacle blocks — so no leg can reach it,
        // while the in-field target is still visited.
        RobotConfig config = robot17();
        Waypoint start = new Waypoint(24.0, 72.0, 0.0);
        Waypoint nearWall = new Waypoint(8.0, 72.0, 0.0);
        Waypoint reachable = new Waypoint(120.0, 72.0, 0.0);

        FollowResult result = new TargetRoutePlanner().follow(
                config, start, Arrays.asList(nearWall, reachable),
                BiobuzzField.allObstacles(false));

        assertEquals(1, result.getUnvisitedTargets().size());
        assertEquals(8.0, result.getUnvisitedTargets().get(0).x, 1e-9);
        List<Waypoint> path = result.getPath();
        assertTrue(!path.isEmpty());
        assertEquals(120.0, path.get(path.size() - 1).x, 1e-9);
    }
}
