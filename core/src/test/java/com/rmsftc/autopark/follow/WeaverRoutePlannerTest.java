package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Slim Weaver: ordering, obstacle avoidance, intake standoff.
 */
class WeaverRoutePlannerTest {

    private static final RobotConfig CONFIG = new RobotConfig();
    private static final double DELTA = 1e-6;

    private static Waypoint at(double x, double y) {
        return new Waypoint(x, y, Double.NaN);
    }

    private static double minDistanceTo(List<Waypoint> path, Waypoint target) {
        double best = Double.POSITIVE_INFINITY;
        for (Waypoint waypoint : path) {
            double distance = Math.hypot(waypoint.x - target.x, waypoint.y - target.y);
            best = Math.min(best, distance);
        }
        return best;
    }

    private static List<String> coordinatesOf(List<Waypoint> waypoints) {
        java.util.List<String> coordinates = new java.util.ArrayList<>();
        for (Waypoint waypoint : waypoints) {
            coordinates.add(waypoint.x + "," + waypoint.y);
        }
        return coordinates;
    }

    @Test
    void orderingFindsOptimum() {
        // Five targets, start heading east: greedy takes the nearest
        // first and ends up at 316.8; the optimum is 264.7. (Costs are
        // distance + 10x turn angle; the optimum was checked by
        // exhaustive permutation search.) Five targets is within the
        // brute-force limit, so the planner returns the optimum
        // directly — this used to force greedy + 2-opt via a Config
        // that no longer exists, and is kept as the ordering test.
        Waypoint a = at(77, 83);
        Waypoint b = at(132, 24);
        Waypoint c = at(50, 30);
        Waypoint d = at(90, 67);
        Waypoint e = at(139, 47);
        Waypoint start = new Waypoint(123, 84, 0.0);

        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, start,
                Arrays.asList(a, b, c, d, e), new Obstacle[0]);

        assertEquals(Arrays.asList("139.0,47.0", "132.0,24.0", "90.0,67.0",
                        "77.0,83.0", "50.0,30.0"),
                coordinatesOf(result.getVisitedTargets()));
        assertTrue(result.getUnvisitedTargets().isEmpty());
    }

    @Test
    void obstacleAvoidanceRoutesAroundHive() {
        // Straight across the field, through the west hive base.
        Waypoint start = at(24, 72);
        Waypoint target = at(120, 72);
        Obstacle[] obstacles = BiobuzzField.obstacles();

        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, start,
                Collections.singletonList(target), obstacles);

        List<Waypoint> path = result.getPath();
        assertTrue(path.size() > 2);
        Waypoint end = path.get(path.size() - 1);
        assertEquals(120.0, end.x, DELTA);
        assertEquals(72.0, end.y, DELTA);
        // The detour swings well clear of the straight line.
        double maxDeviation = 0.0;
        for (Waypoint waypoint : path) {
            maxDeviation = Math.max(maxDeviation, Math.abs(waypoint.y - 72.0));
            // No sampled point inside the west hive (45-51, 50-94), with a
            // 1 in margin.
            boolean insideHive = waypoint.x > 44.0 && waypoint.x < 52.0
                    && waypoint.y > 49.0 && waypoint.y < 95.0;
            assertTrue(!insideHive, "path enters the hive at " + waypoint.x + "," + waypoint.y);
        }
        assertTrue(maxDeviation > 15.0, "detour too small: " + maxDeviation);
        assertTrue(result.getUnvisitedTargets().isEmpty());
    }

    @Test
    void pathPassesThroughEachTarget() {
        Waypoint start = at(24, 72);
        Waypoint first = at(72, 72);
        Waypoint second = at(120, 72);

        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, start,
                Arrays.asList(first, second), new Obstacle[0]);

        assertEquals(Arrays.asList("72.0,72.0", "120.0,72.0"),
                coordinatesOf(result.getVisitedTargets()));
        assertTrue(minDistanceTo(result.getPath(), first) < 1.0);
        assertTrue(minDistanceTo(result.getPath(), second) < 1.0);
    }

    @Test
    void unreachableTargetReportedUnvisited() {
        // (48, 72) is inside the west hive; (120, 72) is reachable.
        Waypoint start = at(24, 72);
        Waypoint blocked = at(48, 72);
        Waypoint open = at(120, 72);

        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, start,
                Arrays.asList(blocked, open), BiobuzzField.obstacles());

        assertEquals(Collections.singletonList("120.0,72.0"),
                coordinatesOf(result.getVisitedTargets()));
        assertEquals(Collections.singletonList("48.0,72.0"),
                coordinatesOf(result.getUnvisitedTargets()));
        List<Waypoint> path = result.getPath();
        Waypoint end = path.get(path.size() - 1);
        assertEquals(120.0, end.x, DELTA);
        assertEquals(72.0, end.y, DELTA);
    }

    @Test
    void emptyInputReturnsEmptyPath() {
        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, at(24, 72),
                Collections.emptyList(), new Obstacle[0]);

        assertTrue(result.getPath().isEmpty());
        assertTrue(result.getControlPoints().isEmpty());
        assertTrue(result.getVisitedTargets().isEmpty());
        assertTrue(result.getUnvisitedTargets().isEmpty());
    }

    @Test
    void intakeStandoffShiftsNonLastTarget() {
        // 12 in intake, two targets: the first is approached to a capture
        // point 6 in off the travel line; the last is dead-on.
        Waypoint start = at(24, 72);
        Waypoint first = at(72, 84);
        Waypoint second = at(120, 72);

        FollowResult result = new WeaverRoutePlanner(4.0, 12.0).follow(CONFIG, start,
                Arrays.asList(first, second), new Obstacle[0]);

        // Keypoints sit at every third control point: start, capture of
        // the first target, then the last target dead-on.
        List<Waypoint> controlPoints = result.getControlPoints();
        assertEquals(7, controlPoints.size());
        Waypoint capture = controlPoints.get(3);
        assertEquals(6.0, Math.hypot(capture.x - 72.0, capture.y - 84.0), 0.5);
        assertTrue(capture.y < 84.0, "capture point not shifted toward the travel line");
        Waypoint last = controlPoints.get(6);
        assertEquals(120.0, last.x, DELTA);
        assertEquals(72.0, last.y, DELTA);
    }

    @Test
    void midlineBlocksCrossFieldRouteInAuto() {
        // In autonomous the midline (x = 70.75) is an obstacle, and the
        // walls close off the way around its ends: no leg can be routed
        // from the west side to the east side, so the target is reported
        // unvisited instead of the chain crossing the midline.
        Waypoint start = at(24, 72);
        Waypoint east = at(120, 72);

        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, start,
                Collections.singletonList(east), BiobuzzField.allObstacles(true));

        assertTrue(result.getPath().isEmpty());
        assertEquals(Collections.singletonList("120.0,72.0"),
                coordinatesOf(result.getUnvisitedTargets()));
    }

    @Test
    void crossFieldRouteAllowedInTeleop() {
        // Without the midline obstacle the same route is allowed — but
        // the walls still keep it inside the 141.5x141.5 field.
        Waypoint start = at(24, 72);
        Waypoint east = at(120, 72);

        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, start,
                Collections.singletonList(east), BiobuzzField.allObstacles(false));

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        Waypoint end = path.get(path.size() - 1);
        assertEquals(120.0, end.x, DELTA);
        assertEquals(72.0, end.y, DELTA);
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
    void nearWallStartIsTolerated() {
        // The start (8, 72) sits 8 in from the west wall, inside the
        // wall's clearance band — but the route only has to clear what
        // the start itself already clears (endpoint relief), so the
        // route out is still drivable. A near-wall TARGET is different:
        // see TargetRoutePlannerTest.nearWallTargetReportedUnvisitedWithWalls.
        Waypoint start = at(8, 72);
        Waypoint east = at(120, 72);

        FollowResult result = new WeaverRoutePlanner().follow(CONFIG, start,
                Collections.singletonList(east), BiobuzzField.allObstacles(false));

        assertTrue(result.getUnvisitedTargets().isEmpty());
        List<Waypoint> path = result.getPath();
        Waypoint end = path.get(path.size() - 1);
        assertEquals(120.0, end.x, DELTA);
        assertEquals(72.0, end.y, DELTA);
    }
}
