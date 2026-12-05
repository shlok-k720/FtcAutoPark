package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.algorithms.AStarParkAlgorithm;
import com.rmsftc.autopark.algorithms.ParkAlgorithm;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.locationtech.jts.geom.Coordinate;

import java.util.ArrayList;
import java.util.List;

/**
 * One small implementation for following a route through known targets.
 *
 * <p>This is deliberately a SINGLE implementation, not a framework: it
 * sequences the targets and routes each leg with a park algorithm, and
 * nothing else. It is parameterized by the {@link ParkAlgorithm} used for
 * the legs, so the same code works with BOTH A* and Dijkstra — that is
 * the "single/double" of the design. There are no new geometry types: the
 * ordering math is JTS ({@link Coordinate#distance}), obstacles are the
 * library's {@link Obstacle} (already a JTS wrapper), and the leg routing
 * — including obstacle inflation — is the park algorithms' own.
 *
 * <p>Ordering is a greedy nearest-neighbour pass from the current
 * position, by straight-line JTS distance. Greedy is not optimal: the
 * nearest target can sit behind a wall and cost a long detour, and the
 * tour as a whole can be longer than the best order. That is the tradeoff
 * for staying lean — one class, no solver. If the greedy order ever
 * costs real time on the field, the fix is ordering by routed leg
 * length (plan each candidate leg, keep the cheapest) rather than by
 * straight-line distance.
 *
 * <p>An unreachable target does not kill the route: it is reported in
 * {@link TargetRouteResult#getUnvisitedTargets()} and the planner
 * continues with the rest. A target already under the robot (within
 * {@link #ALREADY_THERE_INCHES}) counts as visited with no movement.
 */
public final class TargetRoutePlanner {

    /** A target this close to the current pose counts as already reached. */
    static final double ALREADY_THERE_INCHES = 0.5;

    private TargetRoutePlanner() {
    }

    /** Plans the route with the default leg planner (A*). */
    public static TargetRouteResult plan(RobotConfig config, Waypoint start,
                                         List<Waypoint> targets, Obstacle[] obstacles) {
        return plan(config, start, targets, obstacles, new AStarParkAlgorithm());
    }

    /**
     * Plans a route through the targets: greedy nearest-neighbour order,
     * each leg routed by {@code legPlanner}, legs concatenated with the
     * duplicate joint waypoint dropped.
     *
     * @param legPlanner the park algorithm used for every leg
     * @return the concatenated route plus any targets no leg could reach
     */
    public static TargetRouteResult plan(RobotConfig config, Waypoint start,
                                         List<Waypoint> targets, Obstacle[] obstacles,
                                         ParkAlgorithm legPlanner) {
        if (config == null) {
            throw new NullPointerException("config");
        }
        if (start == null) {
            throw new NullPointerException("start");
        }
        if (targets == null) {
            throw new NullPointerException("targets");
        }
        if (legPlanner == null) {
            throw new NullPointerException("legPlanner");
        }
        for (Waypoint target : targets) {
            if (target == null) {
                throw new IllegalArgumentException("targets must not contain null");
            }
        }
        Obstacle[] safeObstacles = obstacles == null ? new Obstacle[0] : obstacles;

        List<Waypoint> route = new ArrayList<>();
        List<Waypoint> unvisited = new ArrayList<>();
        if (targets.isEmpty()) {
            return new TargetRouteResult(route, unvisited);
        }

        List<Waypoint> remaining = new ArrayList<>(targets);
        Waypoint current = start;
        boolean firstLeg = true;
        while (!remaining.isEmpty()) {
            Waypoint next = nearest(current, remaining);
            remaining.remove(next);
            List<Waypoint> leg = legPlanner
                    .calculatePathToPark(config, current, next, safeObstacles).getPath();
            if (leg.size() < 2) {
                if (jtsDistance(current, next) <= ALREADY_THERE_INCHES) {
                    // Already on the target: visited, no movement needed.
                    current = next;
                    continue;
                }
                unvisited.add(next);
                continue;
            }
            int from = firstLeg ? 0 : 1;
            for (int i = from; i < leg.size(); i++) {
                route.add(leg.get(i));
            }
            firstLeg = false;
            current = next;
        }
        return new TargetRouteResult(route, unvisited);
    }

    /** Greedy nearest neighbour by JTS straight-line distance. */
    private static Waypoint nearest(Waypoint from, List<Waypoint> candidates) {
        Waypoint best = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (Waypoint candidate : candidates) {
            double distance = jtsDistance(from, candidate);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = candidate;
            }
        }
        return best;
    }

    /** Straight-line distance via JTS — no hand-rolled geometry. */
    private static double jtsDistance(Waypoint a, Waypoint b) {
        return new Coordinate(a.x, a.y).distance(new Coordinate(b.x, b.y));
    }
}
