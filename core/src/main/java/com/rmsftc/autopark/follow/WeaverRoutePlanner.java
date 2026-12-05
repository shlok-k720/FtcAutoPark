package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.geom.LinearRing;
import org.locationtech.jts.geom.Point;
import org.locationtech.jts.geom.Polygon;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * A slim reimplementation of Marrow's Weaver route generator
 * (https://github.com/Skeleton-Army/Marrow, MIT, Copyright (c) 2025 Skeleton Army),
 * rewritten lean on JTS.
 *
 * <p>Weaver's algorithm, in one class: order the targets, shift each one to an
 * intake capture point, join the capture points with one smooth Bézier chain,
 * then reroute each part of the chain around obstacles with a visibility graph.
 *
 * <p>What was kept from Weaver:
 * <ul>
 *   <li>Target ordering: brute-force cheapest permutation for 7 or fewer
 *       targets, otherwise greedy nearest-neighbour + 2-opt improvement.
 *       Cost is distance plus {@code turnCostWeight} times the turn angle,
 *       so a route that keeps going straight beats one that turns a lot.
 *   <li>Obstacle avoidance as a visibility graph: boundary samples around
 *       JTS-buffered obstacles, connected by line-of-sight edges, searched
 *       with A* — a genuinely different route from the park algorithms'
 *       grid / lattice search.
 *   <li>Smooth Bézier curves through the ordered targets (a Hermite chain,
 *       handles one third of each span), and an intake standoff before each
 *       target ({@code intakeWidthIn}) so the robot drives up to a ball
 *       instead of through it.
 * </ul>
 *
 * <p>What was dropped (this is the "modify Weaver slightly" part):
 * <ul>
 *   <li>The entire Point/Zone class hierarchy — JTS {@code Coordinate} and
 *       {@code Geometry} do that job. The library's {@link Obstacle} already
 *       wraps a JTS geometry, so there is no second geometry model.
 *   <li>HeadingPolicy, TurnaroundPath, sweep grouping, the WeaverBuilder
 *       facade, and PathConfig's many knobs — one nested {@link Config}
 *       with four fields replaces them. Targets are always approached
 *       heading along the travel direction.
 *   <li>The separate {@code smooth()} pass: the Hermite chain is already
 *       C1-continuous by construction (adjacent cubics share each keypoint's
 *       heading), so re-fitting it added nothing.
 *   <li>{@code fitAlongLegs}: when the fitted route still clips an obstacle,
 *       the fallback is the unsmoothed fit of the first route, exactly as in
 *       Weaver's last line.
 * </ul>
 *
 * <p>Java 8, no {@code java.time}, no {@code List.of}. Core imports no Pedro
 * or FTC SDK types. The ftc converter is {@code WeaverRoutePedroPath}.
 */
public final class WeaverRoutePlanner {

    private static final GeometryFactory FACTORY = new GeometryFactory();

    private static final int MAX_BRUTE_FORCE_ORDER_LIMIT = 7;
    private static final int TWO_OPT_PASSES = 8;
    private static final int TWO_OPT_MAX_TARGETS = 200;
    private static final int SEGMENT_CHECKS = 12;
    private static final int SMOOTH_SAMPLES = 100;
    private static final int MAX_INFLATE_ATTEMPTS = 10;
    private static final int CORNER_SAMPLES = 8;
    private static final int RADIAL_SAMPLES = 24;
    private static final int DENSE_RING_VERTICES = 12;
    private static final int SAMPLES_PER_CUBIC = 16;
    private static final double GRADIENT_EPS = 1e-3;
    private static final double SEED_PAD = 0.75;
    private static final double MIN_TANGENT_BASELINE = 1.0;
    private static final double ALREADY_THERE_INCHES = 0.5;
    private static final double EPSILON = 1e-9;

    /** Small config for the planner: clearance, intake width, ordering weights. */
    public static final class Config {
        private double clearanceIn = 4.0;
        private double intakeWidthIn = 0.0;
        private double turnCostWeight = 10.0;
        private int bruteForceOrderLimit = MAX_BRUTE_FORCE_ORDER_LIMIT;

        /** How far from a wall an obstacle boundary keeps the robot, in inches. */
        public double getClearanceIn() {
            return clearanceIn;
        }

        public Config clearanceIn(double clearanceIn) {
            this.clearanceIn = requireFinite("clearanceIn", clearanceIn);
            return this;
        }

        /** Width of the intake, in inches: each non-last target is approached
         * to a capture point this far before it (half the width off the
         * travel line). 0 means drive dead-on to every target. */
        public double getIntakeWidthIn() {
            return intakeWidthIn;
        }

        public Config intakeWidthIn(double intakeWidthIn) {
            this.intakeWidthIn = requireFinite("intakeWidthIn", intakeWidthIn);
            return this;
        }

        /** Weight of the turn angle (radians) in the ordering cost. 0 orders
         * by distance only; higher values prefer routes that keep going
         * straight. */
        public double getTurnCostWeight() {
            return turnCostWeight;
        }

        public Config turnCostWeight(double turnCostWeight) {
            this.turnCostWeight = requireFinite("turnCostWeight", turnCostWeight);
            return this;
        }

        /** Targets at or below this count are ordered by exhaustive
         * permutation search. Clamped to [0, 7]; larger counts use
         * greedy nearest-neighbour + 2-opt. */
        public int getBruteForceOrderLimit() {
            return bruteForceOrderLimit;
        }

        public Config bruteForceOrderLimit(int bruteForceOrderLimit) {
            this.bruteForceOrderLimit = Math.max(0,
                    Math.min(MAX_BRUTE_FORCE_ORDER_LIMIT, bruteForceOrderLimit));
            return this;
        }

        private static double requireFinite(String name, double value) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException(name + " must be finite: " + value);
            }
            return value;
        }
    }

    private WeaverRoutePlanner() {
    }

    /** Plan with default config: 4 in clearance, no intake standoff. */
    public static WeaverRouteResult plan(RobotConfig config, Waypoint start,
                                         List<Waypoint> targets, Obstacle[] obstacles) {
        return plan(config, start, targets, obstacles, new Config());
    }

    public static WeaverRouteResult plan(RobotConfig config, Waypoint start,
                                         List<Waypoint> targets, Obstacle[] obstacles,
                                         Config routeConfig) {
        if (config == null) {
            throw new NullPointerException("config");
        }
        if (start == null) {
            throw new NullPointerException("start");
        }
        if (targets == null) {
            throw new NullPointerException("targets");
        }
        if (routeConfig == null) {
            throw new NullPointerException("routeConfig");
        }
        for (Waypoint target : targets) {
            if (target == null) {
                throw new IllegalArgumentException("targets contains a null entry");
            }
        }
        Obstacle[] safeObstacles = obstacles == null ? new Obstacle[0] : obstacles;
        List<Geometry> polygons = flattenObstacles(safeObstacles);

        double halfWidth = config.getBotWidth() / 2.0;
        double halfHeight = config.getBotLength() / 2.0;
        double clearance = routeConfig.getClearanceIn();
        double intakeHalfWidth = routeConfig.getIntakeWidthIn() / 2.0;

        // 1. Order the targets.
        List<Waypoint> ordered = orderTargets(start, targets, routeConfig);

        // 2. Drop targets the robot cannot reach: a target is blocked when the
        // robot's footprint at it, grown by the clearance, touches an obstacle.
        List<Waypoint> unvisited = new ArrayList<>();
        List<Waypoint> reachable = new ArrayList<>();
        Coordinate previousRaw = coord(start);
        for (Waypoint target : ordered) {
            Coordinate raw = coord(target);
            double heading = bearing(previousRaw, raw);
            if (isTargetBlocked(raw, heading, polygons, halfWidth, halfHeight, clearance)) {
                unvisited.add(target);
            } else {
                reachable.add(target);
                previousRaw = raw;
            }
        }

        // 3. Keypoints: the start, then one capture point per reachable target.
        // A target within half an inch of the previous keypoint is already
        // reached — it counts as visited without adding a degenerate keypoint.
        // The last target is always dead-on; earlier ones are shifted to the
        // intake capture point, unless that point is blocked.
        List<Coordinate> keypoints = new ArrayList<>();
        keypoints.add(coord(start));
        List<Double> headings = new ArrayList<>();
        headings.add(0.0);
        List<Waypoint> visited = new ArrayList<>();
        previousRaw = coord(start);
        for (int i = 0; i < reachable.size(); i++) {
            Waypoint target = reachable.get(i);
            Coordinate raw = coord(target);
            if (raw.distance(keypoints.get(keypoints.size() - 1)) <= ALREADY_THERE_INCHES) {
                visited.add(target);
                previousRaw = raw;
                continue;
            }
            double heading = bearing(previousRaw, raw);
            Coordinate centre;
            if (intakeHalfWidth <= EPSILON || i == reachable.size() - 1) {
                centre = raw;
            } else {
                Coordinate nextRaw = coord(reachable.get(i + 1));
                centre = solveIntakeCapturePoint(raw, heading, intakeHalfWidth,
                        previousRaw, nextRaw);
                if (isTargetBlocked(centre, heading, polygons, halfWidth, halfHeight, clearance)) {
                    centre = raw;
                }
            }
            keypoints.add(centre);
            headings.add(heading);
            visited.add(target);
            previousRaw = raw;
        }

        if (keypoints.size() == 1) {
            // Nothing to drive to: every target was blocked, or already there.
            return new WeaverRouteResult(Collections.emptyList(), Collections.emptyList(),
                    visited, unvisited);
        }
        if (Double.isNaN(start.heading)) {
            headings.set(0, bearing(keypoints.get(0), keypoints.get(1)));
        } else {
            headings.set(0, start.heading);
        }

        // 4. One smooth Bézier chain through the keypoints.
        List<Coordinate> controlPoints = hermiteChain(keypoints, headings);

        // 5. Reroute the chain around obstacles, keeping the keypoints fixed.
        controlPoints = routeCurve(controlPoints, keypoints, headings.get(0),
                headings.get(headings.size() - 1), polygons, halfWidth, halfHeight, clearance);

        // 6. Sample the chain into waypoints with tangent headings.
        List<Waypoint> path = sampleChain(controlPoints);
        List<Waypoint> controlPointWaypoints = new ArrayList<>();
        for (Coordinate c : controlPoints) {
            controlPointWaypoints.add(new Waypoint(c.x, c.y, Double.NaN));
        }
        return new WeaverRouteResult(path, controlPointWaypoints, visited, unvisited);
    }

    // ------------------------------------------------------------------ ordering

    /** Brute-force for 7 or fewer targets, else greedy nearest + 2-opt. */
    private static List<Waypoint> orderTargets(Waypoint start, List<Waypoint> targets,
                                               Config routeConfig) {
        List<Waypoint> ordered = new ArrayList<>(targets);
        if (ordered.size() <= 1) {
            return ordered;
        }
        double turnCostWeight = routeConfig.getTurnCostWeight();
        if (ordered.size() <= routeConfig.getBruteForceOrderLimit()) {
            return bruteForceOrder(start, ordered, turnCostWeight);
        }
        greedyOrder(start, ordered);
        twoOpt(start, ordered, turnCostWeight);
        return ordered;
    }

    private static List<Waypoint> bruteForceOrder(Waypoint start, List<Waypoint> targets,
                                                  double turnCostWeight) {
        List<Waypoint> best = new ArrayList<>(targets);
        double[] bestCost = {pathCost(start, best, turnCostWeight)};
        permute(start, targets, 0, turnCostWeight, best, bestCost);
        return best;
    }

    private static void permute(Waypoint start, List<Waypoint> order, int index,
                                double turnCostWeight, List<Waypoint> best, double[] bestCost) {
        if (index == order.size()) {
            double cost = pathCost(start, order, turnCostWeight);
            if (cost < bestCost[0]) {
                bestCost[0] = cost;
                best.clear();
                best.addAll(order);
            }
            return;
        }
        for (int i = index; i < order.size(); i++) {
            Collections.swap(order, index, i);
            permute(start, order, index + 1, turnCostWeight, best, bestCost);
            Collections.swap(order, index, i);
        }
    }

    /** Greedy nearest-neighbour by distance, in place. */
    private static void greedyOrder(Waypoint start, List<Waypoint> order) {
        Coordinate current = coord(start);
        for (int i = 0; i < order.size(); i++) {
            int nearest = i;
            double bestDistance = Double.POSITIVE_INFINITY;
            for (int j = i; j < order.size(); j++) {
                double distance = coord(order.get(j)).distance(current);
                if (distance < bestDistance) {
                    bestDistance = distance;
                    nearest = j;
                }
            }
            Collections.swap(order, i, nearest);
            current = coord(order.get(i));
        }
    }

    /** 2-opt improvement: reverse any sublist that lowers the cost. */
    private static void twoOpt(Waypoint start, List<Waypoint> order, double turnCostWeight) {
        if (order.size() > TWO_OPT_MAX_TARGETS) {
            return;
        }
        double bestCost = pathCost(start, order, turnCostWeight);
        for (int pass = 0; pass < TWO_OPT_PASSES; pass++) {
            boolean improved = false;
            for (int i = 0; i < order.size(); i++) {
                for (int j = i + 1; j < order.size(); j++) {
                    Collections.reverse(order.subList(i, j + 1));
                    double cost = pathCost(start, order, turnCostWeight);
                    if (cost < bestCost - 1e-9) {
                        bestCost = cost;
                        improved = true;
                    } else {
                        Collections.reverse(order.subList(i, j + 1));
                    }
                }
            }
            if (!improved) {
                return;
            }
        }
    }

    /** Distance plus turnCostWeight times the turn angle at each step. */
    private static double pathCost(Waypoint start, List<Waypoint> order, double turnCostWeight) {
        Coordinate current = coord(start);
        double heading = start.heading;
        double cost = 0.0;
        for (Waypoint target : order) {
            Coordinate position = coord(target);
            double legHeading = bearing(current, position);
            double turn = Double.isNaN(heading) ? 0.0
                    : Math.abs(normalizeAngle(legHeading - heading));
            cost += current.distance(position) + turnCostWeight * turn;
            current = position;
            heading = legHeading;
        }
        return cost;
    }

    // ------------------------------------------------------------ blocked targets

    /** A target is blocked when the robot's footprint there, grown by the
     * clearance, intersects any obstacle. */
    private static boolean isTargetBlocked(Coordinate point, double heading,
                                           List<Geometry> polygons,
                                           double halfWidth, double halfHeight,
                                           double clearance) {
        Polygon footprint = footprintPolygon(point, heading, halfWidth, halfHeight);
        for (Geometry polygon : polygons) {
            if (footprint.intersects(polygon.buffer(clearance))) {
                return true;
            }
        }
        return false;
    }

    /** The robot's rectangular footprint, centred at the point, rotated by
     * the heading (0 = +x, turning towards +y). */
    private static Polygon footprintPolygon(Coordinate centre, double heading,
                                            double halfWidth, double halfHeight) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        Coordinate[] corners = new Coordinate[5];
        double[][] offsets = {
                {halfWidth, halfHeight}, {-halfWidth, halfHeight},
                {-halfWidth, -halfHeight}, {halfWidth, -halfHeight},
                {halfWidth, halfHeight}
        };
        for (int i = 0; i < 5; i++) {
            double dx = offsets[i][0];
            double dy = offsets[i][1];
            corners[i] = new Coordinate(
                    centre.x + dx * cos - dy * sin,
                    centre.y + dx * sin + dy * cos);
        }
        LinearRing ring = FACTORY.createLinearRing(corners);
        return FACTORY.createPolygon(ring, null);
    }

    /** The intake capture point: the point nearest the target that the robot
     * reaches without its intake passing over the target. The target must
     * land on the intake line — along the travel direction and within half
     * the intake width sideways — so the robot stops with the ball centred
     * in front of it. Ported from Weaver's solveIntakeCapturePoint. */
    private static Coordinate solveIntakeCapturePoint(Coordinate target, double heading,
                                                      double halfWidth,
                                                      Coordinate previousRaw,
                                                      Coordinate nextRaw) {
        double lateralX = Math.sin(heading);
        double lateralY = -Math.cos(heading);
        double travelX = nextRaw.x - previousRaw.x;
        double travelY = nextRaw.y - previousRaw.y;
        double denominator = lateralX * travelY - lateralY * travelX;
        if (Math.abs(denominator) < EPSILON) {
            return new Coordinate(target);
        }
        double lateralOffset = ((previousRaw.x - target.x) * travelY
                - (previousRaw.y - target.y) * travelX) / denominator;
        lateralOffset = Math.max(-halfWidth, Math.min(halfWidth, lateralOffset));
        return new Coordinate(
                target.x + lateralOffset * lateralX,
                target.y + lateralOffset * lateralY);
    }

    // ------------------------------------------------------- Bézier chain

    /** One smooth cubic Hermite chain through the keypoints: each cubic's
     * handles point along the stored heading at each end, one third of the
     * span long. Adjacent cubics share a keypoint's heading, so the chain
     * is C1-continuous by construction. */
    private static List<Coordinate> hermiteChain(List<Coordinate> keypoints,
                                                 List<Double> headings) {
        if (keypoints.size() == 2) {
            return twoPointCubic(keypoints.get(0), keypoints.get(1),
                    headings.get(0), headings.get(1));
        }
        List<Coordinate> chain = new ArrayList<>();
        for (int i = 0; i + 1 < keypoints.size(); i++) {
            List<Coordinate> cubic = twoPointCubic(keypoints.get(i), keypoints.get(i + 1),
                    headings.get(i), headings.get(i + 1));
            if (i == 0) {
                chain.addAll(cubic);
            } else {
                chain.addAll(cubic.subList(1, cubic.size()));
            }
        }
        return chain;
    }

    private static List<Coordinate> twoPointCubic(Coordinate start, Coordinate end,
                                                  double startHeading, double endHeading) {
        double span = start.distance(end);
        double handleLength = span / 3.0;
        return Arrays.asList(
                new Coordinate(start),
                new Coordinate(start.x + Math.cos(startHeading) * handleLength,
                        start.y + Math.sin(startHeading) * handleLength),
                new Coordinate(end.x - Math.cos(endHeading) * handleLength,
                        end.y - Math.sin(endHeading) * handleLength),
                new Coordinate(end));
    }

    /** Sample the chain into waypoints with tangent headings: 16 per cubic,
     * plus the final endpoint. */
    private static List<Waypoint> sampleChain(List<Coordinate> controlPoints) {
        List<Waypoint> path = new ArrayList<>();
        int cubics = (controlPoints.size() - 1) / 3;
        for (int c = 0; c < cubics; c++) {
            Coordinate p0 = controlPoints.get(3 * c);
            Coordinate p1 = controlPoints.get(3 * c + 1);
            Coordinate p2 = controlPoints.get(3 * c + 2);
            Coordinate p3 = controlPoints.get(3 * c + 3);
            for (int s = 0; s < SAMPLES_PER_CUBIC; s++) {
                double t = (double) s / SAMPLES_PER_CUBIC;
                path.add(evalCubic(p0, p1, p2, p3, t));
            }
        }
        Coordinate last = controlPoints.get(controlPoints.size() - 1);
        Coordinate beforeLast = controlPoints.get(controlPoints.size() - 2);
        path.add(new Waypoint(last.x, last.y, bearing(beforeLast, last)));
        return path;
    }

    private static Waypoint evalCubic(Coordinate p0, Coordinate p1, Coordinate p2,
                                      Coordinate p3, double t) {
        double u = 1.0 - t;
        double x = u * u * u * p0.x + 3 * u * u * t * p1.x + 3 * u * t * t * p2.x + t * t * t * p3.x;
        double y = u * u * u * p0.y + 3 * u * u * t * p1.y + 3 * u * t * t * p2.y + t * t * t * p3.y;
        return new Waypoint(x, y, cubicHeading(p0, p1, p2, p3, t));
    }

    /** Tangent heading of a cubic at t, by its derivative; when the
     * derivative vanishes (a degenerate cubic) the chord direction is used. */
    private static double cubicHeading(Coordinate p0, Coordinate p1, Coordinate p2,
                                       Coordinate p3, double t) {
        double u = 1.0 - t;
        double dx = 3 * u * u * (p1.x - p0.x) + 6 * u * t * (p2.x - p1.x) + 3 * t * t * (p3.x - p2.x);
        double dy = 3 * u * u * (p1.y - p0.y) + 6 * u * t * (p2.y - p1.y) + 3 * t * t * (p3.y - p2.y);
        if (Math.hypot(dx, dy) > 1e-9) {
            return Math.atan2(dy, dx);
        }
        if (Math.hypot(p3.x - p0.x, p3.y - p0.y) > 1e-9) {
            return Math.atan2(p3.y - p0.y, p3.x - p0.x);
        }
        return 0.0;
    }

    // ---------------------------------------------------- obstacle avoidance

    /** Reroute the chain around obstacles, keeping the keypoints fixed.
     * If the chain is already clear it is kept as-is. Otherwise a
     * visibility-graph route is fitted per attempt, inflating the padding
     * by 0.5 in each time, up to 10 attempts; if no fitted route validates,
     * the unsmoothed fit of the first route is returned. */
    private static List<Coordinate> routeCurve(List<Coordinate> chain,
                                               List<Coordinate> keypoints,
                                               double startHeading, double endHeading,
                                               List<Geometry> polygons,
                                               double halfWidth, double halfHeight,
                                               double clearance) {
        if (isChainClear(chain, keypoints, polygons, halfWidth, halfHeight, clearance, 0.0)) {
            return chain;
        }
        List<List<Coordinate>> routes = new ArrayList<>();
        double padding = 0.0;
        for (int attempt = 0; attempt < MAX_INFLATE_ATTEMPTS; attempt++) {
            List<Coordinate> waypoints = collectWaypoints(keypoints, polygons,
                    halfWidth, halfHeight, clearance, padding);
            if (waypoints == null) {
                break;
            }
            routes.add(waypoints);
            List<Coordinate> curve = fit(waypoints, startHeading, endHeading, true);
            if (isChainClear(curve, keypoints, polygons, halfWidth, halfHeight, clearance, 0.0)) {
                return curve;
            }
            padding += 0.5;
        }
        if (routes.isEmpty()) {
            return chain;
        }
        return fit(routes.get(0), startHeading, endHeading, false);
    }

    /** Waypoints through every keypoint pair, detouring around obstacles. */
    private static List<Coordinate> collectWaypoints(List<Coordinate> keypoints,
                                                     List<Geometry> polygons,
                                                     double halfWidth, double halfHeight,
                                                     double clearance, double extra) {
        List<Coordinate> waypoints = new ArrayList<>();
        for (int i = 0; i + 1 < keypoints.size(); i++) {
            List<Coordinate> segment = routeSegmentWaypoints(keypoints.get(i),
                    keypoints.get(i + 1), polygons, halfWidth, halfHeight, clearance, extra);
            if (segment == null) {
                return null;
            }
            if (i == 0) {
                waypoints.addAll(segment);
            } else {
                waypoints.addAll(segment.subList(1, segment.size()));
            }
        }
        return waypoints;
    }

    private static List<Coordinate> routeSegmentWaypoints(Coordinate start, Coordinate end,
                                                          List<Geometry> polygons,
                                                          double halfWidth, double halfHeight,
                                                          double clearance, double extra) {
        List<EndpointRelief> reliefs = Arrays.asList(
                EndpointRelief.at(start, polygons),
                EndpointRelief.at(end, polygons));
        if (isSegmentClear(start, end, polygons, halfWidth, halfHeight, clearance, extra,
                reliefs)) {
            return Arrays.asList(new Coordinate(start), new Coordinate(end));
        }
        List<Coordinate> nodes = new ArrayList<>();
        nodes.add(new Coordinate(start));
        nodes.add(new Coordinate(end));
        for (Geometry polygon : polygons) {
            double heading = bearing(start, end);
            nodes.addAll(sampleBoundary(polygon, heading, halfWidth, halfHeight,
                    clearance, extra));
        }
        List<Integer> route = shortestPath(0, 1, nodes, polygons, halfWidth, halfHeight,
                clearance, extra, reliefs);
        if (route == null) {
            return null;
        }
        List<Coordinate> waypoints = new ArrayList<>();
        for (int index : route) {
            waypoints.add(nodes.get(index));
        }
        return waypoints;
    }

    /** A* over the visibility graph: an edge exists when the straight
     * segment between two nodes clears every obstacle. */
    private static List<Integer> shortestPath(int start, int goal, List<Coordinate> nodes,
                                              List<Geometry> polygons,
                                              double halfWidth, double halfHeight,
                                              double clearance, double extra,
                                              List<EndpointRelief> reliefs) {
        int count = nodes.size();
        double[] distances = new double[count];
        Arrays.fill(distances, Double.POSITIVE_INFINITY);
        distances[start] = 0.0;
        int[] previousNode = new int[count];
        Arrays.fill(previousNode, -1);
        boolean[] visited = new boolean[count];
        for (int step = 0; step < count; step++) {
            int current = -1;
            double bestScore = Double.POSITIVE_INFINITY;
            for (int i = 0; i < count; i++) {
                if (visited[i] || distances[i] == Double.POSITIVE_INFINITY) {
                    continue;
                }
                double score = distances[i] + nodes.get(i).distance(nodes.get(goal));
                if (score < bestScore) {
                    bestScore = score;
                    current = i;
                }
            }
            if (current == -1) {
                return null;
            }
            visited[current] = true;
            if (current == goal) {
                break;
            }
            for (int neighbor = 0; neighbor < count; neighbor++) {
                if (neighbor == current || visited[neighbor]) {
                    continue;
                }
                double edgeLength = nodes.get(current).distance(nodes.get(neighbor));
                if (distances[current] + edgeLength >= distances[neighbor]) {
                    continue;
                }
                if (isSegmentClear(nodes.get(current), nodes.get(neighbor), polygons,
                        halfWidth, halfHeight, clearance, extra,
                        edgeReliefs(current, neighbor, start, goal, reliefs))) {
                    distances[neighbor] = distances[current] + edgeLength;
                    previousNode[neighbor] = current;
                }
            }
        }
        if (previousNode[goal] == -1 && start != goal) {
            return null;
        }
        List<Integer> route = new ArrayList<>();
        int at = goal;
        while (at != -1) {
            route.add(0, at);
            at = previousNode[at];
        }
        return route;
    }

    private static List<EndpointRelief> edgeReliefs(int from, int to, int start, int goal,
                                                    List<EndpointRelief> reliefs) {
        List<EndpointRelief> edge = new ArrayList<>();
        if (from == start || to == start) {
            edge.add(reliefs.get(0));
        }
        if (from == goal || to == goal) {
            edge.add(reliefs.get(1));
        }
        return edge;
    }

    /** Boundary samples around one obstacle, pushed outward by the footprint
     * radius plus clearance plus padding. Rectangles get a fan of samples
     * around each corner (where the robot swings around) plus one per edge
     * midpoint; dense rings (a buffered circle is a 32-gon) get 24 radial
     * samples instead, since they have no corners to fan around. */
    private static List<Coordinate> sampleBoundary(Geometry polygon, double heading,
                                                   double halfWidth, double halfHeight,
                                                   double clearance, double extra) {
        List<Coordinate> samples = new ArrayList<>();
        Coordinate[] ring = exteriorRing(polygon);
        if (ring == null || ring.length < 3) {
            return samples;
        }
        Coordinate centre = polygon.getCentroid().getCoordinate();
        if (ring.length <= DENSE_RING_VERTICES) {
            for (int i = 0; i < ring.length; i++) {
                Coordinate corner = ring[i];
                Coordinate previous = ring[(i + ring.length - 1) % ring.length];
                Coordinate next = ring[(i + 1) % ring.length];
                double previousAngle = outwardNormalAngle(previous, corner, centre);
                double nextAngle = outwardNormalAngle(corner, next, centre);
                double sweep = nextAngle - previousAngle;
                while (sweep <= 0.0) {
                    sweep += 2 * Math.PI;
                }
                for (int k = 0; k <= CORNER_SAMPLES; k++) {
                    double theta = previousAngle + sweep * k / CORNER_SAMPLES;
                    double offset = footprintRadius(theta - heading, halfWidth, halfHeight)
                            + clearance + extra + SEED_PAD;
                    samples.add(new Coordinate(
                            corner.x + Math.cos(theta) * offset,
                            corner.y + Math.sin(theta) * offset));
                }
                double edgeAngle = outwardNormalAngle(corner, next, centre);
                double offset = footprintRadius(edgeAngle - heading, halfWidth, halfHeight)
                        + clearance + extra + SEED_PAD;
                double midX = (corner.x + next.x) / 2.0;
                double midY = (corner.y + next.y) / 2.0;
                samples.add(new Coordinate(
                        midX + Math.cos(edgeAngle) * offset,
                        midY + Math.sin(edgeAngle) * offset));
            }
        } else {
            double radialStep = 2 * Math.PI / RADIAL_SAMPLES;
            for (int k = 0; k < RADIAL_SAMPLES; k++) {
                Coordinate vertex = ring[(int) ((long) k * ring.length / RADIAL_SAMPLES)];
                double radialAngle = Math.atan2(vertex.y - centre.y, vertex.x - centre.x);
                double offset = (footprintRadius(radialAngle - heading, halfWidth, halfHeight)
                        + clearance + extra + SEED_PAD) / Math.cos(Math.PI / RADIAL_SAMPLES);
                samples.add(new Coordinate(
                        vertex.x + Math.cos(radialAngle) * offset,
                        vertex.y + Math.sin(radialAngle) * offset));
            }
        }
        return samples;
    }

    /** The exterior ring of a polygon, without the closing duplicate. */
    private static Coordinate[] exteriorRing(Geometry geometry) {
        if (geometry instanceof Polygon) {
            Coordinate[] ring = ((Polygon) geometry).getExteriorRing().getCoordinates();
            return Arrays.copyOf(ring, ring.length - 1);
        }
        return null;
    }

    /** Angle of the outward normal of edge a->b, away from the centre. */
    private static double outwardNormalAngle(Coordinate a, Coordinate b, Coordinate centre) {
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double length = Math.hypot(dx, dy);
        if (length < EPSILON) {
            return 0.0;
        }
        double nx = dy / length;
        double ny = -dx / length;
        double midX = (a.x + b.x) / 2.0;
        double midY = (a.y + b.y) / 2.0;
        if ((centre.x - midX) * nx + (centre.y - midY) * ny > 0) {
            nx = -nx;
            ny = -ny;
        }
        return Math.atan2(ny, nx);
    }

    /** Fit a smooth cubic chain through the route waypoints. With smoothing,
     * the heading at each intermediate waypoint is the corner tangent of
     * the legs around it; without it, the heading follows the next leg. */
    private static List<Coordinate> fit(List<Coordinate> route, double startHeading,
                                        double endHeading, boolean smooth) {
        if (route.size() == 2) {
            return twoPointCubic(route.get(0), route.get(1), startHeading, endHeading);
        }
        List<Double> headings = new ArrayList<>();
        headings.add(startHeading);
        for (int i = 1; i + 1 < route.size(); i++) {
            headings.add(headingFor(route.get(i - 1), route.get(i), route.get(i + 1), smooth));
        }
        headings.add(endHeading);
        return hermiteChain(route, headings);
    }

    private static double headingFor(Coordinate previous, Coordinate point, Coordinate next,
                                     boolean smooth) {
        if (!smooth) {
            return bearing(point, next);
        }
        return cornerTangent(previous, point, next);
    }

    private static double cornerTangent(Coordinate previous, Coordinate point,
                                        Coordinate next) {
        double incoming = bearing(previous, point);
        double outgoing = bearing(point, next);
        double delta = normalizeAngle(outgoing - incoming);
        double outgoingLength = point.distance(next);
        double incomingLength = previous.distance(point);
        double cornerAngle = Math.abs(delta) > Math.PI / 2.0
                ? Math.PI - Math.abs(delta) : Math.abs(delta);
        if (outgoingLength <= EPSILON || incomingLength <= EPSILON || cornerAngle < EPSILON) {
            return bearing(previous, next);
        }
        double ratio = Math.max(MIN_TANGENT_BASELINE / incomingLength,
                MIN_TANGENT_BASELINE / outgoingLength);
        double scale = Math.min(1.0, Math.min(1.0 / ratio,
                Math.abs(Math.cos(cornerAngle / 2.0)) / Math.sin(cornerAngle / 2.0)));
        double bx = Math.cos(incoming) + scale * Math.cos(outgoing);
        double by = Math.sin(incoming) + scale * Math.sin(outgoing);
        if (Math.hypot(bx, by) < 1e-9) {
            return bearing(previous, next);
        }
        return Math.atan2(by, bx);
    }

    /** Is the whole chain clear? Every cubic is sampled at 100 points; a
     * point must clear every obstacle, except near a keypoint inside an
     * obstacle's clearance, where the relief forgives it. */
    private static boolean isChainClear(List<Coordinate> controlPoints,
                                        List<Coordinate> keypoints,
                                        List<Geometry> polygons,
                                        double halfWidth, double halfHeight,
                                        double clearance, double extra) {
        List<EndpointRelief> reliefs = new ArrayList<>();
        for (Coordinate keypoint : keypoints) {
            reliefs.add(EndpointRelief.at(keypoint, polygons));
        }
        int cubics = (controlPoints.size() - 1) / 3;
        for (int c = 0; c < cubics; c++) {
            Coordinate p0 = controlPoints.get(3 * c);
            Coordinate p1 = controlPoints.get(3 * c + 1);
            Coordinate p2 = controlPoints.get(3 * c + 2);
            Coordinate p3 = controlPoints.get(3 * c + 3);
            List<EndpointRelief> touching = new ArrayList<>();
            for (EndpointRelief relief : reliefs) {
                if (relief.isAt(p0) || relief.isAt(p3)) {
                    touching.add(relief);
                }
            }
            for (int s = 0; s <= SMOOTH_SAMPLES; s++) {
                double t = (double) s / SMOOTH_SAMPLES;
                Waypoint sample = evalCubic(p0, p1, p2, p3, t);
                if (!isPointClear(new Coordinate(sample.x, sample.y), sample.heading,
                        polygons, halfWidth, halfHeight, clearance, extra, touching)) {
                    return false;
                }
            }
        }
        return true;
    }

    /** Is the straight segment clear? Checked at 12 evenly spaced points. */
    private static boolean isSegmentClear(Coordinate start, Coordinate end,
                                          List<Geometry> polygons,
                                          double halfWidth, double halfHeight,
                                          double clearance, double extra,
                                          List<EndpointRelief> reliefs) {
        double heading = bearing(start, end);
        for (int i = 0; i <= SEGMENT_CHECKS; i++) {
            double t = (double) i / SEGMENT_CHECKS;
            Coordinate point = new Coordinate(
                    start.x + (end.x - start.x) * t,
                    start.y + (end.y - start.y) * t);
            if (!isPointClear(point, heading, polygons, halfWidth, halfHeight,
                    clearance, extra, reliefs)) {
                return false;
            }
        }
        return true;
    }

    /** Is the robot clear at this point and heading? The footprint is a
     * rectangle, so the required distance from an obstacle depends on the
     * angle between the robot and the obstacle: halfWidth * |cos| +
     * halfHeight * |sin|, plus clearance and padding. */
    private static boolean isPointClear(Coordinate point, double heading,
                                        List<Geometry> polygons,
                                        double halfWidth, double halfHeight,
                                        double clearance, double extra,
                                        List<EndpointRelief> reliefs) {
        double widest = Math.hypot(halfWidth, halfHeight) + clearance + extra;
        for (int i = 0; i < polygons.size(); i++) {
            Geometry polygon = polygons.get(i);
            double distance = signedDistance(polygon, point);
            if (distance >= widest) {
                continue;
            }
            double required = footprintRadius(obstacleDirection(polygon, point) - heading,
                    halfWidth, halfHeight) + clearance + extra;
            for (EndpointRelief relief : reliefs) {
                required = Math.min(required, relief.marginCap(i));
            }
            if (distance < required - 1e-6) {
                return false;
            }
        }
        return true;
    }

    /** Signed distance to a polygon: negative inside, positive outside. */
    private static double signedDistance(Geometry polygon, Coordinate point) {
        Point pt = FACTORY.createPoint(point);
        Geometry boundary = polygon.getBoundary();
        double distance = boundary.isEmpty()
                ? polygon.distance(pt) : boundary.distance(pt);
        return polygon.contains(pt) ? -distance : distance;
    }

    /** Direction from a point to the nearest obstacle boundary, by the
     * gradient of the signed distance. */
    private static double obstacleDirection(Geometry polygon, Coordinate point) {
        double dx = signedDistance(polygon, new Coordinate(point.x + GRADIENT_EPS, point.y))
                - signedDistance(polygon, new Coordinate(point.x - GRADIENT_EPS, point.y));
        double dy = signedDistance(polygon, new Coordinate(point.x, point.y + GRADIENT_EPS))
                - signedDistance(polygon, new Coordinate(point.x, point.y - GRADIENT_EPS));
        return Math.atan2(dy, dx);
    }

    /** Footprint radius in the direction of a relative angle: the distance
     * from the centre to the rectangle's edge along that direction. */
    private static double footprintRadius(double relativeAngle,
                                          double halfWidth, double halfHeight) {
        return halfWidth * Math.abs(Math.cos(relativeAngle))
                + halfHeight * Math.abs(Math.sin(relativeAngle));
    }

    /** The relief an endpoint gets: an endpoint inside an obstacle is
     * forgiven clearance against that obstacle (cap -inf), otherwise its
     * cap is its signed distance to it, so the route only has to clear
     * what the endpoint itself already clears. */
    private static final class EndpointRelief {
        private final Coordinate point;
        private final double[] marginCaps;

        private EndpointRelief(Coordinate point, double[] marginCaps) {
            this.point = point;
            this.marginCaps = marginCaps;
        }

        static EndpointRelief at(Coordinate point, List<Geometry> polygons) {
            double[] caps = new double[polygons.size()];
            for (int i = 0; i < polygons.size(); i++) {
                caps[i] = signedDistance(polygons.get(i), point) < 0.0
                        ? Double.NEGATIVE_INFINITY : signedDistance(polygons.get(i), point);
            }
            return new EndpointRelief(point, caps);
        }

        boolean isAt(Coordinate other) {
            return point.distance(other) < 1e-9;
        }

        double marginCap(int obstacle) {
            return marginCaps[obstacle];
        }
    }

    // ------------------------------------------------------------- geometry

    /** Flatten obstacle geometries into polygons; multi-polygons and
     * collections are split into their parts, anything else is ignored
     * (the library's factories only produce polygons). */
    private static List<Geometry> flattenObstacles(Obstacle[] obstacles) {
        List<Geometry> polygons = new ArrayList<>();
        for (Obstacle obstacle : obstacles) {
            if (obstacle == null) {
                continue;
            }
            flattenGeometry(obstacle.geometry(), polygons);
        }
        return polygons;
    }

    private static void flattenGeometry(Geometry geometry, List<Geometry> polygons) {
        if (geometry == null) {
            return;
        }
        if (geometry instanceof Polygon) {
            polygons.add(geometry);
        } else if (geometry.getNumGeometries() > 1) {
            for (int i = 0; i < geometry.getNumGeometries(); i++) {
                flattenGeometry(geometry.getGeometryN(i), polygons);
            }
        }
    }

    private static Coordinate coord(Waypoint waypoint) {
        return new Coordinate(waypoint.x, waypoint.y);
    }

    private static double bearing(Coordinate from, Coordinate to) {
        return Math.atan2(to.y - from.y, to.x - from.x);
    }

    private static double normalizeAngle(double angle) {
        return Math.IEEEremainder(angle, 2 * Math.PI);
    }
}
