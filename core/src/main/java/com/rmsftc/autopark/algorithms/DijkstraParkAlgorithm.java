package com.rmsftc.autopark.algorithms;

import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.SimplePathResult;
import com.rmsftc.autopark.util.Waypoint;

import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;

/**
 * Sample {@link ParkAlgorithm}: Dijkstra's algorithm over a visibility
 * graph. Ported from the 20373 codebase's {@code DijkstraPathfinder}, the
 * park algorithm A* replaced in November 2026.
 *
 * <p>The graph nodes are the start, the goal, and a 3x3 lattice of fixed
 * waypoints (18 / 70.75 / 123.5 in on each axis — pulled 6 in closer to the
 * field edge than a 24 / 70.75 / 117.5 lattice, so park routes keep a wider
 * berth around the hive instead of cutting through the central band).
 * Two nodes are joined when they have a clear line of sight past the
 * forbidden space, weighted by their straight-line distance; Dijkstra's
 * search then finds the shortest route through that graph.
 *
 * <p>Obstacle corners are deliberately NOT graph nodes. They used to be,
 * and Dijkstra routed through the hive corners (the shortest path), which
 * put the robot's body within the safety buffer and clipped the hive.
 * With only start, end, and the 9 lattice points, routes are forced out
 * to the lattice and stay clear of the hive. The forbidden space is still
 * used for the line-of-sight checks. The raw obstacles the caller passes
 * in are inflated here by the robot's half-diagonal plus clearance (see
 * {@link PathfinderSupport}), exactly as the team's {@code
 * Field.transitWaypoints} inflates them.
 *
 * <p>Contract: {@link #calculatePathToPark} returns a path from the exact
 * start pose to the exact end pose, with intermediate headings pointing
 * toward the next point. It returns an empty path when no route exists
 * (start or goal pose inside the forbidden space, or the goal is
 * unreachable in the graph).
 */
public final class DijkstraParkAlgorithm implements ParkAlgorithm {

    // Lattice geometry, derived from the 141.5 in field: one point 18 in
    // from each wall and one on the field centre (70.75), on each axis.
    private static final double FIELD_SIZE_IN = 141.5;
    private static final double LATTICE_MARGIN_IN = 18.0;
    private static final double[] LATTICE_COORDINATES = {
        LATTICE_MARGIN_IN, FIELD_SIZE_IN / 2.0, FIELD_SIZE_IN - LATTICE_MARGIN_IN };

    private final double clearanceIn;

    /** Uses the default 1.0 in of real clearance beyond the robot's half-diagonal. */
    public DijkstraParkAlgorithm() {
        this(PathfinderSupport.DEFAULT_CLEARANCE_IN);
    }

    /** @param clearanceIn extra real clearance (in) beyond the robot's own half-diagonal. */
    public DijkstraParkAlgorithm(double clearanceIn) {
        this.clearanceIn = clearanceIn;
    }

    @Override
    public PathResult calculatePathToPark(RobotConfig config, Waypoint start, Waypoint end,
                                          Obstacle[] obstacles) {
        Geometry forbiddenSpace = PathfinderSupport.forbiddenSpace(obstacles, config, clearanceIn);
        List<Waypoint> path = findPath(start, end, forbiddenSpace);
        if (!path.isEmpty()) {
            Logger.debug(AutoParkLogType.AUTOPARK, "DijkstraParkAlgorithm", "park route " + start + " -> " + end
                    + ": " + path.size() + " waypoint(s)");
        }
        return SimplePathResult.of(path);
    }

    /**
     * Inner class representing a node inside the Visibility Graph.
     */
    private static class Node implements Comparable<Node> {
        Coordinate coordinate;
        double minDistance = Double.POSITIVE_INFINITY;
        Node previous;
        List<Edge> edges = new ArrayList<>();

        Node(Coordinate coordinate) {
            this.coordinate = coordinate;
        }

        @Override
        public int compareTo(Node other) {
            return Double.compare(this.minDistance, other.minDistance);
        }
    }

    private static class Edge {
        Node target;
        double weight;

        Edge(Node target, double weight) {
            this.target = target;
            this.weight = weight;
        }
    }

    /**
     * Finds the shortest path from start to end while dodging forbidden spaces.
     *
     * @param start          The current robot pose.
     * @param end            The target destination pose.
     * @param forbiddenSpace The JTS geometry containing all inflated field obstacles.
     * @return A sequential list of Waypoints from start to end. Returns an empty list if trapped.
     */
    public List<Waypoint> findPath(Waypoint start, Waypoint end, Geometry forbiddenSpace) {
        Coordinate startCoord = new Coordinate(start.x, start.y);
        Coordinate endCoord = new Coordinate(end.x, end.y);
        if (forbiddenSpace != null && !forbiddenSpace.isEmpty()) {
            boolean startBlocked = forbiddenSpace.contains(
                    forbiddenSpace.getFactory().createPoint(startCoord));
            boolean endBlocked = forbiddenSpace.contains(
                    forbiddenSpace.getFactory().createPoint(endCoord));
            if (startBlocked || endBlocked) {
                Logger.warn(AutoParkLogType.AUTOPARK, "DijkstraParkAlgorithm", "no park route " + start + " -> " + end
                        + ": " + (startBlocked ? "start" : "end")
                        + " is inside an inflated obstacle");
                return Collections.emptyList();
            }
        }

        // 1. Build a unique list of all potential waypoints (Start, Goal, and the lattice points)
        List<Coordinate> uniquePoints = new ArrayList<>();
        uniquePoints.add(startCoord);
        uniquePoints.add(endCoord);

        // 3x3 lattice of fixed waypoints, pulled 6 in closer to the field edge
        // (18 / 70.75 / 123.5 instead of 24 / 70.75 / 117.5) so park routes keep
        // a wider berth around the hive instead of cutting through the central band.
        for (double coordinateX : LATTICE_COORDINATES) {
            for (double coordinateY : LATTICE_COORDINATES) {
                Coordinate fixedPoint = new Coordinate(coordinateX, coordinateY);
                if (!uniquePoints.contains(fixedPoint)) {
                    uniquePoints.add(fixedPoint);
                }
            }
        }

        // NOTE: obstacle corners are deliberately NOT added as graph nodes.
        // The forbidden-space boundary coordinates used to be in the graph,
        // and Dijkstra routed through the hive corners (the shortest path),
        // which put the robot's body within the 5-inch safety buffer and
        // clipped the hive. With only start, end, and the 9 lattice points,
        // routes are forced out to the lattice and stay clear of the hive.
        // The forbidden space is still used for line-of-sight checks.

        // Map raw JTS coordinates to Node structures
        Map<Coordinate, Node> nodeMap = new HashMap<>();
        List<Node> graphNodes = new ArrayList<>();
        for (Coordinate coord : uniquePoints) {
            Node node = new Node(coord);
            nodeMap.put(coord, node);
            graphNodes.add(node);
        }

        // 2. Build the Visibility Graph: Connect nodes that have a clear line of sight
        for (int i = 0; i < graphNodes.size(); i++) {
            for (int j = i + 1; j < graphNodes.size(); j++) {
                Node n1 = graphNodes.get(i);
                Node n2 = graphNodes.get(j);

                if (PathfinderSupport.hasLineOfSight(n1.coordinate, n2.coordinate, forbiddenSpace)) {
                    double distance = n1.coordinate.distance(n2.coordinate);
                    n1.edges.add(new Edge(n2, distance));
                    n2.edges.add(new Edge(n1, distance));
                }
            }
        }

        // 3. Execute Dijkstra's Search Algorithm
        Node startNode = nodeMap.get(startCoord);
        Node endNode = nodeMap.get(endCoord);
        startNode.minDistance = 0.0;

        PriorityQueue<Node> vertexQueue = new PriorityQueue<>();
        vertexQueue.add(startNode);

        while (!vertexQueue.isEmpty()) {
            Node u = vertexQueue.poll();

            if (u == endNode) break; // Optimization: Stop early once we reach the goal

            for (Edge e : u.edges) {
                Node v = e.target;
                double weight = e.weight;
                double distanceThroughU = u.minDistance + weight;

                if (distanceThroughU < v.minDistance) {
                    vertexQueue.remove(v);
                    v.minDistance = distanceThroughU;
                    v.previous = u;
                    vertexQueue.add(v);
                }
            }
        }

        // 4. Reconstruct the resulting shortest path sequence
        if (endNode.previous == null && startNode != endNode) {
            // No valid path found (trapped by obstacles).
            Logger.warn(AutoParkLogType.AUTOPARK, "DijkstraParkAlgorithm", "no park route " + start + " -> " + end
                    + ": visibility graph has no path, trapped by obstacles");
            return Collections.emptyList();
        }

        List<Coordinate> coords = new ArrayList<>();
        for (Node node = endNode; node != null; node = node.previous) {
            coords.add(node.coordinate);
        }
        Collections.reverse(coords);

        // Keep start and target headings intact; intermediate headings point towards the next point.
        // (The original mutated the poses in place; Waypoints are immutable, so the
        // headings are assigned here as the Waypoints are built.)
        List<Waypoint> path = new ArrayList<>(coords.size());
        for (int i = 0; i < coords.size(); i++) {
            Coordinate coord = coords.get(i);
            double heading;
            if (i == 0) {
                heading = start.heading;
            } else if (i == coords.size() - 1) {
                heading = end.heading;
            } else {
                Coordinate next = coords.get(i + 1);
                heading = Math.atan2(next.y - coord.y, next.x - coord.x);
            }
            path.add(new Waypoint(coord.x, coord.y, heading));
        }
        return path;
    }
}
