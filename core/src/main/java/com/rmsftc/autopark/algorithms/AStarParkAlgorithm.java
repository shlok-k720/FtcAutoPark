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
import java.util.Comparator;
import java.util.List;
import java.util.PriorityQueue;

/**
 * Sample {@link ParkAlgorithm}: A* over a uniform cell grid of the whole
 * 141.5x141.5 in field. Ported from the 20373 codebase's {@code
 * AStarPathfinder}, which replaced the visibility-graph {@code
 * DijkstraPathfinder}.
 *
 * <p>The grid covers the field in 141.5 / 24 ≈ 5.90 in cells (24 cells
 * per side, 576 cells); a cell is blocked iff its center point lies inside the
 * forbidden geometry. Movement is 8-directional with the standard octile
 * heuristic, and a diagonal step is allowed only when both orthogonal
 * neighbor cells are free, so the path never cuts the corner of a blocked
 * cell. The raw obstacles the caller passes in are inflated here by the
 * robot's half-diagonal plus clearance (see {@link PathfinderSupport}),
 * exactly as the team's {@code Field.transitWaypoints} inflates them
 * before calling the pathfinder.
 *
 * <p>Guarantee: every segment of the returned path is verified by
 * line-of-sight against the forbidden geometry. Neighbor steps are checked
 * during the search, the exact start/end legs are checked when their search
 * cells are chosen, and the smoothing pass only keeps verified segments.
 * The robot center therefore never enters the forbidden interior, and the
 * body keeps whatever clearance the caller built into the forbidden space.
 *
 * <p>When the start or goal cell center is blocked but the exact pose is
 * legal (outside the forbidden space), the search starts from the nearest
 * free cell visible from the exact pose instead of giving up, so poses that
 * sit just outside an inflated obstacle still route.
 *
 * <p>Contract: {@link #calculatePathToPark} returns a path from the exact
 * start pose to the exact end pose, with intermediate waypoints at cell
 * centers and intermediate headings pointing toward the next point. It
 * returns an empty path when no route exists (start or goal pose inside
 * the forbidden space, no reachable search cell, or the search cannot
 * reach the goal). Start and goal in the same cell take the direct shot
 * when it is clear, detour through a neighboring cell when it is not,
 * and give up when no neighbor is visible from both endpoints.
 *
 * <p>The grid is built for the 141.5 in BIOBUZZ field (see {@code BiobuzzField}).
 * On a different field the grid would need the field size threaded through
 * — the {@link ParkAlgorithm} interface does not carry it yet.
 */
public final class AStarParkAlgorithm implements ParkAlgorithm {

    // Grid geometry: 24 cells per side, so each cell is 141.5 / 24 ≈ 5.90 in.
    // (From Constants.Field.AStar in the 20373 codebase, rescaled from the
    // 144 in field the team models to the real 141.5 in field.)
    private static final double FIELD_SIZE_IN = 141.5;
    private static final int CELLS_PER_SIDE = 24;
    private static final double CELL_SIZE_IN = FIELD_SIZE_IN / CELLS_PER_SIDE;
    private static final double EPSILON = 1e-9;
    private static final int OPEN_SET_INITIAL_CAPACITY = 64;
    private static final double DIAGONAL_COST = CELL_SIZE_IN * Math.sqrt(2.0);
    private static final double SQRT2_MINUS_1 = Math.sqrt(2.0) - 1.0;

    private final double clearanceIn;

    /** Uses the default 1.0 in of real clearance beyond the robot's half-diagonal. */
    public AStarParkAlgorithm() {
        this(PathfinderSupport.DEFAULT_CLEARANCE_IN);
    }

    /** @param clearanceIn extra real clearance (in) beyond the robot's own half-diagonal. */
    public AStarParkAlgorithm(double clearanceIn) {
        this.clearanceIn = clearanceIn;
    }

    @Override
    public PathResult calculatePathToPark(RobotConfig config, Waypoint start, Waypoint end,
                                          Obstacle[] obstacles) {
        Geometry forbiddenSpace = PathfinderSupport.forbiddenSpace(obstacles, config, clearanceIn);
        List<Waypoint> path = findPath(start, end, forbiddenSpace);
        if (!path.isEmpty()) {
            Logger.debug(AutoParkLogType.AUTOPARK, "AStarParkAlgorithm", "park route " + start + " -> " + end
                    + ": " + path.size() + " waypoint(s)");
        }
        return SimplePathResult.of(path);
    }

    /**
     * Finds the shortest path from start to end while dodging forbidden spaces.
     *
     * @param start          The current robot pose.
     * @param end            The target destination pose.
     * @param forbiddenSpace The JTS geometry containing all inflated field obstacles.
     * @return A sequential list of Waypoints from start to end. Returns an empty list if trapped.
     */
    public List<Waypoint> findPath(Waypoint start, Waypoint end,
                                   Geometry forbiddenSpace) {
        Coordinate startCoord = new Coordinate(start.x, start.y);
        Coordinate endCoord = new Coordinate(end.x, end.y);
        if (forbiddenSpace != null && !forbiddenSpace.isEmpty()) {
            boolean startBlocked = forbiddenSpace.contains(
                    PathfinderSupport.FACTORY.createPoint(startCoord));
            boolean endBlocked = forbiddenSpace.contains(
                    PathfinderSupport.FACTORY.createPoint(endCoord));
            if (startBlocked || endBlocked) {
                Logger.warn(AutoParkLogType.AUTOPARK, "AStarParkAlgorithm", "no park route " + start + " -> " + end
                        + ": " + (startBlocked ? "start" : "end")
                        + " is inside an inflated obstacle");
                return Collections.emptyList();
            }
        }

        boolean[][] blocked = computeBlockedCells(forbiddenSpace);

        int[] startCell = nearestReachableCell(startCoord, snapCell(start.x), snapCell(start.y),
                blocked, forbiddenSpace);
        int[] goalCell = nearestReachableCell(endCoord, snapCell(end.x), snapCell(end.y),
                blocked, forbiddenSpace);
        if (startCell == null || goalCell == null) {
            Logger.warn(AutoParkLogType.AUTOPARK, "AStarParkAlgorithm", "no park route " + start + " -> " + end
                    + ": no reachable grid cell near the "
                    + (startCell == null ? "start" : "end"));
            return Collections.emptyList();
        }
        int startCol = startCell[0];
        int startRow = startCell[1];
        int goalCol = goalCell[0];
        int goalRow = goalCell[1];

        // Start and goal search from the same cell: no grid search is possible.
        // Mirror the old pathfinder's single-pose path when the poses coincide;
        // otherwise take the direct shot when it is clear, detour through a
        // neighboring cell when it is not, and give up when no neighbor is
        // visible from both endpoints.
        if (startCol == goalCol && startRow == goalRow) {
            if (startCoord.distance(endCoord) < EPSILON) {
                return Collections.singletonList(new Waypoint(start.x, start.y, start.heading));
            }
            if (PathfinderSupport.hasLineOfSight(startCoord, endCoord, forbiddenSpace)) {
                List<Waypoint> direct = new ArrayList<>(2);
                direct.add(new Waypoint(start.x, start.y, start.heading));
                direct.add(new Waypoint(end.x, end.y, end.heading));
                return direct;
            }
            Coordinate detour = nearestDetourCell(startCoord, endCoord, startCol, startRow,
                    blocked, forbiddenSpace);
            if (detour == null) {
                Logger.warn(AutoParkLogType.AUTOPARK, "AStarParkAlgorithm", "no park route " + start + " -> " + end
                        + ": same grid cell, direct line blocked, no detour cell");
                return Collections.emptyList();
            }
            List<Waypoint> detourPath = new ArrayList<>(3);
            detourPath.add(new Waypoint(start.x, start.y, start.heading));
            detourPath.add(new Waypoint(detour.x, detour.y,
                    Math.atan2(end.y - detour.y, end.x - detour.x)));
            detourPath.add(new Waypoint(end.x, end.y, end.heading));
            return detourPath;
        }

        List<Coordinate> cellPath = search(startCol, startRow, goalCol, goalRow, blocked, forbiddenSpace);
        if (cellPath.isEmpty()) {
            Logger.warn(AutoParkLogType.AUTOPARK, "AStarParkAlgorithm", "no park route " + start + " -> " + end
                    + ": grid search exhausted, goal unreachable");
            return Collections.emptyList();
        }

        // Exact start/end poses bookend the cell centers, which are kept (not
        // dropped) so the exact-start and exact-goal legs are part of the
        // waypoint list. Every consecutive pair is line-of-sight verified:
        // neighbor steps were checked during the search, and the exact
        // endpoints were checked against their search cells when those cells
        // were chosen, so smoothing can only replace verified segments with
        // verified segments. Consecutive duplicates (an exact pose that is
        // already a cell center) are dropped so no zero-length leg is emitted.
        List<Coordinate> rawWaypoints = new ArrayList<>(cellPath.size() + 2);
        rawWaypoints.add(startCoord);
        for (Coordinate center : cellPath) {
            if (rawWaypoints.get(rawWaypoints.size() - 1).distance(center) >= EPSILON) {
                rawWaypoints.add(center);
            }
        }
        if (rawWaypoints.get(rawWaypoints.size() - 1).distance(endCoord) >= EPSILON) {
            rawWaypoints.add(endCoord);
        }

        List<Coordinate> waypoints = smooth(rawWaypoints, forbiddenSpace);

        List<Waypoint> path = new ArrayList<>(waypoints.size());
        for (int i = 0; i < waypoints.size(); i++) {
            Coordinate waypoint = waypoints.get(i);
            // Keep start and target headings intact; intermediate headings point towards the next point.
            double heading;
            if (i == 0) {
                heading = start.heading;
            } else if (i == waypoints.size() - 1) {
                heading = end.heading;
            } else {
                Coordinate next = waypoints.get(i + 1);
                heading = Math.atan2(next.y - waypoint.y, next.x - waypoint.x);
            }
            path.add(new Waypoint(waypoint.x, waypoint.y, heading));
        }
        return path;
    }

    /** One entry in the A* open set. */
    private static final class SearchNode {
        final int col;
        final int row;
        final double g;
        final double f;

        SearchNode(int col, int row, double g, double f) {
            this.col = col;
            this.row = row;
            this.g = g;
            this.f = f;
        }
    }

    private static final Comparator<SearchNode> BY_F_THEN_HEURISTIC = new Comparator<SearchNode>() {
        @Override
        public int compare(SearchNode a, SearchNode b) {
            int byF = Double.compare(a.f, b.f);
            if (byF != 0) return byF;
            // Prefer the node closer to the goal so fewer cells are expanded.
            return Double.compare(a.f - a.g, b.f - b.g);
        }
    };

    /** Standard A* over the cell grid; returns the center coordinates from start cell to goal cell. */
    private List<Coordinate> search(int startCol, int startRow, int goalCol, int goalRow,
                                    boolean[][] blocked, Geometry forbiddenSpace) {
        double[][] gScore = new double[CELLS_PER_SIDE][CELLS_PER_SIDE];
        int[][] cameFrom = new int[CELLS_PER_SIDE][CELLS_PER_SIDE];
        boolean[][] closed = new boolean[CELLS_PER_SIDE][CELLS_PER_SIDE];
        for (int col = 0; col < CELLS_PER_SIDE; col++) {
            for (int row = 0; row < CELLS_PER_SIDE; row++) {
                gScore[col][row] = Double.POSITIVE_INFINITY;
                cameFrom[col][row] = -1;
            }
        }

        gScore[startCol][startRow] = 0.0;
        PriorityQueue<SearchNode> open = new PriorityQueue<>(OPEN_SET_INITIAL_CAPACITY, BY_F_THEN_HEURISTIC);
        open.add(new SearchNode(startCol, startRow, 0.0,
                heuristic(startCol, startRow, goalCol, goalRow)));

        while (!open.isEmpty()) {
            SearchNode current = open.poll();
            if (closed[current.col][current.row]) continue;
            // Stale queue entry: a cheaper route to this cell was found after it was pushed.
            if (current.g > gScore[current.col][current.row] + EPSILON) continue;
            closed[current.col][current.row] = true;

            if (current.col == goalCol && current.row == goalRow) {
                return reconstructPath(cameFrom, goalCol, goalRow);
            }

            for (int dc = -1; dc <= 1; dc++) {
                for (int dr = -1; dr <= 1; dr++) {
                    if (dc == 0 && dr == 0) continue;
                    int nextCol = current.col + dc;
                    int nextRow = current.row + dr;
                    if (nextCol < 0 || nextCol >= CELLS_PER_SIDE
                            || nextRow < 0 || nextRow >= CELLS_PER_SIDE) continue;
                    if (blocked[nextCol][nextRow] || closed[nextCol][nextRow]) continue;
                    if (dc != 0 && dr != 0) {
                        // No corner-cutting: a diagonal step is allowed only when
                        // both orthogonal neighbors are free.
                        if (blocked[current.col + dc][current.row]
                                || blocked[current.col][current.row + dr]) continue;
                    }
                    // A step between cell centers is only usable when the robot
                    // center can actually drive it: both centers may be free
                    // while the segment between them clips a forbidden corner.
                    if (!PathfinderSupport.hasLineOfSight(cellCenter(current.col, current.row),
                            cellCenter(nextCol, nextRow), forbiddenSpace)) continue;
                    double stepCost = (dc != 0 && dr != 0) ? DIAGONAL_COST : CELL_SIZE_IN;
                    double tentativeG = gScore[current.col][current.row] + stepCost;
                    if (tentativeG + EPSILON < gScore[nextCol][nextRow]) {
                        gScore[nextCol][nextRow] = tentativeG;
                        cameFrom[nextCol][nextRow] = current.col * CELLS_PER_SIDE + current.row;
                        open.add(new SearchNode(nextCol, nextRow, tentativeG,
                                tentativeG + heuristic(nextCol, nextRow, goalCol, goalRow)));
                    }
                }
            }
        }
        return Collections.emptyList();
    }

    private List<Coordinate> reconstructPath(int[][] cameFrom, int goalCol, int goalRow) {
        List<Coordinate> path = new ArrayList<>();
        int index = goalCol * CELLS_PER_SIDE + goalRow;
        while (index != -1) {
            path.add(cellCenter(index / CELLS_PER_SIDE, index % CELLS_PER_SIDE));
            index = cameFrom[index / CELLS_PER_SIDE][index % CELLS_PER_SIDE];
        }
        Collections.reverse(path);
        return path;
    }

    /**
     * Nearest cell (by ring, then by distance from the exact point) whose
     * center is free and visible from the exact point. The snapped cell
     * itself is ring 0, so a legal pose in a free cell keeps its own cell.
     * Returns null when no cell on the grid qualifies.
     */
    private int[] nearestReachableCell(Coordinate from, int col, int row, boolean[][] blocked,
                                       Geometry forbiddenSpace) {
        for (int ring = 0; ring < CELLS_PER_SIDE; ring++) {
            List<int[]> candidates = new ArrayList<>();
            for (int[] cell : ringCells(col, row, ring)) {
                if (!blocked[cell[0]][cell[1]]) {
                    candidates.add(cell);
                }
            }
            candidates.sort(Comparator.comparingDouble(
                    cell -> from.distance(cellCenter(cell[0], cell[1]))));
            for (int[] cell : candidates) {
                if (PathfinderSupport.hasLineOfSight(from, cellCenter(cell[0], cell[1]), forbiddenSpace)) {
                    return cell;
                }
            }
        }
        return null;
    }

    /**
     * Nearest neighboring cell (by ring, then by detour length) whose center
     * is visible from both exact endpoints. Ring 0 is the shared cell itself,
     * which cannot detour anywhere, so the search starts at ring 1. Returns
     * null when no neighbor is visible from both endpoints.
     */
    private Coordinate nearestDetourCell(Coordinate start, Coordinate end, int col, int row,
                                         boolean[][] blocked, Geometry forbiddenSpace) {
        for (int ring = 1; ring < CELLS_PER_SIDE; ring++) {
            List<int[]> candidates = new ArrayList<>();
            for (int[] cell : ringCells(col, row, ring)) {
                if (!blocked[cell[0]][cell[1]]) {
                    candidates.add(cell);
                }
            }
            candidates.sort(Comparator.comparingDouble(cell -> {
                Coordinate center = cellCenter(cell[0], cell[1]);
                return start.distance(center) + center.distance(end);
            }));
            for (int[] cell : candidates) {
                Coordinate center = cellCenter(cell[0], cell[1]);
                if (PathfinderSupport.hasLineOfSight(start, center, forbiddenSpace)
                        && PathfinderSupport.hasLineOfSight(center, end, forbiddenSpace)) {
                    return center;
                }
            }
        }
        return null;
    }

    /** Cells at exactly Chebyshev distance {@code ring} from ({@code col}, {@code row}), clipped to the grid. */
    private List<int[]> ringCells(int col, int row, int ring) {
        List<int[]> cells = new ArrayList<>();
        for (int c = Math.max(0, col - ring); c <= Math.min(CELLS_PER_SIDE - 1, col + ring); c++) {
            for (int r = Math.max(0, row - ring); r <= Math.min(CELLS_PER_SIDE - 1, row + ring); r++) {
                if (Math.max(Math.abs(c - col), Math.abs(r - row)) == ring) {
                    cells.add(new int[]{c, r});
                }
            }
        }
        return cells;
    }

    /**
     * Greedy string-pulling: from each kept waypoint, jump to the farthest
     * later waypoint with a clear line of sight. This collapses the grid
     * staircase into straight legs comparable to the old visibility-graph
     * paths, while every kept segment is verified clear of forbidden space.
     */
    private List<Coordinate> smooth(List<Coordinate> rawWaypoints, Geometry forbiddenSpace) {
        List<Coordinate> smoothed = new ArrayList<>();
        int anchor = 0;
        smoothed.add(rawWaypoints.get(anchor));
        while (anchor < rawWaypoints.size() - 1) {
            int next = anchor + 1;
            for (int j = anchor + 2; j < rawWaypoints.size(); j++) {
                if (PathfinderSupport.hasLineOfSight(rawWaypoints.get(anchor), rawWaypoints.get(j), forbiddenSpace)) {
                    next = j;
                }
            }
            smoothed.add(rawWaypoints.get(next));
            anchor = next;
        }
        return smoothed;
    }

    private boolean[][] computeBlockedCells(Geometry forbiddenSpace) {
        boolean[][] blocked = new boolean[CELLS_PER_SIDE][CELLS_PER_SIDE];
        if (forbiddenSpace == null || forbiddenSpace.isEmpty()) {
            return blocked;
        }
        for (int col = 0; col < CELLS_PER_SIDE; col++) {
            for (int row = 0; row < CELLS_PER_SIDE; row++) {
                Coordinate center = cellCenter(col, row);
                blocked[col][row] = forbiddenSpace.contains(PathfinderSupport.FACTORY.createPoint(center));
            }
        }
        return blocked;
    }

    /** Octile distance: admissible (and consistent) for 8-direction movement. */
    private static double heuristic(int col, int row, int goalCol, int goalRow) {
        int dx = Math.abs(col - goalCol);
        int dy = Math.abs(row - goalRow);
        return CELL_SIZE_IN * (Math.max(dx, dy) + SQRT2_MINUS_1 * Math.min(dx, dy));
    }

    private static Coordinate cellCenter(int col, int row) {
        return new Coordinate(CELL_SIZE_IN * (col + 0.5), CELL_SIZE_IN * (row + 0.5));
    }

    /** Nearest cell index for a field coordinate, clamped to the grid. */
    private static int snapCell(double coordinate) {
        int cell = (int) Math.round((coordinate - CELL_SIZE_IN / 2.0) / CELL_SIZE_IN);
        return Math.max(0, Math.min(CELLS_PER_SIDE - 1, cell));
    }
}
