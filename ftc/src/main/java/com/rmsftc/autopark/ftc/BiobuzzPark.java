package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.algorithms.AStarParkAlgorithm;
import com.rmsftc.autopark.algorithms.ParkAlgorithm;
import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.leave.algorithms.LeaveZoneAlgorithm;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.paths.Path;

/**
 * BIOBUZZ helpers: park and leave on the season field, straight to a Pedro
 * path. The field preset (hive bases, flowers, 144x144 perimeter) comes
 * from {@link BiobuzzField}; the algorithms are the core samples — A* by
 * default, Dijkstra on request.
 */
public final class BiobuzzPark {

    private BiobuzzPark() {
    }

    /** A* park path from start to end on the BIOBUZZ field. */
    public static Path parkPath(RobotConfig config, Waypoint start, Waypoint end) {
        return parkPath(config, start, end, new AStarParkAlgorithm());
    }

    /** Park path from start to end on the BIOBUZZ field, with the given algorithm. */
    public static Path parkPath(RobotConfig config, Waypoint start, Waypoint end,
                                ParkAlgorithm algorithm) {
        PathResult result = algorithm.calculatePathToPark(config, start, end, BiobuzzField.obstacles());
        if (result.getPath().size() < 2) {
            throw new NoRouteException("No body-clear park route from " + start + " to " + end);
        }
        return ParkPaths.toPedroPath(result.getPath());
    }

    /** Leave path from the start pose on the BIOBUZZ field (144x144, 3 in margin). */
    public static Path leavePath(RobotConfig config, Waypoint start) {
        PathResult result = new LeaveZoneAlgorithm()
                .calculatePathToLeave(config, start, BiobuzzField.perimeter());
        if (result.getPath().size() < 2) {
            throw new NoRouteException(
                    "Robot is already clear of the walls at " + start + "; nothing to leave");
        }
        return ParkPaths.toPedroPath(result.getPath());
    }

    /** Builds the A* park path and follows it with the given follower. */
    public static void followPark(ParkFollower parkFollower, RobotConfig config,
                                  Waypoint start, Waypoint end) {
        parkFollower.followPath(parkPath(config, start, end));
    }

    /** Builds the leave path and follows it with the given follower. */
    public static void followLeave(ParkFollower parkFollower, RobotConfig config, Waypoint start) {
        parkFollower.followPath(leavePath(config, start));
    }
}
