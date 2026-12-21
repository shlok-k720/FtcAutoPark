package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.algorithms.AStarParkAlgorithm;
import com.rmsftc.autopark.algorithms.ParkAlgorithm;
import com.rmsftc.autopark.leave.algorithms.LeaveZoneAlgorithm;
import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;
import com.rmsftc.autopark.sample.BiobuzzField;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * BIOBUZZ helpers: park and leave on the season field, straight to a Pedro
 * path. The field preset (hive bases, flowers, 141.5x141.5 perimeter) comes
 * from {@link BiobuzzField}; the algorithms are the core samples — A* by
 * default, Dijkstra on request. Poses in, paths out: the core still plans
 * in Waypoints, and this class converts at the boundary via
 * {@link PoseConversions}. Follow the returned path with your own
 * Follower; this class only builds paths.
 */
public final class BiobuzzPark {

    private BiobuzzPark() {
    }

    /** A* park path from start to end on the BIOBUZZ field. */
    public static Path parkPath(RobotConfig config, Pose start, Pose end) {
        return parkPath(config, start, end, new AStarParkAlgorithm());
    }

    /** Park path from start to end on the BIOBUZZ field, with the given algorithm. */
    public static Path parkPath(RobotConfig config, Pose start, Pose end,
                                ParkAlgorithm algorithm) {
        PathResult result = algorithm.calculatePathToPark(config,
                PoseConversions.toWaypoint(start), PoseConversions.toWaypoint(end),
                BiobuzzField.obstacles());
        if (result.getPath().size() < 2) {
            Logger.warn(AutoParkLogType.AUTOPARK, "BiobuzzPark", "no body-clear park route from " + start + " to " + end);
            throw new NoRouteException("No body-clear park route from " + start + " to " + end);
        }
        return ParkPaths.toPedroPath(PoseConversions.toPedro(result.getPath()));
    }

    /** Leave path from the start pose on the BIOBUZZ field (141.5x141.5, 3 in margin). */
    public static Path leavePath(RobotConfig config, Pose start) {
        PathResult result = new LeaveZoneAlgorithm()
                .calculatePathToLeave(config, PoseConversions.toWaypoint(start),
                        BiobuzzField.perimeter());
        if (result.getPath().size() < 2) {
            Logger.warn(AutoParkLogType.AUTOPARK, "BiobuzzPark", "robot is already clear of the walls at " + start
                    + "; nothing to leave");
            throw new NoRouteException(
                    "Robot is already clear of the walls at " + start + "; nothing to leave");
        }
        return ParkPaths.toPedroPath(PoseConversions.toPedro(result.getPath()));
    }
}
