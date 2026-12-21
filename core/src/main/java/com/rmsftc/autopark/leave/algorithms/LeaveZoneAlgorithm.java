package com.rmsftc.autopark.leave.algorithms;

import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.logging.AutoParkLogType;
import com.rmsftc.utils.logger.Logger;
import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.SimplePathResult;
import com.rmsftc.autopark.util.Waypoint;

import java.util.ArrayList;
import java.util.List;

/**
 * Sample {@link LeaveAlgorithm}: "Leave" (3 points when the robot does not
 * park) — the robot scores by moving away from the field wall it started
 * against. Ported from the 20373 codebase's {@code LeaveZone}, with the
 * hardcoded 144x144 field and 3 in margin replaced by the {@link
 * FieldPerimeter} the caller passes in.
 *
 * <p>The robot counts as touching a wall when its footprint comes within
 * the perimeter's buffer of that wall. The footprint is the axis-aligned
 * botWidth x botLength rectangle centred on the pose, so a robot whose
 * centre is less than half its width from a wall is touching it. The
 * margin is a small extra buffer on top of the half size: the check is on
 * the robot's exterior (the footprint edge), not on the field rectangle
 * itself.
 *
 * <p>The leave target is the shortest move that stops touching: the centre
 * projected into the clear region (a clamp per axis), so a robot against
 * one wall slides straight out from it, and a robot in a corner moves
 * diagonally to the corner of the clear region. Heading is preserved;
 * only the centre moves. If the robot is already clear, the returned path
 * holds just the start pose — no move is needed.
 */
public final class LeaveZoneAlgorithm implements LeaveAlgorithm {

    @Override
    public PathResult calculatePathToLeave(RobotConfig config, Waypoint start,
                                           FieldPerimeter fieldPerimeter) {
        Waypoint target = leaveTarget(config, start, fieldPerimeter);
        List<Waypoint> path = new ArrayList<>(2);
        path.add(start);
        if (target.x != start.x || target.y != start.y) {
            path.add(target);
            Logger.debug(AutoParkLogType.AUTOPARK, "LeaveZoneAlgorithm", "leave route " + start + " -> " + target);
        } else {
            Logger.debug(AutoParkLogType.AUTOPARK, "LeaveZoneAlgorithm", "already clear of the walls at " + start
                    + "; nothing to leave");
        }
        return SimplePathResult.of(path);
    }

    /** Distance (in) from the robot's footprint edge to the nearest wall.
     * Positive while clear, 0 with the edge on the wall, negative if the
     * footprint crosses the wall. */
    public double distanceToNearestWall(RobotConfig config, Waypoint robotPose,
                                        FieldPerimeter fieldPerimeter) {
        double halfWidth = config.getBotWidth() / 2.0;
        double halfLength = config.getBotLength() / 2.0;
        double west = robotPose.x - halfWidth - fieldPerimeter.getMinX();
        double east = fieldPerimeter.getMaxX() - (robotPose.x + halfWidth);
        double south = robotPose.y - halfLength - fieldPerimeter.getMinY();
        double north = fieldPerimeter.getMaxY() - (robotPose.y + halfLength);
        return Math.min(Math.min(west, east), Math.min(south, north));
    }

    /** True when the robot's footprint is strictly within the perimeter's
     * buffer of any wall. */
    public boolean isTouchingWall(RobotConfig config, Waypoint robotPose,
                                  FieldPerimeter fieldPerimeter) {
        return distanceToNearestWall(config, robotPose, fieldPerimeter) < fieldPerimeter.getBufferIn();
    }

    /** Nearest centre pose that is not touching any wall (same heading):
     * the centre projected into the clear region. If already clear, returns
     * the input pose unchanged. */
    public Waypoint leaveTarget(RobotConfig config, Waypoint robotPose,
                                FieldPerimeter fieldPerimeter) {
        double buffer = fieldPerimeter.getBufferIn();
        double minX = fieldPerimeter.getMinX() + config.getBotWidth() / 2.0 + buffer;
        double maxX = fieldPerimeter.getMaxX() - config.getBotWidth() / 2.0 - buffer;
        double minY = fieldPerimeter.getMinY() + config.getBotLength() / 2.0 + buffer;
        double maxY = fieldPerimeter.getMaxY() - config.getBotLength() / 2.0 - buffer;
        double x = Math.max(minX, Math.min(maxX, robotPose.x));
        double y = Math.max(minY, Math.min(maxY, robotPose.y));
        return new Waypoint(x, y, robotPose.heading);
    }
}
