package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import org.locationtech.jts.geom.Coordinate;

/**
 * The field-boundary clamp shared by the follow planners.
 *
 * <p>The field perimeter is a bounds, not an obstacle: the planners
 * inflate every {@code Obstacle} by the robot's half-diagonal plus
 * clearance, which is right for a hive base but wrong for a wall — a
 * wall obstacle used to block every start and target within ~14 in of
 * the boundary. Instead the finished route is clamped into
 * [margin, fieldSize − margin], margin = half the robot's largest side
 * (9.0 in for the default 18x18 config) — as close as the robot's
 * centre can physically get to a wall. A target within the margin is
 * visited at its clamped point.
 *
 * <p>Why a clamp is enough: the field is convex, so any straight
 * segment between two in-field points stays in-field — the visibility
 * graph and the park legs cannot exit the field on their own. The
 * clamp only corrects waypoints that are themselves outside the field
 * or closer than half-width to a wall (the park grid still assumes
 * 144, so a leg can stray up to 2.5 in outside the real 141.5
 * boundary). For the smooth planner the control points are clamped
 * too: a Bézier curve is a convex combination of its control points,
 * so a chain whose control points are all inside the box stays inside
 * it.
 */
final class FieldClamp {

    private FieldClamp() {
    }

    /** Half the robot's largest side: the closest its centre may come to a wall. */
    static double marginFor(RobotConfig config) {
        return Math.max(config.getBotWidth(), config.getBotLength()) / 2.0;
    }

    /** One point, clamped into [margin, fieldSize − margin] on both axes. */
    static Coordinate clamp(Coordinate point, double fieldSizeInches, double marginInches) {
        double x = clamp(point.x, fieldSizeInches, marginInches);
        double y = clamp(point.y, fieldSizeInches, marginInches);
        if (x == point.x && y == point.y) {
            return point;
        }
        return new Coordinate(x, y);
    }

    /** Same, for a waypoint (heading preserved). */
    static Waypoint clamp(Waypoint waypoint, double fieldSizeInches, double marginInches) {
        double x = clamp(waypoint.x, fieldSizeInches, marginInches);
        double y = clamp(waypoint.y, fieldSizeInches, marginInches);
        if (x == waypoint.x && y == waypoint.y) {
            return waypoint;
        }
        return new Waypoint(x, y, waypoint.heading);
    }

    private static double clamp(double value, double fieldSizeInches, double marginInches) {
        return Math.max(marginInches, Math.min(fieldSizeInches - marginInches, value));
    }
}
