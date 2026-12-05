package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/**
 * Conversions between the core library's {@link Waypoint} and Pedro
 * Pathing's {@link Pose}. Headings are radians on both sides, so the
 * conversion is a straight copy — no unit or frame change. Pedro poses
 * are immutable (withX/withY/withHeading return new poses); waypoints
 * are immutable too (public final fields).
 */
public final class PoseConversions {

    private PoseConversions() {
    }

    /** Waypoint -> Pedro pose. */
    public static Pose toPedro(Waypoint waypoint) {
        return new Pose(waypoint.x, waypoint.y, waypoint.heading);
    }

    /** Pedro pose -> Waypoint. */
    public static Waypoint toWaypoint(Pose pose) {
        return new Waypoint(pose.x(), pose.y(), pose.heading());
    }

    /** Waypoints -> Pedro poses, in order. */
    public static List<Pose> toPedro(List<Waypoint> waypoints) {
        List<Pose> poses = new ArrayList<>(waypoints.size());
        for (Waypoint waypoint : waypoints) {
            poses.add(toPedro(waypoint));
        }
        return poses;
    }

    /** Pedro poses -> Waypoints, in order. */
    public static List<Waypoint> toWaypoints(List<Pose> poses) {
        List<Waypoint> waypoints = new ArrayList<>(poses.size());
        for (Pose pose : poses) {
            waypoints.add(toWaypoint(pose));
        }
        return waypoints;
    }
}
