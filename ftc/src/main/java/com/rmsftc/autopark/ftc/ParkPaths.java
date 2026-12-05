package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.CompoundCurve;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.interpolator.Interpolator;

import java.util.ArrayList;
import java.util.List;

/**
 * Turns a core waypoint list into a Pedro {@link Path} the follower can
 * drive. Mirrors the 20373 codebase's {@code Field.transitPath}: ONE path
 * over a {@link CompoundCurve} of straight line-of-sight legs, so the
 * follower sees exactly one segment and decelerates once, globally —
 * instead of one path per leg, which would make it brake at every corner.
 *
 * <p>The default heading follows the path tangent (Pedro's own tangent
 * interpolator): the robot drives facing its direction of travel, and the
 * end heading is the final leg's approach direction. That matches the
 * team's transit paths; pass your own {@link Interpolator} to the
 * overload for anything else (for example a linear blend from the start
 * waypoint's heading to the end waypoint's).
 */
public final class ParkPaths {

    private ParkPaths() {
    }

    /** Waypoints -> a single Pedro path with tangent heading. */
    public static Path toPedroPath(List<Waypoint> waypoints) {
        return toPedroPath(waypoints, Interpolator.tangent);
    }

    /**
     * Waypoints -> a single Pedro path with the given heading interpolator.
     *
     * @throws IllegalArgumentException if the list has fewer than 2 waypoints.
     */
    public static Path toPedroPath(List<Waypoint> waypoints, Interpolator heading) {
        if (waypoints == null || waypoints.size() < 2) {
            throw new IllegalArgumentException(
                    "A Pedro path needs at least 2 waypoints, got "
                            + (waypoints == null ? 0 : waypoints.size()));
        }
        List<Pose> poses = PoseConversions.toPedro(waypoints);
        List<Curve> legs = new ArrayList<>(poses.size() - 1);
        for (int i = 0; i < poses.size() - 1; i++) {
            legs.add(Paths.line(poses.get(i), poses.get(i + 1)).curve);
        }
        return Paths.path(new CompoundCurve(legs)).heading(heading);
    }
}
