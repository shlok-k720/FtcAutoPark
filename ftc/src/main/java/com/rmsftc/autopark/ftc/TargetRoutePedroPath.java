package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.follow.TargetRouteResult;

import com.pedropathing.paths.Path;

/**
 * Converts a {@link TargetRouteResult} into the Pedro path that drives
 * it. The lean route is line-leg waypoints, which is exactly what
 * {@link ParkPaths#toPedroPath} converts — one path, one segment, tangent
 * heading — so this class delegates to it and adds nothing of its own.
 */
public final class TargetRoutePedroPath {

    private TargetRoutePedroPath() {
    }

    /**
     * @throws NoRouteException when the route holds fewer than 2 waypoints
     * (nothing to follow — no targets, or none reachable).
     */
    public static Path toPedroPath(TargetRouteResult result) {
        if (result.getPath().size() < 2) {
            throw new NoRouteException(
                    "No target route to follow: the route has " + result.getPath().size() + " waypoint(s)");
        }
        return ParkPaths.toPedroPath(result.getPath());
    }
}
