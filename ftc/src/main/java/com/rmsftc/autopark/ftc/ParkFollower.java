package com.rmsftc.autopark.ftc;

import com.rmsftc.autopark.util.PathResult;
import com.rmsftc.autopark.util.Waypoint;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.List;

/**
 * A thin wrapper around a Pedro {@link Follower} for park and leave paths.
 *
 * <p>The caller owns the follower — it is built from their Localizer,
 * Drivetrain, and Algorithm, which the library cannot know — and hands it
 * here. This class only adds the park-specific pieces: turning a core
 * {@link PathResult} into a Pedro path and following it, and the
 * completion check the team uses ({@link #atEnd()} is Pedro's
 * {@code atParametricEnd()}).
 *
 * <p>Following is non-blocking, like any Pedro follower: call {@link
 * #follow(PathResult)} once, then {@link #update()} every loop until
 * {@link #atEnd()} (or {@link #isBusy()} goes false).
 */
public final class ParkFollower {

    private final Follower follower;

    public ParkFollower(Follower follower) {
        if (follower == null) {
            throw new NullPointerException("follower");
        }
        this.follower = follower;
    }

    /** The wrapped Pedro follower. */
    public Follower follower() {
        return follower;
    }

    /**
     * Follows a core park/leave result: converts it to a single Pedro path
     * and hands it to the follower.
     *
     * @throws NoRouteException if the result holds fewer than 2 waypoints.
     */
    public void follow(PathResult result) {
        List<Waypoint> waypoints = result.getPath();
        if (waypoints.size() < 2) {
            throw new NoRouteException(
                    "No park route to follow: the path has " + waypoints.size() + " waypoint(s)");
        }
        followPath(ParkPaths.toPedroPath(waypoints));
    }

    /** Follows an already-built Pedro path. */
    public void followPath(Path path) {
        follower.follow(path);
    }

    /** Advances the follower one tick; call every loop while following. */
    public void update() {
        follower.update();
    }

    /** True while the follower is driving a path. */
    public boolean isBusy() {
        return follower.isBusy();
    }

    /** True when the follower has reached the parametric end of its path —
     * the team's completion check for a park route. */
    public boolean atEnd() {
        return follower.atParametricEnd();
    }

    /** Stops the follower. */
    public void stop() {
        follower.stop();
    }

    /** The follower's current pose, as a Pedro pose. */
    public Pose pose() {
        return follower.pose();
    }

    /** The follower's current pose, as a core waypoint. */
    public Waypoint waypoint() {
        return PoseConversions.toWaypoint(follower.pose());
    }
}
