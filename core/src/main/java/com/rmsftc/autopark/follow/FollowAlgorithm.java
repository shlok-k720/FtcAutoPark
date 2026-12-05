package com.rmsftc.autopark.follow;

import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.RobotConfig;
import com.rmsftc.autopark.util.Waypoint;

import java.util.List;

/**
 * One interface for following a route through known targets, the same
 * shape as {@code ParkAlgorithm} and {@code LeaveAlgorithm}: the caller
 * picks an implementation and the rest of the code only sees this type.
 *
 * <p>Contract — every implementation must hold it:
 * <ul>
 *   <li>The route goes through every reachable target, in visit order,
 *   and never through an obstacle. The alliance midline is just another
 *   {@link Obstacle} (see {@code BiobuzzField}); pass it in autonomous
 *   and the route stays on your side of the field. The perimeter is a
 *   bounds, not an obstacle: the route is clamped inside [margin,
 *   141.5 − margin], margin = half the robot's largest side, so it
 *   stays in-field with no wall obstacle at all.</li>
 *   <li>A target no route can reach is reported in
 *   {@link FollowResult#getUnvisitedTargets()}, never silently dropped
 *   and never fatal to the rest of the route.</li>
 *   <li>The result is never null; an empty route is a {@link FollowResult}
 *   with an empty path.</li>
 * </ul>
 *
 * <p>The method is called {@code follow}, not {@code plan}: the old
 * static planners were named {@code plan}, but the job here is following
 * targets — the interface and the folder are both called "follow", and
 * {@code algorithm.follow(...)} reads as the question it answers.
 * The implementation does the planning; driving the returned route is
 * still the caller's Follower's job.
 */
@FunctionalInterface
public interface FollowAlgorithm {
    FollowResult follow(RobotConfig config, Waypoint start,
                        List<Waypoint> targets, Obstacle[] obstacles);
}
