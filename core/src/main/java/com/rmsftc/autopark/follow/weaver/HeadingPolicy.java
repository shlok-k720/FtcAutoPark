/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/main/java/com/skeletonarmy/marrow/weaver/HeadingPolicy.java
 * Javadoc references to Marrow's Point updated to the library's Waypoint; otherwise unchanged.
 */
package com.rmsftc.autopark.follow.weaver;


/**
 * Controls whether a target's heading constrains the generated path.
 * <p>
 * A target with {@link #FREE} may be reached from any direction. A target with
 * {@link #LOCKED} is reached with the heading stored on its
 * {@link com.rmsftc.autopark.util.Waypoint}.
 */
public enum HeadingPolicy {
    /**
     * The target heading is ignored. The path arrives along its natural direction.
     */
    FREE,

    /**
     * The target must be reached with the heading stored on the target's point.
     */
    LOCKED
}
