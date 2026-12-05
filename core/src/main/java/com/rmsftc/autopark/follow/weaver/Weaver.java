/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/main/java/com/skeletonarmy/marrow/weaver/Weaver.java
 * Example updated to the library's Waypoint; otherwise unchanged.
 */
package com.rmsftc.autopark.follow.weaver;

/**
 * Generator for Bezier paths with optional obstacle avoidance.
 * <p>
 * Targets use {@link HeadingPolicy#FREE} by default. Pass
 * {@link HeadingPolicy#LOCKED} to a target to require its heading at arrival.
 * <p>
 * Example usage:
 * <pre>{@code
 * WeaverResult result = Weaver.builder()
 *         .start(new Waypoint(72, 72, 0))
 *         .addTarget(new Waypoint(100, 72, Double.NaN))
 *         .generate();
 * }</pre>
 * <p>
 * A waypoint's heading is in radians; {@code Double.NaN} means "no heading".
 */
public class Weaver {
    private static PathConfig config = new PathConfig();

    private Weaver() {}

    /**
     * Replaces the global configuration used by subsequent generations.
     *
     * @param newConfig configuration to use
     */
    public static void setConfig(PathConfig newConfig) {
        if (newConfig == null) {
            throw new IllegalArgumentException("Config is required; use resetToDefaults() to restore the defaults");
        }

        config = newConfig;
    }

    /** @return the current global configuration */
    public static PathConfig getConfig() {
        return config;
    }

    /** Restores the global configuration to its default values. */
    public static void resetToDefaults() {
        config = new PathConfig();
    }

    /** @return a new builder for constructing a path */
    public static WeaverBuilder builder() {
        return new WeaverBuilder();
    }
}
