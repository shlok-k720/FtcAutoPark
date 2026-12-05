/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/main/java/com/skeletonarmy/marrow/zones/Point.java
 * Ported as a package-private internal type; the public API uses the library's Waypoint (com.rmsftc.autopark.util.Waypoint) instead. Adds from(Waypoint)/toWaypoint() conversions (exact: doubles are copied, so a NaN heading survives the round trip).
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Waypoint;
import java.util.Locale;

class Point {
    private final double x;
    private final double y;
    private final double headingRad;

    public Point(double x, double y) {
        this(x, y, Double.NaN);
    }

    public Point(double x, double y, double headingRad) {
        this.x = x;
        this.y = y;
        this.headingRad = headingRad;
    }

    /** Converts a library waypoint; a NaN heading means "no heading", as here. */
    static Point from(Waypoint waypoint) {
        return new Point(waypoint.x, waypoint.y, waypoint.heading);
    }

    /** Converts to a library waypoint; exact, the doubles are copied. */
    Waypoint toWaypoint() {
        return new Waypoint(x, y, headingRad);
    }

    public double getX() {
        return this.x;
    }

    public double getY() {
        return this.y;
    }

    public double getHeadingRad() {
        return this.headingRad;
    }

    public boolean hasHeading() {
        return !Double.isNaN(this.headingRad);
    }

    public double distanceTo(Point other) {
        return Math.hypot(this.x - other.x, this.y - other.y);
    }

    @Override
    public String toString() {
        if (Double.isNaN(headingRad)) {
            return String.format(Locale.ROOT, "Point(x=%.3f, y=%.3f)", x, y);
        }

        return String.format(Locale.ROOT, "Point(x=%.3f, y=%.3f, headingRad=%.3f)", x, y, headingRad);
    }
}
