/*
 * Ported from Skeleton-Army/Marrow (MIT License, Copyright (c) 2025 Skeleton Army).
 * Original: core/src/main/java/com/skeletonarmy/marrow/zones/Zone.java
 * Ported as a package-private internal type; the public API takes the library's Obstacle (a JTS Geometry wrapper) and converts it to a Zone, see ObstacleZones.
 */
package com.rmsftc.autopark.follow.weaver;

interface Zone {
    Point getPosition();

    boolean contains(Point point);

    boolean isInside(Zone zone);

    boolean isFullyInside(Zone zone);

    double distanceTo(Point point);

    double distanceTo(Zone zone);

    double distanceToBoundary(Point point);

    void moveBy(double deltaX, double deltaY);

    void setPosition(double posX, double posY);
}
