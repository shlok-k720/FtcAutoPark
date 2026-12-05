package com.rmsftc.autopark.util;

import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;
import org.locationtech.jts.geom.GeometryFactory;

/**
 * One forbidden region on the field, as a JTS geometry.
 *
 * <p>Park algorithms take the raw obstacles and inflate them by the robot's
 * half-diagonal plus clearance themselves (the same inflation the 20373
 * codebase builds in {@code Field.transitWaypoints}), so callers pass the
 * true footprints here — hive bases, flowers, walls — not pre-inflated ones.
 * Use {@link #rect}, {@link #circle}, or {@link #polygon} for the common
 * shapes, or pass any JTS geometry straight to the constructor. See {@code
 * BiobuzzField} for the BIOBUZZ season preset.
 */
public final class Obstacle {

    private static final GeometryFactory FACTORY = new GeometryFactory();

    private final Geometry geometry;

    public Obstacle(Geometry geometry) {
        if (geometry == null) {
            throw new NullPointerException("geometry");
        }
        this.geometry = geometry;
    }

    /** The forbidden region, in field inches. */
    public Geometry geometry() {
        return geometry;
    }

    /** Axis-aligned rectangle from its lower-left to upper-right corners. */
    public static Obstacle rect(double minX, double minY, double maxX, double maxY) {
        Coordinate[] ring = new Coordinate[] {
            new Coordinate(minX, minY),
            new Coordinate(maxX, minY),
            new Coordinate(maxX, maxY),
            new Coordinate(minX, maxY),
            new Coordinate(minX, minY)
        };
        return new Obstacle(FACTORY.createPolygon(ring));
    }

    /** Disc centred at ({@code centerX}, {@code centerY}) with radius {@code radiusIn}. */
    public static Obstacle circle(double centerX, double centerY, double radiusIn) {
        return new Obstacle(FACTORY.createPoint(new Coordinate(centerX, centerY)).buffer(radiusIn));
    }

    /** Polygon through the given points (at least 3), closed automatically. */
    public static Obstacle polygon(Coordinate... points) {
        Coordinate[] ring = new Coordinate[points.length + 1];
        System.arraycopy(points, 0, ring, 0, points.length);
        ring[points.length] = points[0];
        return new Obstacle(FACTORY.createPolygon(ring));
    }
}
