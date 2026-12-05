/*
 * New file for this port (no Marrow original). Converts the library's Obstacle
 * (a JTS Geometry wrapper, com.rmsftc.autopark.util.Obstacle) to Marrow's
 * internal Zone types, so the public API takes Obstacles while the geometry
 * keeps running on Zones.
 *
 * <p>Conversion rules:
 * <ul>
 *   <li>A JTS {@code Polygon} becomes a {@link PolygonZone} from its exterior ring.
 *   <li>A polygon that is really a disc — the shape {@code Obstacle.circle} builds
 *       with {@code Point.buffer(radius)} — becomes a {@link CircleZone} instead,
 *       so avoidance samples it as a circle the way Marrow does. Detection is
 *       deliberately strict: at least 16 vertices, all equidistant from the
 *       centroid, and an area within 1% of &pi;r&sup2;. A square fails it (4
 *       vertices); a regular 16-gon fails the area check; a JTS buffer disc
 *       (32 vertices, 0.64% under &pi;r&sup2;) passes.
 *   <li>A {@code MultiPolygon} or {@code GeometryCollection} becomes a
 *       {@link CompositeZone} of its parts.
 *   <li>Geometries with no area (bare points, lines), empty geometries, and
 *       polygons with holes are rejected with {@link IllegalArgumentException}:
 *       Marrow's zones have no representation for them, and silently dropping
 *       an obstacle would be worse than refusing it.
 * </ul>
 */
package com.rmsftc.autopark.follow.weaver;

import com.rmsftc.autopark.util.Obstacle;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;
import org.locationtech.jts.geom.GeometryCollection;
import org.locationtech.jts.geom.MultiPolygon;
import org.locationtech.jts.geom.Polygon;

/** Converts library {@link Obstacle}s to internal {@link Zone}s; same package only. */
final class ObstacleZones {
    /** Fewest ring vertices a disc approximation must have to count as a circle. */
    private static final int MIN_CIRCLE_VERTICES = 16;

    /** Largest relative area shortfall vs &pi;r&sup2; still accepted as a circle. */
    private static final double CIRCLE_AREA_TOLERANCE = 0.01;

    /** Largest relative spread of vertex radii still accepted as a circle. */
    private static final double CIRCLE_RADIUS_TOLERANCE = 1e-6;

    private ObstacleZones() {}

    /** Converts a list, treating {@code null} as no obstacles, as Marrow does. */
    static List<Zone> toZones(List<Obstacle> obstacles) {
        if (obstacles == null) {
            return Collections.emptyList();
        }

        List<Zone> zones = new ArrayList<>(obstacles.size());

        for (Obstacle obstacle : obstacles) {
            if (obstacle == null) {
                throw new IllegalArgumentException("Obstacle must not be null");
            }

            zones.add(toZone(obstacle));
        }

        return zones;
    }

    /** Converts one obstacle to the matching internal zone. */
    static Zone toZone(Obstacle obstacle) {
        Geometry geometry = obstacle.geometry();

        if (geometry == null || geometry.isEmpty()) {
            throw new IllegalArgumentException("Obstacle geometry must not be empty");
        }

        if (geometry instanceof Polygon) {
            return polygonToZone((Polygon) geometry);
        }

        if (geometry instanceof MultiPolygon) {
            MultiPolygon multi = (MultiPolygon) geometry;
            List<Zone> parts = new ArrayList<>(multi.getNumGeometries());

            for (int i = 0; i < multi.getNumGeometries(); i++) {
                parts.add(polygonToZone((Polygon) multi.getGeometryN(i)));
            }

            return new CompositeZone(parts.toArray(new Zone[0]));
        }

        if (geometry instanceof GeometryCollection) {
            GeometryCollection collection = (GeometryCollection) geometry;
            List<Zone> parts = new ArrayList<>(collection.getNumGeometries());

            for (int i = 0; i < collection.getNumGeometries(); i++) {
                parts.add(toZone(new Obstacle(collection.getGeometryN(i))));
            }

            return new CompositeZone(parts.toArray(new Zone[0]));
        }

        throw new IllegalArgumentException(
                "Obstacle geometry type " + geometry.getGeometryType() + " has no area and cannot be a zone");
    }

    private static Zone polygonToZone(Polygon polygon) {
        if (polygon.getNumInteriorRing() > 0) {
            throw new IllegalArgumentException("Obstacles with holes are not supported");
        }

        Coordinate[] ring = polygon.getExteriorRing().getCoordinates();

        // The ring closes on itself; the last coordinate repeats the first.
        int vertexCount = ring.length - 1;

        if (vertexCount < 3) {
            throw new IllegalArgumentException("Obstacle polygon needs at least 3 vertices");
        }

        Coordinate centroid = polygon.getCentroid().getCoordinate();

        if (isCircle(ring, vertexCount, centroid, polygon.getArea())) {
            double radius = Math.hypot(ring[0].x - centroid.x, ring[0].y - centroid.y);
            return new CircleZone(new Point(centroid.x, centroid.y), radius);
        }

        Point[] corners = new Point[vertexCount];

        for (int i = 0; i < vertexCount; i++) {
            corners[i] = new Point(ring[i].x, ring[i].y);
        }

        return new PolygonZone(corners);
    }

    private static boolean isCircle(Coordinate[] ring, int vertexCount, Coordinate centroid, double area) {
        if (vertexCount < MIN_CIRCLE_VERTICES) {
            return false;
        }

        double minRadius = Double.MAX_VALUE;
        double maxRadius = 0.0;

        for (int i = 0; i < vertexCount; i++) {
            double radius = Math.hypot(ring[i].x - centroid.x, ring[i].y - centroid.y);
            minRadius = Math.min(minRadius, radius);
            maxRadius = Math.max(maxRadius, radius);
        }

        if (maxRadius <= 0 || (maxRadius - minRadius) > CIRCLE_RADIUS_TOLERANCE * maxRadius) {
            return false;
        }

        double circleArea = Math.PI * maxRadius * maxRadius;

        return Math.abs(area - circleArea) <= CIRCLE_AREA_TOLERANCE * circleArea;
    }
}
