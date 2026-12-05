package com.rmsftc.autopark.algorithms;

import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.RobotConfig;

import org.locationtech.jts.geom.Coordinate;
import org.locationtech.jts.geom.Geometry;
import org.locationtech.jts.geom.GeometryFactory;
import org.locationtech.jts.geom.LineString;
import org.locationtech.jts.operation.buffer.BufferOp;
import org.locationtech.jts.operation.buffer.BufferParameters;

/** Shared geometry for the park algorithms: obstacle inflation and line-of-sight. */
final class PathfinderSupport {

    static final GeometryFactory FACTORY = new GeometryFactory();

    /** Extra real clearance (in) beyond the robot's own half-diagonal. */
    static final double DEFAULT_CLEARANCE_IN = 1.0;

    private PathfinderSupport() {
    }

    /**
     * The forbidden space for a route: the union of the raw obstacles,
     * inflated by the robot's half-diagonal plus clearance, with mitre
     * joins — the same inflation the 20373 codebase builds in {@code
     * Field.transitWaypoints}, where the radius is
     * hypot(botLength, botWidth) / 2 plus TRANSIT_CLEARANCE_INCHES = 1.0.
     * Returns null when there is nothing to avoid.
     */
    static Geometry forbiddenSpace(Obstacle[] obstacles, RobotConfig config, double clearanceIn) {
        double radius = Math.hypot(config.getBotLength(), config.getBotWidth()) / 2.0 + clearanceIn;
        Geometry union = null;
        if (obstacles != null) {
            for (Obstacle obstacle : obstacles) {
                Geometry geometry = obstacle.geometry();
                union = (union == null) ? geometry : union.union(geometry);
            }
        }
        if (union == null || union.isEmpty()) {
            return null;
        }
        BufferParameters parameters = new BufferParameters();
        parameters.setJoinStyle(BufferParameters.JOIN_MITRE);
        return BufferOp.bufferOp(union, radius, parameters);
    }

    /**
     * True when the straight segment between the points stays out of the
     * forbidden interior. Touching a boundary at an endpoint is allowed;
     * entering an interior is not.
     */
    static boolean hasLineOfSight(Coordinate c1, Coordinate c2, Geometry forbiddenSpace) {
        if (forbiddenSpace == null || forbiddenSpace.isEmpty()) {
            return true;
        }
        LineString line = FACTORY.createLineString(new Coordinate[]{c1, c2});
        return !line.intersects(forbiddenSpace) || line.touches(forbiddenSpace);
    }
}
